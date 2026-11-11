# Copyright (c) 2026 Franka Robotics GmbH
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from types import SimpleNamespace

from franka_smoke_tests import controller_test_utils
from franka_smoke_tests.controller_test_utils import (
    GRIPPER_POST_DEACTIVATE_SETTLE_SEC,
    MOBILE_FR3_DUO_CONTROLLERS,
    MOVE_TO_START_CONTROLLER,
    POST_DEACTIVATE_SETTLE_SEC,
    run_controller_in_session,
    run_controller_switch_sequence,
)
import pytest

CONTROLLER = 'test_controller'


class FakeClock:

    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeSessionClient:
    """Stateful fake ControllerServiceClient for single-session switching tests."""

    def __init__(self):
        self.states = {}
        self.operations = []

    def list_controllers(self, timeout_sec=5.0):
        return [
            SimpleNamespace(name=name, state=state)
            for name, state in self.states.items()
        ]

    def load_controller(self, name, timeout_sec=10.0):
        self.operations.append(('load', name))
        self.states[name] = 'unconfigured'
        return True

    def configure_controller(self, name, timeout_sec=10.0):
        self.operations.append(('configure', name))
        self.states[name] = 'inactive'
        return True

    def wait_for_controller_state(self, name, target_states, timeout_sec=30.0):
        return self.states.get(name) in target_states

    def switch_controllers(
        self, activate=None, deactivate=None, strict=True, timeout_sec=10.0
    ):
        activate = activate or []
        deactivate = deactivate or []
        self.operations.append(('switch', tuple(activate), tuple(deactivate)))
        for name in deactivate:
            self.states[name] = 'inactive'
        for name in activate:
            self.states[name] = 'active'
        return True

    def unload_controller(self, name, timeout_sec=5.0):
        self.operations.append(('unload', name))
        self.states.pop(name, None)
        return True


@pytest.fixture
def clock(monkeypatch):
    fake_clock = FakeClock()
    monkeypatch.setattr(controller_test_utils.time, 'monotonic', fake_clock.monotonic)
    monkeypatch.setattr(controller_test_utils.time, 'sleep', fake_clock.sleep)
    return fake_clock


def test_run_move_to_start_reports_unload_failure(clock, monkeypatch):
    class FailingUnloadClient(FakeSessionClient):
        def unload_controller(self, name, timeout_sec=5.0):
            self.operations.append(('unload', name))
            return False

    monkeypatch.setattr(
        controller_test_utils,
        'AsyncParameterClient',
        lambda node, name: SimpleNamespace(
            services_are_ready=lambda: True,
            destroy=lambda: None,
        ),
    )
    monkeypatch.setattr(
        controller_test_utils,
        'check_process_finished_parameter',
        lambda _param_client, _node, _name: (True, True),
    )

    client = FailingUnloadClient()
    fake_node = SimpleNamespace()
    ok, reason = controller_test_utils.run_move_to_start(
        fake_node, client, deactivate_when_done=True
    )
    assert not ok
    assert reason == f'failed to unload {MOVE_TO_START_CONTROLLER}'


def test_run_controller_in_session_deactivates_when_state_query_returns_none(clock):
    class TransientNoneOnCheckClient(FakeSessionClient):
        def __init__(self):
            super().__init__()
            self._hide_next_list = False

        def list_controllers(self, timeout_sec=5.0):
            if self._hide_next_list:
                self._hide_next_list = False
                return []
            return super().list_controllers(timeout_sec=timeout_sec)

    client = TransientNoneOnCheckClient()

    orig_monitor = controller_test_utils.monitor_controller_active

    def monitor_then_hide(c, name, duration_sec):
        res = orig_monitor(c, name, duration_sec)
        c._hide_next_list = True
        return res

    controller_test_utils.monitor_controller_active = monitor_then_hide
    try:
        ok, reason = run_controller_in_session(
            None,
            client,
            CONTROLLER,
            duration_sec=5.0,
            run_move_to_start_first=False,
            unload_after=False,
        )
    finally:
        controller_test_utils.monitor_controller_active = orig_monitor

    assert ok
    assert reason == 'active for 5.0s'
    assert ('switch', (), (CONTROLLER,)) in client.operations
    assert client.states.get(CONTROLLER) == 'inactive'


def test_run_controller_switch_sequence_reconfigures_move_to_start_each_cycle(
    clock, monkeypatch
):
    client = FakeSessionClient()
    destroyed_clients = []

    def fake_check_process_finished(_param_client, _node, _name):
        assert client.states.get(MOVE_TO_START_CONTROLLER) == 'active'
        return True, True

    monkeypatch.setattr(
        controller_test_utils,
        'AsyncParameterClient',
        lambda node, name: SimpleNamespace(
            services_are_ready=lambda: True,
            destroy=lambda: destroyed_clients.append(name),
        ),
    )
    monkeypatch.setattr(
        controller_test_utils,
        'check_process_finished_parameter',
        fake_check_process_finished,
    )

    controllers = [
        'gravity_compensation_example_controller',
        'joint_position_example_controller',
        'gripper_example_controller',
    ]
    ok, reason = run_controller_switch_sequence(
        None, client, controllers, duration_sec=5.0
    )

    assert ok
    assert reason == 'ran 3 controller(s)'
    assert len(destroyed_clients) == 3
    load_ops = [op for op in client.operations if op == ('load', MOVE_TO_START_CONTROLLER)]
    configure_ops = [
        op for op in client.operations if op == ('configure', MOVE_TO_START_CONTROLLER)
    ]
    unload_ops = [
        op for op in client.operations if op == ('unload', MOVE_TO_START_CONTROLLER)
    ]
    assert len(load_ops) == 3
    assert len(configure_ops) == 3
    assert len(unload_ops) == 3
    assert MOVE_TO_START_CONTROLLER not in client.states
    assert 'gravity_compensation_example_controller' not in client.states
    assert 'joint_position_example_controller' not in client.states
    assert 'gripper_example_controller' not in client.states


def test_run_controller_in_session_measures_duration_after_active_and_settles(clock):
    class DelayedActivationClient(FakeSessionClient):
        def switch_controllers(
            self, activate=None, deactivate=None, strict=True, timeout_sec=10.0
        ):
            clock.sleep(0.2)
            return super().switch_controllers(
                activate=activate,
                deactivate=deactivate,
                strict=strict,
                timeout_sec=timeout_sec,
            )

    client = DelayedActivationClient()

    ok, reason = run_controller_in_session(
        None,
        client,
        'joint_impedance_example_controller',
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )

    assert ok
    assert reason == 'active for 5.0s'
    assert clock.now == pytest.approx(0.2 + 5.0 + 0.2 + POST_DEACTIVATE_SETTLE_SEC)


def test_run_controller_switch_sequence_mobile_fr3_duo_without_move_to_start(clock):
    client = FakeSessionClient()

    ok, reason = run_controller_switch_sequence(
        None,
        client,
        MOBILE_FR3_DUO_CONTROLLERS,
        duration_sec=5.0,
        run_move_to_start_first=False,
    )

    assert ok
    assert reason == 'ran 2 controller(s)'
    assert ('load', MOVE_TO_START_CONTROLLER) not in client.operations
    assert ('load', 'mobile_fr3_duo_joint_impedance_example_controller') in client.operations
    assert ('load', 'full_body_controller') in client.operations


def test_run_controller_in_session_respects_unload_after(clock):
    client = FakeSessionClient()

    ok, reason = run_controller_in_session(
        None,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=False,
    )
    assert ok
    assert reason == 'active for 5.0s'
    assert client.states.get(CONTROLLER) == 'inactive'

    ok, reason = run_controller_in_session(
        None,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )
    assert ok
    assert CONTROLLER not in client.states

    before_gripper = clock.now
    ok, reason = run_controller_in_session(
        None,
        client,
        'gripper_example_controller',
        duration_sec=5.0,
        run_move_to_start_first=False,
    )
    assert ok
    assert 'gripper_example_controller' not in client.states
    assert clock.now - before_gripper == pytest.approx(
        5.0 + GRIPPER_POST_DEACTIVATE_SETTLE_SEC
    )


def test_run_controller_in_session_reports_failed_deactivate_and_skips_unload(clock):
    class FailingDeactivateClient(FakeSessionClient):
        def switch_controllers(
            self, activate=None, deactivate=None, strict=True, timeout_sec=10.0
        ):
            if deactivate:
                self.operations.append(('switch', (), tuple(deactivate)))
                return False
            return super().switch_controllers(
                activate=activate,
                deactivate=deactivate,
                strict=strict,
                timeout_sec=timeout_sec,
            )

    client = FailingDeactivateClient()

    ok, reason = run_controller_in_session(
        None,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )

    assert not ok
    assert reason == f'failed to deactivate {CONTROLLER}'
    assert client.states.get(CONTROLLER) == 'active'
    assert ('unload', CONTROLLER) not in client.operations


def test_run_controller_in_session_reports_non_inactive_state_after_deactivate(clock):
    class UnconfiguredOnDeactivateClient(FakeSessionClient):
        def switch_controllers(
            self, activate=None, deactivate=None, strict=True, timeout_sec=10.0
        ):
            if deactivate:
                self.operations.append(('switch', (), tuple(deactivate)))
                for name in deactivate:
                    self.states[name] = 'unconfigured'
                return True
            return super().switch_controllers(
                activate=activate,
                deactivate=deactivate,
                strict=strict,
                timeout_sec=timeout_sec,
            )

    client = UnconfiguredOnDeactivateClient()

    ok, reason = run_controller_in_session(
        None,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )

    assert not ok
    assert (
        reason
        == f'after deactivating {CONTROLLER}, state is unconfigured (expected inactive)'
    )
    assert client.states.get(CONTROLLER) == 'unconfigured'
    assert ('unload', CONTROLLER) not in client.operations


def test_run_controller_in_session_reports_failed_unload(clock):
    class FailingUnloadClient(FakeSessionClient):
        def unload_controller(self, name, timeout_sec=5.0):
            self.operations.append(('unload', name))
            return False

    client = FailingUnloadClient()

    ok, reason = run_controller_in_session(
        None,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )

    assert not ok
    assert reason == f'failed to unload {CONTROLLER}'
    assert ('unload', CONTROLLER) in client.operations
