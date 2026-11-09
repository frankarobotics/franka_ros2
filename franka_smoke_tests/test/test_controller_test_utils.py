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
    AsyncParameterClient,
    CASE_SELECTION_ENV_VAR,
    check_process_finished_parameter,
    controller_manager_name,
    DEFAULT_RUN_DURATION_SEC,
    ensure_controller_inactive,
    get_controller_run_duration_sec,
    get_selected_controllers,
    GRIPPER_EXAMPLE_CONTROLLER,
    GRIPPER_POST_DEACTIVATE_SETTLE_SEC,
    is_gripper_reachable,
    LOAD_GRIPPER_ENV_VAR,
    MOBILE_FR3_DUO_CONTROLLERS,
    monitor_controller_active,
    MOVE_TO_START_CONTROLLER,
    namespaced_name,
    POST_DEACTIVATE_SETTLE_SEC,
    resolve_load_gripper,
    run_controller_in_session,
    run_controller_switch_sequence,
    RUN_DURATION_ENV_VAR,
    SINGLE_ARM_HARDWARE_CONTROLLERS,
    wait_for_controller_active,
    wait_for_process_finished,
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


class FakeClient:
    """Reports the controller state given by state_at(time) for CONTROLLER."""

    def __init__(self, clock, state_at):
        self._clock = clock
        self._state_at = state_at

    def list_controllers(self):
        state = self._state_at(self._clock.now)
        if state is None:
            return [SimpleNamespace(name='other_controller', state='active')]
        return [SimpleNamespace(name=CONTROLLER, state=state)]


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


def test_wait_for_controller_active_after_loading_and_configuring(clock):
    def state_at(now):
        return None if now < 2.0 else ('inactive' if now < 3.0 else 'active')

    active, reason = wait_for_controller_active(FakeClient(clock, state_at), CONTROLLER)

    assert active
    assert reason == 'active'
    assert clock.now == pytest.approx(3.0)


def test_wait_for_controller_active_gives_up_when_activation_was_rejected(clock):
    active, reason = wait_for_controller_active(
        FakeClient(clock, lambda now: None if now < 2.0 else 'inactive'),
        CONTROLLER,
        timeout_sec=45.0,
        inactive_grace_sec=10.0,
    )

    assert not active
    assert 'stayed inactive for 10s' in reason
    assert clock.now == pytest.approx(12.0)


def test_wait_for_controller_active_times_out_when_never_loaded(clock):
    active, reason = wait_for_controller_active(
        FakeClient(clock, lambda now: None), CONTROLLER, timeout_sec=5.0
    )

    assert not active
    assert reason == 'not active after 5s (last state: not loaded)'
    assert clock.now == pytest.approx(5.0)


def test_monitor_controller_active_for_full_duration(clock):
    kept_running, reason = monitor_controller_active(
        FakeClient(clock, lambda now: 'active'), CONTROLLER, duration_sec=5.0
    )

    assert kept_running
    assert reason == 'active for 5.0s'


def test_monitor_controller_active_detects_deactivation(clock):
    kept_running, reason = monitor_controller_active(
        FakeClient(clock, lambda now: 'active' if now < 1.2 else 'inactive'),
        CONTROLLER,
        duration_sec=5.0,
    )

    assert not kept_running
    assert reason == 'left the active state after 1.5s (state: inactive)'


def test_monitor_controller_active_tolerates_transient_none(clock):
    kept_running, reason = monitor_controller_active(
        FakeClient(clock, lambda now: None if 1.0 <= now < 1.5 else 'active'),
        CONTROLLER,
        duration_sec=5.0,
    )

    assert kept_running
    assert reason == 'active for 5.0s'


def test_monitor_controller_active_fails_on_persistent_none(clock):
    kept_running, reason = monitor_controller_active(
        FakeClient(clock, lambda now: 'active' if now < 1.0 else None),
        CONTROLLER,
        duration_sec=5.0,
    )

    assert not kept_running
    assert reason == 'left the active state after 1.5s (state: not loaded)'


def test_wait_for_process_finished_tolerates_transient_none(clock, monkeypatch):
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
        lambda _param_client, _node, _name: (True, clock.now >= 0.4),
    )

    fake_node = SimpleNamespace()
    client = FakeClient(clock, lambda now: None if now < 0.2 else 'active')
    ok, reason = wait_for_process_finished(
        fake_node, client, CONTROLLER, timeout_sec=5.0
    )

    assert ok
    assert reason == 'finished after 0.4s'


def test_wait_for_process_finished_fails_on_persistent_none(clock, monkeypatch):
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
        lambda _param_client, _node, _name: (False, False),
    )

    fake_node = SimpleNamespace()
    client = FakeClient(clock, lambda _now: None)
    ok, reason = wait_for_process_finished(
        fake_node, client, CONTROLLER, timeout_sec=5.0
    )

    assert not ok
    assert (
        reason == 'left the active state after 0.2s before finishing (state: not loaded)'
    )


def test_get_controller_run_duration_sec(monkeypatch):
    monkeypatch.delenv(RUN_DURATION_ENV_VAR, raising=False)
    assert get_controller_run_duration_sec() == DEFAULT_RUN_DURATION_SEC

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, ' 12.5 ')
    assert get_controller_run_duration_sec() == 12.5

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, 'long')
    with pytest.raises(ValueError, match='must be a number of seconds'):
        get_controller_run_duration_sec()

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, '-1')
    with pytest.raises(ValueError, match='must not be negative'):
        get_controller_run_duration_sec()


def test_get_controller_run_duration_sec_aligns_to_zero_velocity_period(monkeypatch):
    monkeypatch.delenv(RUN_DURATION_ENV_VAR, raising=False)
    assert get_controller_run_duration_sec('gravity_compensation_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_impedance_example_controller') == 5.0
    assert get_controller_run_duration_sec('cartesian_impedance_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_impedance_with_ik_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_position_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_velocity_example_controller') == 8.0
    assert get_controller_run_duration_sec('cartesian_velocity_example_controller') == 8.0

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, '4')
    assert get_controller_run_duration_sec('cartesian_velocity_example_controller') == 4.0
    assert get_controller_run_duration_sec('joint_impedance_example_controller') == 5.0
    assert get_controller_run_duration_sec('cartesian_impedance_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_impedance_with_ik_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_position_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_velocity_example_controller') == 8.0


def test_get_selected_controllers(monkeypatch):
    monkeypatch.delenv(CASE_SELECTION_ENV_VAR, raising=False)
    assert len(SINGLE_ARM_HARDWARE_CONTROLLERS) == 13
    assert 'joint_impedance_with_ik_example_controller' in SINGLE_ARM_HARDWARE_CONTROLLERS
    assert get_selected_controllers() == SINGLE_ARM_HARDWARE_CONTROLLERS
    assert GRIPPER_EXAMPLE_CONTROLLER not in get_selected_controllers(
        load_gripper=False
    )

    monkeypatch.setenv(
        CASE_SELECTION_ENV_VAR,
        'joint_position_example_controller,gravity_compensation_example_controller',
    )
    assert get_selected_controllers() == [
        'gravity_compensation_example_controller',
        'joint_position_example_controller',
    ]

    monkeypatch.setenv(CASE_SELECTION_ENV_VAR, GRIPPER_EXAMPLE_CONTROLLER)
    with pytest.raises(ValueError, match='no controllers match'):
        get_selected_controllers(load_gripper=False)

    monkeypatch.setenv(CASE_SELECTION_ENV_VAR, 'nonexistent_controller')
    with pytest.raises(ValueError, match='no controllers match'):
        get_selected_controllers()

    monkeypatch.setenv(
        CASE_SELECTION_ENV_VAR,
        'gravity_compensation_example_controller,nonexistent_controller',
    )
    with pytest.raises(ValueError, match='unknown: .*nonexistent_controller'):
        get_selected_controllers()


def test_resolve_load_gripper(monkeypatch):
    monkeypatch.delenv(LOAD_GRIPPER_ENV_VAR, raising=False)
    assert resolve_load_gripper('', 'true') is True
    assert resolve_load_gripper('', 'false') is False

    monkeypatch.setattr(
        controller_test_utils, 'is_gripper_reachable', lambda ip: ip == '172.16.0.1'
    )
    assert resolve_load_gripper('172.16.0.1', 'true') is True
    assert resolve_load_gripper('172.16.0.4', 'true') is True
    assert resolve_load_gripper('172.16.0.1', 'false') is False

    monkeypatch.setenv(LOAD_GRIPPER_ENV_VAR, 'true')
    assert resolve_load_gripper('172.16.0.4', 'false') is True

    monkeypatch.setenv(LOAD_GRIPPER_ENV_VAR, 'false')
    assert resolve_load_gripper('172.16.0.1', 'true') is False

    monkeypatch.setenv(LOAD_GRIPPER_ENV_VAR, 'auto')
    assert resolve_load_gripper('172.16.0.1', 'true') is True
    assert resolve_load_gripper('172.16.0.4', 'true') is False
    assert resolve_load_gripper('172.16.0.1', 'false') is False
    assert resolve_load_gripper('', 'true') is True

    monkeypatch.setenv(LOAD_GRIPPER_ENV_VAR, 'invalid')
    with pytest.raises(ValueError, match="must be 'true', 'false', or 'auto'"):
        resolve_load_gripper('172.16.0.1', 'true')

    assert is_gripper_reachable('') is False


def test_ensure_controller_inactive_keeps_already_loaded_controller():
    client = FakeSessionClient()
    ok, reason = ensure_controller_inactive(client, MOVE_TO_START_CONTROLLER)
    assert ok
    assert reason == 'inactive'
    assert client.operations == [
        ('load', MOVE_TO_START_CONTROLLER),
        ('configure', MOVE_TO_START_CONTROLLER),
    ]

    # Second call when already inactive must not reload or reconfigure.
    ok, reason = ensure_controller_inactive(client, MOVE_TO_START_CONTROLLER)
    assert ok
    assert len(client.operations) == 2


def test_ensure_controller_inactive_verifies_state_after_deactivating_active(clock):
    client = FakeSessionClient()
    client.states[CONTROLLER] = 'active'
    ok, reason = ensure_controller_inactive(client, CONTROLLER)
    assert ok
    assert reason == 'inactive'
    assert client.states.get(CONTROLLER) == 'inactive'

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

    bad_client = UnconfiguredOnDeactivateClient()
    bad_client.states[CONTROLLER] = 'active'
    ok, reason = ensure_controller_inactive(bad_client, CONTROLLER)
    assert not ok
    assert reason == 'did not reach inactive state (last state: unconfigured)'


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
    fake_node = SimpleNamespace()

    orig_monitor = controller_test_utils.monitor_controller_active

    def monitor_then_hide(c, name, duration_sec):
        res = orig_monitor(c, name, duration_sec)
        c._hide_next_list = True
        return res

    controller_test_utils.monitor_controller_active = monitor_then_hide
    try:
        ok, reason = run_controller_in_session(
            fake_node,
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
    fake_node = SimpleNamespace()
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
        fake_node, client, controllers, duration_sec=5.0
    )

    assert ok
    assert reason == 'ran 3 controller(s)'
    # Each move_to_start cycle creates and destroys 1 parameter client.
    assert len(destroyed_clients) == 3
    # move_to_start is unloaded after each deactivation so the next cycle's
    # configure_controller synchronously resets process_finished to False.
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
    # All controllers, including gripper_example_controller, are unloaded after deactivation.
    assert 'gravity_compensation_example_controller' not in client.states
    assert 'joint_position_example_controller' not in client.states
    assert 'gripper_example_controller' not in client.states


def test_async_parameter_client_destroy_and_discovery_spin(clock, monkeypatch):
    created_clients = []
    destroyed_clients = []
    spin_calls = []

    fake_node = SimpleNamespace(
        create_client=lambda srv_type, srv_name: (
            created_clients.append((srv_type, srv_name))
            or SimpleNamespace(service_is_ready=lambda: len(spin_calls) > 0)
        ),
        destroy_client=lambda client_obj: destroyed_clients.append(client_obj),
        get_logger=lambda: SimpleNamespace(debug=lambda _msg: None),
    )
    monkeypatch.setattr(
        controller_test_utils.rclpy,
        'spin_once',
        lambda node, timeout_sec=None: spin_calls.append((node, timeout_sec)),
    )

    param_client = AsyncParameterClient(fake_node, '/move_to_start_example_controller')
    assert len(created_clients) == 1
    param_client.destroy()
    assert len(destroyed_clients) == 1

    # When service is not ready, check_process_finished_parameter spins the node once.
    not_ready_client = SimpleNamespace(services_are_ready=lambda: False)
    spin_calls.clear()
    success, value = check_process_finished_parameter(
        not_ready_client, fake_node, '/move_to_start_example_controller'
    )
    assert (success, value) == (False, False)
    assert spin_calls == [(fake_node, 0.05)]


def test_wait_for_process_finished_always_destroys_param_client(clock, monkeypatch):
    destroyed = []
    monkeypatch.setattr(
        controller_test_utils,
        'AsyncParameterClient',
        lambda node, name: SimpleNamespace(
            services_are_ready=lambda: True,
            destroy=lambda: destroyed.append(name),
        ),
    )
    monkeypatch.setattr(
        controller_test_utils,
        'check_process_finished_parameter',
        lambda _param_client, _node, _name: (False, False),
    )

    fake_node = SimpleNamespace()
    client = FakeSessionClient()
    client.states[MOVE_TO_START_CONTROLLER] = 'inactive'
    ok, _ = wait_for_process_finished(
        fake_node, client, MOVE_TO_START_CONTROLLER, timeout_sec=0.5
    )
    assert not ok
    assert destroyed == [MOVE_TO_START_CONTROLLER]


def test_run_controller_in_session_measures_duration_after_active_and_settles(clock):
    class DelayedActivationClient(FakeSessionClient):
        def switch_controllers(
            self, activate=None, deactivate=None, strict=True, timeout_sec=10.0
        ):
            # Simulate a 0.2s switch RPC before the controller becomes active.
            clock.sleep(0.2)
            return super().switch_controllers(
                activate=activate,
                deactivate=deactivate,
                strict=strict,
                timeout_sec=timeout_sec,
            )

    client = DelayedActivationClient()
    fake_node = SimpleNamespace()

    ok, reason = run_controller_in_session(
        fake_node,
        client,
        'joint_impedance_example_controller',
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )

    assert ok
    assert reason == 'active for 5.0s'
    # Total elapsed = 0.2s activate RPC + 5.0s active monitoring + 0.2s deactivate RPC + settle.
    assert clock.now == pytest.approx(0.2 + 5.0 + 0.2 + POST_DEACTIVATE_SETTLE_SEC)


def test_run_controller_switch_sequence_mobile_fr3_duo_without_move_to_start(clock):
    client = FakeSessionClient()
    fake_node = SimpleNamespace()

    ok, reason = run_controller_switch_sequence(
        fake_node,
        client,
        MOBILE_FR3_DUO_CONTROLLERS,
        duration_sec=5.0,
        run_move_to_start_first=False,
    )

    assert ok
    assert reason == 'ran 1 controller(s)'
    assert ('load', MOVE_TO_START_CONTROLLER) not in client.operations
    assert ('load', 'mobile_fr3_duo_joint_impedance_example_controller') in client.operations


def test_run_controller_in_session_respects_unload_after(clock):
    client = FakeSessionClient()
    fake_node = SimpleNamespace()

    ok, reason = run_controller_in_session(
        fake_node,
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
        fake_node,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )
    assert ok
    assert CONTROLLER not in client.states

    # Default unload_after=True unloads all controllers including gripper_example_controller,
    # after waiting GRIPPER_POST_DEACTIVATE_SETTLE_SEC for the async stop service.
    before_gripper = clock.now
    ok, reason = run_controller_in_session(
        fake_node,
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
    fake_node = SimpleNamespace()

    ok, reason = run_controller_in_session(
        fake_node,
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
    fake_node = SimpleNamespace()

    ok, reason = run_controller_in_session(
        fake_node,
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
    fake_node = SimpleNamespace()

    ok, reason = run_controller_in_session(
        fake_node,
        client,
        CONTROLLER,
        duration_sec=5.0,
        run_move_to_start_first=False,
        unload_after=True,
    )

    assert not ok
    assert reason == f'failed to unload {CONTROLLER}'
    assert ('unload', CONTROLLER) in client.operations


def test_namespaced_names():
    assert controller_manager_name() == '/controller_manager'
    assert controller_manager_name('test_namespace') == '/test_namespace/controller_manager'
    assert namespaced_name(CONTROLLER, '/test_namespace/') == f'/test_namespace/{CONTROLLER}'
    assert namespaced_name(CONTROLLER) == f'/{CONTROLLER}'
