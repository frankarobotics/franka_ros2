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

from pathlib import Path
from types import SimpleNamespace

from franka_smoke_tests import controller_test_utils
from franka_smoke_tests.controller_test_utils import (
    AsyncParameterClient,
    CASE_SELECTION_ENV_VAR,
    check_process_finished_parameter,
    controller_manager_name,
    DEFAULT_RUN_DURATION_SEC,
    ensure_controller_inactive,
    FR3_DUO_CONTROLLERS,
    get_controller_run_duration_sec,
    get_selected_controllers,
    GRIPPER_EXAMPLE_CONTROLLER,
    is_gripper_reachable,
    LOAD_GRIPPER_ENV_VAR,
    MOBILE_FR3_DUO_BASE_CONTROLLERS,
    MOBILE_FR3_DUO_CONTROLLERS,
    MOBILE_FR3_DUO_GAZEBO_BASE_CONTROLLERS,
    monitor_controller_active,
    MOVE_TO_START_CONTROLLER,
    namespaced_name,
    resolve_load_gripper,
    resolve_multi_robot_config_file,
    RUN_DURATION_ENV_VAR,
    SINGLE_ARM_GAZEBO_CONTROLLERS,
    SINGLE_ARM_HARDWARE_CONTROLLERS,
    wait_for_controller_active,
    wait_for_process_finished,
)
import pytest
import yaml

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
    """Stateful fake ControllerServiceClient for lifecycle tests."""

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

    not_ready_client = SimpleNamespace(services_are_ready=lambda: False)
    spin_calls.clear()
    success, value = check_process_finished_parameter(
        not_ready_client, fake_node, '/move_to_start_example_controller'
    )
    assert (success, value) == (False, False)
    assert spin_calls == [(fake_node, 0.05)]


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
    assert get_controller_run_duration_sec('fr3_duo_joint_impedance_example_controller') == 5.0
    assert (
        get_controller_run_duration_sec(
            'mobile_fr3_duo_joint_impedance_example_controller'
        )
        == 8.0
    )
    assert get_controller_run_duration_sec('cartesian_impedance_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_impedance_with_ik_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_position_example_controller') == 5.0
    assert get_controller_run_duration_sec('joint_velocity_example_controller') == 8.0
    assert get_controller_run_duration_sec('cartesian_velocity_example_controller') == 8.0

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, '4')
    assert get_controller_run_duration_sec('cartesian_velocity_example_controller') == 4.0
    assert get_controller_run_duration_sec('joint_impedance_example_controller') == 5.0
    assert get_controller_run_duration_sec('fr3_duo_joint_impedance_example_controller') == 5.0
    assert (
        get_controller_run_duration_sec(
            'mobile_fr3_duo_joint_impedance_example_controller'
        )
        == 8.0
    )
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


def test_namespaced_names():
    assert controller_manager_name() == '/controller_manager'
    assert controller_manager_name('test_namespace') == '/test_namespace/controller_manager'
    assert namespaced_name(CONTROLLER, '/test_namespace/') == f'/test_namespace/{CONTROLLER}'
    assert namespaced_name(CONTROLLER) == f'/{CONTROLLER}'


def test_canonical_controller_lists():
    assert SINGLE_ARM_GAZEBO_CONTROLLERS == [
        'gravity_compensation_example_controller',
        'joint_impedance_example_controller',
        'cartesian_impedance_example_controller',
        'model_example_controller',
        'joint_position_example_controller',
        'joint_velocity_example_controller',
    ]
    assert FR3_DUO_CONTROLLERS == ['fr3_duo_joint_impedance_example_controller']
    assert MOBILE_FR3_DUO_CONTROLLERS == [
        'mobile_fr3_duo_joint_impedance_example_controller',
        'full_body_controller',
    ]
    assert MOBILE_FR3_DUO_BASE_CONTROLLERS == [
        'joint_state_broadcaster',
        'swerve_drive_controller',
    ]
    assert MOBILE_FR3_DUO_GAZEBO_BASE_CONTROLLERS == [
        'joint_state_broadcaster',
        'spine_joint_trajectory_controller',
        'swerve_ik_controller',
        'swerve_drive_controller',
    ]


def test_resolve_multi_robot_config_file_overrides_robot_ips(tmp_path):
    source_yaml = tmp_path / 'test_fr3_duo.config.yaml'
    source_yaml.write_text(
        'FR3_DUO:\n'
        '  robot_types: "[\'fr3v2\', \'fr3v2\']"\n'
        '  robot_ips: "[\'\', \'\']"\n'
        '  namespace: "duo"\n',
        encoding='utf-8',
    )

    unchanged_path, unchanged_cfg = resolve_multi_robot_config_file(source_yaml, '')
    assert unchanged_path == str(source_yaml)
    assert unchanged_cfg['robot_ips'] == "['', '']"
    assert unchanged_cfg['namespace'] == 'duo'

    override_path, override_cfg = resolve_multi_robot_config_file(
        source_yaml, "['172.16.0.5', '172.16.0.6']"
    )
    try:
        assert override_path != str(source_yaml)
        assert override_cfg['robot_ips'] == "['172.16.0.5', '172.16.0.6']"
        loaded = yaml.safe_load(Path(override_path).read_text(encoding='utf-8'))
        assert loaded['FR3_DUO']['robot_ips'] == "['172.16.0.5', '172.16.0.6']"
    finally:
        Path(override_path).unlink(missing_ok=True)

    csv_path, csv_cfg = resolve_multi_robot_config_file(
        source_yaml, '172.16.0.5,172.16.0.6'
    )
    try:
        assert csv_cfg['robot_ips'] == "['172.16.0.5', '172.16.0.6']"
    finally:
        Path(csv_path).unlink(missing_ok=True)
