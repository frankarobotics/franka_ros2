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


"""
Controller lifecycle and single-session switching utilities for smoke tests.

This module provides common functionality for testing ROS 2 controllers:
- Controller state management and waiting
- Single-session controller switching across single-arm and multi-arm setups
- Running move_to_start controller and switching to target controllers
- Trajectory-aligned run durations so motion-generator controllers stop at zero velocity
"""

import atexit
import math
import os
from pathlib import Path
import socket
import tempfile
import time

from franka_bringup.testing.controller_service_client import (
    ControllerServiceClient,
)
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.node import Node as RclpyNode
from rclpy.task import Future
import yaml


MOVE_TO_START_CONTROLLER = 'move_to_start_example_controller'
FRANKA_ROBOT_STATE_BROADCASTER = 'franka_robot_state_broadcaster'
GRIPPER_EXAMPLE_CONTROLLER = 'gripper_example_controller'

RUN_DURATION_ENV_VAR = 'FRANKA_HW_TEST_CONTROLLER_RUN_SEC'
CASE_SELECTION_ENV_VAR = 'FRANKA_HW_TEST_CASES'
LOAD_GRIPPER_ENV_VAR = 'FRANKA_HW_TEST_LOAD_GRIPPER'
DEFAULT_RUN_DURATION_SEC = 5.0
GRIPPER_TCP_PORT = 1338
GRIPPER_PROBE_TIMEOUT_SEC = 1.5

CONTROLLER_MANAGER_SERVICE_TIMEOUT_SEC = 30.0
CONTROLLER_ACTIVATION_TIMEOUT_SEC = 45.0
CONTROLLER_INACTIVE_GRACE_SEC = 10.0
PROCESS_FINISHED_TIMEOUT_SEC = 30.0
CONTROLLER_STATE_POLL_INTERVAL_SEC = 0.5
POST_DEACTIVATE_SETTLE_SEC = 0.25
GRIPPER_POST_DEACTIVATE_SETTLE_SEC = 1.5

FULL_BODY_CONTROLLER_JOINTS = (
    'planar_x',
    'planar_y',
    'planar_theta',
    'left_fr3v2_joint1',
    'left_fr3v2_joint2',
    'left_fr3v2_joint3',
    'left_fr3v2_joint4',
    'left_fr3v2_joint5',
    'left_fr3v2_joint6',
    'left_fr3v2_joint7',
    'right_fr3v2_joint1',
    'right_fr3v2_joint2',
    'right_fr3v2_joint3',
    'right_fr3v2_joint4',
    'right_fr3v2_joint5',
    'right_fr3v2_joint6',
    'right_fr3v2_joint7',
)

# Zero-velocity period (seconds) for each periodic example controller:
# - joint_impedance and cartesian_impedance use 1 - cos(pi / 2.5 * t), so velocity is 0
#   at multiples of 2.5 s (full cycle at 5.0 s).
# - mobile_fr3_duo_joint_impedance commands cartesian velocity on the base with
#   1 - cos(2 * pi / 8.0 * t) (k_mobile_time_max_ = 8.0), so base velocity is 0 at
#   multiples of 8.0 s, while the arm joints use effort (torque) control
#   (1 - cos(pi / 2.5 * t), 5.0 s period), whose deactivation does not invoke
#   stopRobot() or trigger a motion-generator velocity discontinuity.
# - joint_impedance_with_ik, joint_position, cartesian_pose, cartesian_orientation,
#   cartesian_elbow, elbow use 1 - cos(pi / 5.0 * t), so velocity is 0 at multiples of 5.0 s.
# - joint_velocity uses 1 - cos(2 * pi / 8.0 * t), so velocity and acceleration
#   are 0 at multiples of 8.0 s.
# - cartesian_velocity uses 1 - cos(2 * pi / 4.0 * t), so velocity and acceleration
#   are 0 at multiples of 4.0 s.
CONTROLLER_TRAJECTORY_PERIOD_SEC = {
    'joint_impedance_example_controller': 5.0,
    'fr3_duo_joint_impedance_example_controller': 5.0,
    'mobile_fr3_duo_joint_impedance_example_controller': 8.0,
    'cartesian_impedance_example_controller': 5.0,
    'joint_impedance_with_ik_example_controller': 5.0,
    'joint_position_example_controller': 5.0,
    'cartesian_pose_example_controller': 5.0,
    'cartesian_orientation_example_controller': 5.0,
    'cartesian_elbow_example_controller': 5.0,
    'elbow_example_controller': 5.0,
    'joint_velocity_example_controller': 8.0,
    'cartesian_velocity_example_controller': 4.0,
}

SINGLE_ARM_HARDWARE_CONTROLLERS = [
    'gravity_compensation_example_controller',
    'joint_impedance_example_controller',
    'cartesian_impedance_example_controller',
    'joint_impedance_with_ik_example_controller',
    'model_example_controller',
    'joint_position_example_controller',
    'joint_velocity_example_controller',
    'cartesian_pose_example_controller',
    'cartesian_orientation_example_controller',
    'cartesian_elbow_example_controller',
    'cartesian_velocity_example_controller',
    'elbow_example_controller',
    'gripper_example_controller',
]

SINGLE_ARM_GAZEBO_CONTROLLERS = [
    'gravity_compensation_example_controller',
    'joint_impedance_example_controller',
    'cartesian_impedance_example_controller',
    'model_example_controller',
    'joint_position_example_controller',
    'joint_velocity_example_controller',
]

FR3_DUO_CONTROLLERS = [
    'fr3_duo_joint_impedance_example_controller',
]
MOBILE_FR3_DUO_CONTROLLERS = [
    'mobile_fr3_duo_joint_impedance_example_controller',
    'full_body_controller',
]

MOBILE_FR3_DUO_BASE_CONTROLLERS = [
    'joint_state_broadcaster',
    'swerve_drive_controller',
]

MOBILE_FR3_DUO_GAZEBO_BASE_CONTROLLERS = [
    'joint_state_broadcaster',
    'spine_joint_trajectory_controller',
    'swerve_ik_controller',
    'swerve_drive_controller',
]


def resolve_multi_robot_config_file(
    config_path: str | os.PathLike,
    cli_robot_ips: str = '',
) -> tuple[str, dict]:
    """
    Load a multi-robot YAML config file and optionally override ``robot_ips``.

    When ``cli_robot_ips`` is non-empty (e.g. ``"['172.16.0.5','172.16.0.6']"`` or
    ``"172.16.0.5,172.16.0.6"``), writes a temporary YAML file with ``robot_ips``
    overridden so ``fr3_duo.launch.py`` / ``mobile_fr3_duo.launch.py`` can consume
    it without modifying the checked-in config file.
    """
    resolved_path = Path(config_path)
    with resolved_path.open(encoding='utf-8') as config_file:
        configs = yaml.safe_load(config_file)
    config = next(iter(configs.values()))

    raw_ips = cli_robot_ips.strip()
    if not raw_ips:
        return str(resolved_path), config

    if raw_ips.startswith('['):
        config['robot_ips'] = raw_ips
    else:
        ips = [ip.strip().strip("'\"") for ip in raw_ips.split(',') if ip.strip()]
        config['robot_ips'] = '[' + ', '.join(f"'{ip}'" for ip in ips) + ']'

    with tempfile.NamedTemporaryFile(
        mode='w',
        suffix='.config.yaml',
        delete=False,
        encoding='utf-8',
    ) as temp_file:
        yaml.safe_dump(configs, temp_file, sort_keys=False)
        temp_path = temp_file.name
    atexit.register(lambda path=temp_path: Path(path).unlink(missing_ok=True))
    return temp_path, config


def is_gripper_reachable(
    robot_ip: str,
    port: int = GRIPPER_TCP_PORT,
    timeout_sec: float = GRIPPER_PROBE_TIMEOUT_SEC,
) -> bool:
    """Return True when the robot's Franka Hand TCP service port accepts connections."""
    host = robot_ip.strip()
    if not host:
        return False
    try:
        with socket.create_connection((host, port), timeout=timeout_sec):
            return True
    except OSError:
        return False


def resolve_load_gripper(
    robot_ip: str = '',
    config_default: str | bool = 'true',
) -> bool:
    """
    Resolve whether to load the gripper for hardware smoke tests.

    Reads ``FRANKA_HW_TEST_LOAD_GRIPPER``:
    - ``true`` / ``1`` / ``yes`` -> True
    - ``false`` / ``0`` / ``no`` -> False
    - unset / empty -> ``config_default``
    - ``auto`` -> when ``config_default`` is True and ``robot_ip`` is given, probes TCP
      port 1338 on ``robot_ip`` via :func:`is_gripper_reachable`, falling back to
      ``config_default`` when ``robot_ip`` is empty.

    Raises
    ------
    ValueError
        If ``FRANKA_HW_TEST_LOAD_GRIPPER`` has an unrecognized value.

    """
    if isinstance(config_default, bool):
        default_enabled = config_default
    else:
        default_enabled = str(config_default).strip().lower() in ('true', '1', 'yes')

    raw_value = os.environ.get(LOAD_GRIPPER_ENV_VAR, '').strip().lower()
    if raw_value in ('true', '1', 'yes'):
        return True
    if raw_value in ('false', '0', 'no'):
        return False
    if raw_value not in ('', 'auto'):
        raise ValueError(
            f"{LOAD_GRIPPER_ENV_VAR} must be 'true', 'false', or 'auto', "
            f'got {raw_value!r}'
        )

    if raw_value == '':
        return default_enabled
    if not default_enabled:
        return False
    if robot_ip.strip():
        return is_gripper_reachable(robot_ip)
    return default_enabled


class AsyncParameterClient:
    """Asynchronous parameter client for querying controller node parameters."""

    def __init__(self, node: RclpyNode, controller_node_name: str):
        self.node = node
        self._get_parameter_client = self.node.create_client(
            GetParameters, f'{controller_node_name}/get_parameters'
        )

    def get_parameters(self, names: list) -> Future:
        request = GetParameters.Request()
        request.names = names
        future = self._get_parameter_client.call_async(request)
        return future

    def services_are_ready(self) -> bool:
        return self._get_parameter_client.service_is_ready()

    def destroy(self) -> None:
        self.node.destroy_client(self._get_parameter_client)


def check_process_finished_parameter(
    param_client: AsyncParameterClient,
    node: RclpyNode,
    controller_node_name: str,
) -> tuple[bool, bool]:
    """
    Check the process_finished parameter from a controller node.

    Returns
    -------
    tuple[bool, bool]
        (success, value) where success indicates if the parameter was read successfully,
        and value is the boolean value of process_finished (only valid if success is True).

    """
    logger = node.get_logger()

    if not param_client.services_are_ready():
        rclpy.spin_once(node, timeout_sec=0.05)
        if not param_client.services_are_ready():
            logger.debug(
                f'Parameter service for {controller_node_name} no longer available'
            )
            return (False, False)

    try:
        future = param_client.get_parameters(['process_finished'])
        timeout_count = 0
        max_spin_count = 20
        while not future.done() and timeout_count < max_spin_count:
            rclpy.spin_once(node, timeout_sec=0.05)
            timeout_count += 1

        if not future.done():
            logger.debug(
                'Parameter get_parameters future did not complete within timeout'
            )
            return (False, False)

        try:
            result = future.result()
            param_values = result.values if hasattr(result, 'values') else []
            if param_values and len(param_values) > 0:
                param_value = param_values[0]
                if hasattr(param_value, 'bool_value'):
                    process_finished = param_value.bool_value
                    logger.debug(
                        f'Read process_finished={process_finished} from {controller_node_name}'
                    )
                    return (True, process_finished)
                logger.debug(
                    'ParameterValue for process_finished does not have bool_value attribute.'
                )
                return (False, False)
            return (False, False)
        except Exception as e:
            logger.debug(f'Error getting result from parameter future: {e}')
            return (False, False)
    except Exception as e:
        logger.debug(
            f'Error checking process_finished parameter: {e}. '
            f'Will retry on next iteration.'
        )
        return (False, False)


def get_controller_run_duration_sec(controller_name: str | None = None) -> float:
    """
    Return how long the controller under test has to keep running in seconds.

    Reads ``FRANKA_HW_TEST_CONTROLLER_RUN_SEC``; falls back to ``DEFAULT_RUN_DURATION_SEC``
    if unset or empty. When ``controller_name`` is a motion-generator controller with a
    periodic velocity profile in ``CONTROLLER_TRAJECTORY_PERIOD_SEC``, the duration is
    rounded up to the nearest positive multiple of its zero-velocity period so the
    controller is deactivated at zero velocity.

    Raises
    ------
    ValueError
        If the configured value is not a non-negative number.

    """
    raw_value = os.environ.get(RUN_DURATION_ENV_VAR, '').strip()
    if not raw_value:
        base_duration = DEFAULT_RUN_DURATION_SEC
    else:
        try:
            base_duration = float(raw_value)
        except ValueError as error:
            raise ValueError(
                f'{RUN_DURATION_ENV_VAR} must be a number of seconds, got {raw_value!r}'
            ) from error
        if base_duration < 0.0:
            raise ValueError(
                f'{RUN_DURATION_ENV_VAR} must not be negative, got {base_duration}'
            )

    if controller_name in CONTROLLER_TRAJECTORY_PERIOD_SEC and base_duration > 0.0:
        period = CONTROLLER_TRAJECTORY_PERIOD_SEC[controller_name]
        return float(math.ceil(base_duration / period) * period)
    return base_duration


def get_selected_controllers(
    controllers: list[str] | None = None,
    *,
    load_gripper: bool = True,
) -> list[str]:
    """
    Return the controllers selected via ``FRANKA_HW_TEST_CASES`` (or all ``controllers``).

    Defaults to ``SINGLE_ARM_HARDWARE_CONTROLLERS`` when ``controllers`` is None,
    and excludes ``gripper_example_controller`` when ``load_gripper`` is False.
    """
    available = [
        name
        for name in (
            SINGLE_ARM_HARDWARE_CONTROLLERS if controllers is None else controllers
        )
        if load_gripper or name != GRIPPER_EXAMPLE_CONTROLLER
    ]
    raw_value = os.environ.get(CASE_SELECTION_ENV_VAR, '').strip()
    if not raw_value:
        return available
    requested = list(
        dict.fromkeys(item.strip() for item in raw_value.split(',') if item.strip())
    )
    unknown = [name for name in requested if name not in available]
    selected = [name for name in available if name in requested]
    if not selected or unknown:
        raise ValueError(
            f'no controllers match {CASE_SELECTION_ENV_VAR}={raw_value!r} '
            f'(unknown: {unknown})'
        )
    return selected


def namespaced_name(name: str, namespace: str = '') -> str:
    """Return the fully qualified name of a node in a robot namespace."""
    namespace = namespace.strip('/')
    return f'/{namespace}/{name}' if namespace else f'/{name}'


def controller_manager_name(namespace: str = '') -> str:
    """Return the fully qualified controller_manager name for a robot namespace."""
    return namespaced_name('controller_manager', namespace)


def get_controller_state(client: ControllerServiceClient, controller_name: str):
    """Return the controller's lifecycle state, or None if it is not loaded."""
    for controller in client.list_controllers():
        if controller.name == controller_name:
            return controller.state
    return None


def _post_deactivate_settle_sec(controller_name: str) -> float:
    """Return the settle duration after deactivating ``controller_name``."""
    if controller_name == GRIPPER_EXAMPLE_CONTROLLER:
        return GRIPPER_POST_DEACTIVATE_SETTLE_SEC
    return POST_DEACTIVATE_SETTLE_SEC


def ensure_controller_inactive(
    client: ControllerServiceClient,
    controller_name: str,
    timeout_sec: float = CONTROLLER_ACTIVATION_TIMEOUT_SEC,
) -> tuple[bool, str]:
    """
    Ensure ``controller_name`` is loaded, configured, and in the ``inactive`` state.

    If already ``inactive``, returns immediately without reloading. If ``active``,
    deactivates it first.
    """
    state = get_controller_state(client, controller_name)
    if state == 'inactive':
        return True, 'inactive'

    if state == 'active':
        if not client.switch_controllers(
            deactivate=[controller_name], strict=False, timeout_sec=timeout_sec
        ):
            return False, f'failed to deactivate active {controller_name}'
        time.sleep(_post_deactivate_settle_sec(controller_name))

    if state is None:
        if not client.load_controller(controller_name, timeout_sec=timeout_sec):
            return False, f'failed to load {controller_name}'
        state = 'unconfigured'

    if state == 'unconfigured':
        if not client.configure_controller(controller_name, timeout_sec=timeout_sec):
            return False, f'failed to configure {controller_name}'

    if not client.wait_for_controller_state(
        controller_name, ['inactive'], timeout_sec=timeout_sec
    ):
        last_state = get_controller_state(client, controller_name) or 'not loaded'
        return False, f'did not reach inactive state (last state: {last_state})'
    return True, 'inactive'


def wait_for_controller_active(
    client: ControllerServiceClient,
    controller_name: str,
    timeout_sec: float = CONTROLLER_ACTIVATION_TIMEOUT_SEC,
    inactive_grace_sec: float = CONTROLLER_INACTIVE_GRACE_SEC,
) -> tuple[bool, str]:
    """
    Wait until a controller is 'active'.

    Gives up early if the controller stays 'inactive' for ``inactive_grace_sec``, which
    means its activation was rejected, or it was deactivated again by a hardware error
    faster than the state is polled.

    Returns
    -------
    tuple[bool, str]
        (active, reason) where reason describes why the controller did not become active.

    """
    deadline = time.monotonic() + timeout_sec
    inactive_since = None
    state = None
    while True:
        state = get_controller_state(client, controller_name)
        now = time.monotonic()
        if state == 'active':
            return True, 'active'
        if state == 'inactive':
            inactive_since = inactive_since or now
            if now - inactive_since >= inactive_grace_sec:
                return False, (f'stayed inactive for {inactive_grace_sec:.0f}s (activation '
                               f'rejected, or deactivated right away by a hardware error)')
        else:
            inactive_since = None
        if now >= deadline:
            last_state = state or 'not loaded'
            return False, f'not active after {timeout_sec:.0f}s (last state: {last_state})'
        time.sleep(CONTROLLER_STATE_POLL_INTERVAL_SEC)


def monitor_controller_active(
    client: ControllerServiceClient,
    controller_name: str,
    duration_sec: float,
) -> tuple[bool, str]:
    """
    Check that a controller stays 'active' for ``duration_sec``.

    The controller_manager deactivates controllers when their hardware reports an error,
    so leaving the active state is how a failing controller shows up.

    Returns
    -------
    tuple[bool, str]
        (kept_running, reason) where reason describes when and how the controller stopped.

    """
    start = time.monotonic()
    consecutive_missing = 0
    while True:
        elapsed = time.monotonic() - start
        state = get_controller_state(client, controller_name)
        if state is None:
            consecutive_missing += 1
            if consecutive_missing > 1:
                return False, (
                    f'left the active state after {elapsed:.1f}s (state: not loaded)'
                )
        elif state != 'active':
            return False, (
                f'left the active state after {elapsed:.1f}s (state: {state})'
            )
        else:
            consecutive_missing = 0
        if elapsed >= duration_sec:
            return True, f'active for {elapsed:.1f}s'
        time.sleep(min(CONTROLLER_STATE_POLL_INTERVAL_SEC, duration_sec - elapsed))


def wait_for_process_finished(
    node: RclpyNode,
    client: ControllerServiceClient,
    controller_name: str,
    controller_node_name: str = None,
    timeout_sec: float = PROCESS_FINISHED_TIMEOUT_SEC,
) -> tuple[bool, str]:
    """
    Wait until an active controller sets its ``process_finished`` parameter.

    Stops waiting as soon as the controller leaves the active state.

    Returns
    -------
    tuple[bool, str]
        (finished, reason) where reason describes why the controller did not finish.

    """
    target_node_name = controller_node_name or controller_name
    param_client = AsyncParameterClient(node, target_node_name)
    try:
        start = time.monotonic()
        consecutive_missing = 0
        while True:
            elapsed = time.monotonic() - start
            success, finished = check_process_finished_parameter(
                param_client, node, target_node_name
            )
            if success and finished:
                return True, f'finished after {elapsed:.1f}s'
            state = get_controller_state(client, controller_name)
            if state is None:
                consecutive_missing += 1
                if consecutive_missing > 1:
                    return False, (
                        f'left the active state after {elapsed:.1f}s before finishing '
                        '(state: not loaded)'
                    )
            elif state != 'active':
                return False, (
                    f'left the active state after {elapsed:.1f}s before finishing '
                    f'(state: {state})'
                )
            else:
                consecutive_missing = 0
            if elapsed >= timeout_sec:
                return False, f'did not finish within {timeout_sec:.0f}s'
            time.sleep(0.2)
    finally:
        param_client.destroy()


def run_move_to_start(
    node: RclpyNode,
    client: ControllerServiceClient,
    *,
    namespace: str = '',
    timeout_sec: float = PROCESS_FINISHED_TIMEOUT_SEC,
    deactivate_when_done: bool = True,
) -> tuple[bool, str]:
    """
    Run ``move_to_start_example_controller`` to completion in an existing session.

    Loads and configures ``move_to_start_example_controller`` (whose ``on_configure``
    synchronously resets ``process_finished`` to False), activates it, waits for
    ``process_finished`` to become True, and optionally deactivates and unloads it so the
    next run's ``on_configure`` resets ``process_finished`` again before activation.
    """
    ready, reason = ensure_controller_inactive(
        client, MOVE_TO_START_CONTROLLER, timeout_sec=timeout_sec
    )
    if not ready:
        return False, reason

    if not client.switch_controllers(
        activate=[MOVE_TO_START_CONTROLLER], timeout_sec=timeout_sec
    ):
        return False, f'failed to activate {MOVE_TO_START_CONTROLLER}'

    node_name = namespaced_name(MOVE_TO_START_CONTROLLER, namespace)
    finished, finish_reason = wait_for_process_finished(
        node,
        client,
        MOVE_TO_START_CONTROLLER,
        node_name,
        timeout_sec=timeout_sec,
    )
    if not finished:
        if client.switch_controllers(
            deactivate=[MOVE_TO_START_CONTROLLER], strict=False, timeout_sec=timeout_sec
        ):
            time.sleep(POST_DEACTIVATE_SETTLE_SEC)
            client.unload_controller(MOVE_TO_START_CONTROLLER, timeout_sec=timeout_sec)
        return False, finish_reason

    if deactivate_when_done:
        if not client.switch_controllers(
            deactivate=[MOVE_TO_START_CONTROLLER], strict=False, timeout_sec=timeout_sec
        ):
            return False, f'failed to deactivate {MOVE_TO_START_CONTROLLER}'
        time.sleep(POST_DEACTIVATE_SETTLE_SEC)
        if not client.unload_controller(MOVE_TO_START_CONTROLLER, timeout_sec=timeout_sec):
            return False, f'failed to unload {MOVE_TO_START_CONTROLLER}'

    return True, finish_reason


def run_controller_in_session(
    node: RclpyNode | None,
    client: ControllerServiceClient,
    controller_name: str,
    *,
    namespace: str = '',
    duration_sec: float | None = None,
    run_move_to_start_first: bool = True,
    unload_after: bool = True,
) -> tuple[bool, str]:
    """
    Run a single controller inside an existing ``ros2_control_node`` session.

    1. Optionally activates ``move_to_start_example_controller``, waits for
       ``process_finished``, and deactivates it so the robot is at the start pose in
       ``RobotMode::kIdle`` before the target controller configures.
    2. Loads and configures ``controller_name`` to ``inactive``.
    3. Activates ``controller_name`` and monitors that it stays ``active`` for its
       trajectory-aligned run duration.
    4. Deactivates (and unloads unless ``unload_after=False``) ``controller_name``.
    """
    if run_move_to_start_first and controller_name != MOVE_TO_START_CONTROLLER:
        moved, move_reason = run_move_to_start(
            node, client, namespace=namespace, deactivate_when_done=True
        )
        if not moved:
            return False, f'{MOVE_TO_START_CONTROLLER} before {controller_name}: {move_reason}'

    ready, ready_reason = ensure_controller_inactive(client, controller_name)
    if not ready:
        return False, ready_reason

    activated = False
    ok = False
    reason = ''
    try:
        if not client.switch_controllers(activate=[controller_name]):
            return False, f'failed to activate {controller_name}'
        activated = True

        active, active_reason = wait_for_controller_active(client, controller_name)
        if not active:
            reason = active_reason
        else:
            target_duration = (
                get_controller_run_duration_sec(controller_name)
                if duration_sec is None
                else duration_sec
            )
            ok, reason = monitor_controller_active(
                client,
                controller_name,
                target_duration,
            )
    finally:
        deactivated_ok = True
        if activated and get_controller_state(client, controller_name) != 'inactive':
            deactivated_ok = client.switch_controllers(
                deactivate=[controller_name], strict=False
            )
            post_state = (
                get_controller_state(client, controller_name)
                if deactivated_ok
                else None
            )
            if deactivated_ok and post_state == 'inactive':
                time.sleep(_post_deactivate_settle_sec(controller_name))
            else:
                if deactivated_ok:
                    deactivated_ok = False
                    deactivate_msg = (
                        f'after deactivating {controller_name}, state is '
                        f'{post_state or "not loaded"} (expected inactive)'
                    )
                else:
                    deactivate_msg = f'failed to deactivate {controller_name}'
                reason = (
                    f'{reason}; {deactivate_msg}'
                    if not ok and reason
                    else deactivate_msg
                )
                ok = False
        if (
            deactivated_ok
            and unload_after
            and controller_name != MOVE_TO_START_CONTROLLER
        ):
            state = get_controller_state(client, controller_name)
            if state in ('inactive', 'unconfigured'):
                if not client.unload_controller(controller_name):
                    unload_msg = f'failed to unload {controller_name}'
                    reason = (
                        f'{reason}; {unload_msg}'
                        if not ok and reason
                        else unload_msg
                    )
                    ok = False

    return ok, reason


def run_controller_switch_sequence(
    node: RclpyNode,
    client: ControllerServiceClient,
    controllers: list[str],
    *,
    namespace: str = '',
    duration_sec: float | None = None,
    run_move_to_start_first: bool = True,
) -> tuple[bool, str]:
    """
    Run a sequence of controllers in a single ``ros2_control_node`` session.

    Reusable across single-arm FR3 (`run_move_to_start_first=True`) and multi-arm /
    Mobile FR3 Duo (`run_move_to_start_first=False`) setups.
    """
    for controller_name in controllers:
        ok, reason = run_controller_in_session(
            node,
            client,
            controller_name,
            namespace=namespace,
            duration_sec=duration_sec,
            run_move_to_start_first=run_move_to_start_first,
        )
        if not ok:
            return False, f'{controller_name}: {reason}'
    return True, f'ran {len(controllers)} controller(s)'
