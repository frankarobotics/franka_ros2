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
Shared utilities for controller integration tests.

This module provides common functionality for testing ROS2 controllers:
- Controller state management and waiting
- Controller switching
- Running move_to_start controller and switching to target controllers
- Simple smoke tests that verify controllers run without errors
- Checks that the controller under test actually became active and kept running
"""

import os
import time

from franka_bringup.testing.controller_service_client import (
    ControllerServiceClient,
)
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.node import Node as RclpyNode
from rclpy.task import Future


# Controller name for moving robot to start position
MOVE_TO_START_CONTROLLER = 'move_to_start_example_controller'

RUN_DURATION_ENV_VAR = 'FRANKA_HW_TEST_CONTROLLER_RUN_SEC'
DEFAULT_RUN_DURATION_SEC = 5.0

CONTROLLER_MANAGER_SERVICE_TIMEOUT_SEC = 30.0
# The spawners are started with '--controller-manager-timeout 30' and need some
# additional time to load and configure the controller.
CONTROLLER_ACTIVATION_TIMEOUT_SEC = 45.0
# A controller that stays 'inactive' this long after being configured failed to activate.
CONTROLLER_INACTIVE_GRACE_SEC = 10.0
PROCESS_FINISHED_TIMEOUT_SEC = 30.0
CONTROLLER_STATE_POLL_INTERVAL_SEC = 0.5


class AsyncParameterClient:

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


def check_process_finished_parameter(
    param_client: AsyncParameterClient,
    node: RclpyNode,
    controller_node_name: str,
) -> tuple[bool, bool]:
    """
    Check the process_finished parameter from a controller node.

    Args
    ----
    param_client : AsyncParameterClient
        The parameter client for the controller node.
    node : RclpyNode
        The ROS2 node for spinning.
    controller_node_name : str
        Name of the controller node (for logging).

    Returns
    -------
    tuple[bool, bool]
        (success, value) where success indicates if the parameter was read successfully,
        and value is the boolean value of process_finished (only valid if success is True).

    """
    logger = node.get_logger()

    # Check if services are still ready
    if not param_client.services_are_ready():
        logger.debug(
            f'Parameter service for {controller_node_name} no longer available'
        )
        return (False, False)

    try:
        future = param_client.get_parameters(['process_finished'])
        # Spin until future completes or timeout (max 1.0s)
        timeout_count = 0
        max_spin_count = 20  # 20 * 0.05s = 1.0s max wait
        while not future.done() and timeout_count < max_spin_count:
            rclpy.spin_once(node, timeout_sec=0.05)
            timeout_count += 1

        if not future.done():
            # Future didn't complete within timeout
            logger.debug(
                'Parameter get_parameters future did not complete within timeout'
            )
            return (False, False)

        try:
            result = future.result()
            # Access the .values attribute which contains the list of ParameterValue objects
            param_values = result.values if hasattr(result, 'values') else []
            if param_values and len(param_values) > 0:
                # ParameterValue has type-specific attributes (bool_value, string_value, etc.)
                param_value = param_values[0]
                # For boolean parameters, use bool_value
                if hasattr(param_value, 'bool_value'):
                    process_finished = param_value.bool_value
                    logger.debug(
                        f'Read process_finished={process_finished} from {controller_node_name}'
                    )
                    return (True, process_finished)
                else:
                    logger.debug(
                        f'ParameterValue for process_finished does not have bool_value attribute. '
                        f'Type: {param_value.type if hasattr(param_value, "type") else "unknown"}'
                    )
                    return (False, False)
            else:
                return (False, False)
        except Exception as e:
            logger.debug(f'Error getting result from parameter future: {e}')
            return (False, False)
    except Exception as e:
        # If parameter access fails, log and return failure
        logger.debug(
            f'Error checking process_finished parameter: {e}. '
            f'Will retry on next iteration.'
        )
        return (False, False)


def get_controller_run_duration_sec() -> float:
    """
    Return how long the controller under test has to keep running in seconds.

    Reads ``FRANKA_HW_TEST_CONTROLLER_RUN_SEC``; falls back to ``DEFAULT_RUN_DURATION_SEC``
    if unset or empty.

    Raises
    ------
    ValueError
        If the configured value is not a non-negative number.

    """
    raw_value = os.environ.get(RUN_DURATION_ENV_VAR, '').strip()
    if not raw_value:
        return DEFAULT_RUN_DURATION_SEC
    try:
        duration_sec = float(raw_value)
    except ValueError as error:
        raise ValueError(
            f'{RUN_DURATION_ENV_VAR} must be a number of seconds, got {raw_value!r}'
        ) from error
    if duration_sec < 0.0:
        raise ValueError(f'{RUN_DURATION_ENV_VAR} must not be negative, got {duration_sec}')
    return duration_sec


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
    while True:
        elapsed = time.monotonic() - start
        state = get_controller_state(client, controller_name)
        if state != 'active':
            return False, (f'left the active state after {elapsed:.1f}s '
                           f'(state: {state or "not loaded"})')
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
    param_client = AsyncParameterClient(node, controller_node_name or controller_name)
    start = time.monotonic()
    while True:
        elapsed = time.monotonic() - start
        success, finished = check_process_finished_parameter(
            param_client, node, controller_node_name or controller_name
        )
        if success and finished:
            return True, f'finished after {elapsed:.1f}s'
        state = get_controller_state(client, controller_name)
        if state is not None and state != 'active':
            return False, (f'left the active state after {elapsed:.1f}s before finishing '
                           f'(state: {state})')
        if elapsed >= timeout_sec:
            return False, f'did not finish within {timeout_sec:.0f}s'
        time.sleep(0.2)


def run_move_to_start_and_switch_to_target_controller(
    node: RclpyNode,
    target_controller: str,
    wait_duration_sec: float = 30.0,
    controller_manager_name: str = '/controller_manager',
) -> bool:
    """
    Run move_to_start_example_controller and wait for it to complete.

    This function loads, configures, and activates the move_to_start controller,
    then waits for it to complete by checking the process_finished parameter.
    If the parameter service is not available, it falls back to waiting for
    a fixed duration. After completion, it performs an atomic switch to the
    target controller.

    Args
    ----
    node : RclpyNode
        The ROS2 node for service clients
    target_controller : str
        Name of the controller to switch to after move_to_start completes
    wait_duration_sec : float
        Maximum duration to wait for move_to_start to complete (default 30s).
        Used as timeout if process_finished parameter is not available.
    controller_manager_name : str
        Name of the controller manager node

    Returns
    -------
    bool
        True if move_to_start completed successfully, False otherwise

    """
    logger = node.get_logger()
    logger.info(
        f'Running {MOVE_TO_START_CONTROLLER} to move robot to start position...'
    )

    client = ControllerServiceClient(node, controller_manager_name)
    try:
        # Wait for services to be available
        if not client.wait_for_services():
            return False

        # Step 1: Load the controller
        if not client.load_controller(MOVE_TO_START_CONTROLLER):
            return False

        # Step 2: Configure the controller
        if not client.configure_controller(MOVE_TO_START_CONTROLLER):
            client.unload_controller(MOVE_TO_START_CONTROLLER)
            return False

        # Step 3: Activate the controller
        if not client.switch_controllers(activate=[MOVE_TO_START_CONTROLLER]):
            client.unload_controller(MOVE_TO_START_CONTROLLER)
            return False

        # Step 4: Wait for move_to_start to complete by checking process_finished parameter.
        # Without it the robot is not at the start pose, so the target controller must not run.
        logger.info(
            f'Waiting for {MOVE_TO_START_CONTROLLER} to complete '
            f'(checking process_finished parameter, max {wait_duration_sec}s)...'
        )
        finished, reason = wait_for_process_finished(
            node, client, MOVE_TO_START_CONTROLLER, timeout_sec=wait_duration_sec
        )
        if not finished:
            logger.error(f'{MOVE_TO_START_CONTROLLER} {reason}')
            return False
        logger.info(f'{MOVE_TO_START_CONTROLLER} {reason}')

        # Step 5: Wait for target controller to be ready (inactive state)
        # The launch file spawns it with --inactive, so it should be in 'inactive' state
        logger.info(
            f'Waiting for {target_controller} to be ready (inactive state)...'
        )
        if not client.wait_for_controller_state(
            target_controller,
            ['inactive', 'configured'],
            timeout_sec=wait_duration_sec,
        ):
            logger.error(
                f'{target_controller} is not ready for activation. '
                f'Make sure it was spawned with --inactive flag.'
            )
            return False

        # Step 6: Atomic switch from move_to_start to target controller
        logger.info(
            f'Switching from {MOVE_TO_START_CONTROLLER} to {target_controller}...'
        )
        if not client.switch_controllers(
            activate=[target_controller],
            deactivate=[MOVE_TO_START_CONTROLLER],
            strict=False,
        ):
            logger.error(f'Failed to switch to {target_controller}')
            return False

        # Cleanup the move_to_start controller
        client.unload_controller(MOVE_TO_START_CONTROLLER)

        logger.info('Robot is now at start position')
        return True

    finally:
        client.destroy()


def run_controller_smoke_test(
    test_case, controller_name: str, test_duration_sec: float = 10.0
):
    """
    Run a simple smoke test for a controller.

    The controller has to become active and stay active for a fixed duration; the test
    fails otherwise.

    Args:
    ----
    test_case : unittest.TestCase
        The unittest.TestCase instance.
    controller_name : str
        Name of the controller being tested.
    test_duration_sec : float
        Duration to run the controller (default 10 seconds).

    """
    logger = test_case.link_node.get_logger()
    client = ControllerServiceClient(test_case.link_node)
    try:
        active, reason = wait_for_controller_active(client, controller_name)
        if not active:
            test_case.fail(f'{controller_name} did not become active: {reason}')

        logger.info(
            f'Controller {controller_name} is running. Monitoring for {test_duration_sec}s...'
        )
        kept_running, reason = monitor_controller_active(
            client, controller_name, test_duration_sec
        )
        if not kept_running:
            test_case.fail(f'{controller_name} {reason}')
        logger.info(f'Controller {controller_name} ran successfully: {reason}')
    finally:
        client.destroy()
