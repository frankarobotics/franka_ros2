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

"""Single-session FR3 controller-switching smoke test (real hardware and Gazebo)."""

import os
from pathlib import Path
import sys
import time
import unittest

from action_msgs.msg import GoalStatus
from franka_bringup.testing.controller_service_client import ControllerServiceClient
from franka_bringup.testing.fake_hardware_test_base import (
    collect_unexpected_error_lines,
    CONTROLLER_STATE_TIMEOUT,
    DEFAULT_SHUTDOWN_IGNORE_PATTERNS,
    FakeHardwareTestBase,
)
from franka_msgs.action import Move
from franka_smoke_tests.controller_test_utils import (
    controller_manager_name,
    ensure_controller_inactive,
    FRANKA_ROBOT_STATE_BROADCASTER,
    get_selected_controllers,
    MOVE_TO_START_CONTROLLER,
    namespaced_name,
    POST_DEACTIVATE_SETTLE_SEC,
    resolve_load_gripper,
    run_controller_in_session,
    SINGLE_ARM_GAZEBO_CONTROLLERS,
    SINGLE_ARM_HARDWARE_CONTROLLERS,
    wait_for_controller_active,
)
from franka_smoke_tests.motion_test_utils import ensure_gz_sim_not_running
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
import yaml


ROBOT_TYPE_ENV_VAR = 'FRANKA_HW_TEST_ROBOT_TYPE'
GRIPPER_ACTION_TIMEOUT_SEC = 30.0
GRIPPER_TEST_WIDTHS = (0.04, 0.08)
GRIPPER_SPEED = 0.1
GRIPPER_WIDTH_TOLERANCE_M = 0.015
IN_RUN_IGNORE_PATTERNS = [
    'No 3D sensor plugin(s) defined for octomap updates',
]
SHUTDOWN_IGNORE_PATTERNS = DEFAULT_SHUTDOWN_IGNORE_PATTERNS + IN_RUN_IGNORE_PATTERNS

INITIAL_GAZEBO_CONTROLLER = 'gravity_compensation_example_controller'
EXPECTED_FR3_JOINTS = {f'fr3_joint{idx}' for idx in range(1, 8)}


def _load_test_config(config_name: str = 'test_0.config.yaml') -> dict:
    config_path = Path(__file__).resolve().parent / 'config' / config_name
    with config_path.open(encoding='utf-8') as config_file:
        configs = yaml.safe_load(config_file)
    return next(iter(configs.values()))


def _resolve_cli_launch_arg(arg_name: str, default: str = '') -> str:
    prefix = f'{arg_name}:='
    for arg in sys.argv[1:]:
        if arg.startswith(prefix):
            return arg[len(prefix):]
    return default


USE_GAZEBO = _resolve_cli_launch_arg('use_gazebo', 'false').lower() == 'true'


def generate_test_description():
    """Launch FR3 controller-switching session on real hardware or in Gazebo."""
    if USE_GAZEBO:
        os.environ['GZ_IP'] = '127.0.0.1'
        ensure_gz_sim_not_running()

        gazebo_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [
                            FindPackageShare('franka_gazebo_bringup'),
                            'launch',
                            'gazebo_franka_arm_example_controller.launch.py',
                        ]
                    )
                ]
            ),
            launch_arguments={
                'robot_type': 'fr3',
                'controller': INITIAL_GAZEBO_CONTROLLER,
                'gz_args': 'empty.sdf -r -s --headless-rendering',
                'rviz': 'false',
            }.items(),
        )
        return (
            LaunchDescription(
                [
                    gazebo_launch,
                    launch_testing.actions.ReadyToTest(),
                ]
            ),
            {
                'use_gazebo': True,
                'namespace': '',
                'load_gripper': False,
                'robot_type': 'fr3',
            },
        )

    config = _load_test_config('test_0.config.yaml')
    default_robot_type = os.environ.get(
        ROBOT_TYPE_ENV_VAR, str(config['robot_type'])
    ).strip()
    cli_robot_type = _resolve_cli_launch_arg('robot_type', default_robot_type).strip()
    namespace = str(config.get('namespace', ''))
    arm_prefix = str(config.get('arm_prefix', ''))
    use_fake_hardware = str(config.get('use_fake_hardware', 'false'))
    fake_sensor_commands = str(config.get('fake_sensor_commands', 'false'))
    cli_robot_ip = _resolve_cli_launch_arg(
        'robot_ip', str(config.get('robot_ip', ''))
    )
    load_gripper_enabled = resolve_load_gripper(
        cli_robot_ip, config.get('load_gripper', 'true')
    )
    load_gripper = 'true' if load_gripper_enabled else 'false'

    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        description='Hostname or IP address of the robot (required).',
    )
    robot_type_arg = DeclareLaunchArgument(
        'robot_type',
        default_value=default_robot_type,
        description='Robot type for URDF and controller interfaces.',
    )

    franka_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare('franka_bringup'),
                        'launch',
                        'franka.launch.py',
                    ]
                )
            ]
        ),
        launch_arguments={
            'robot_type': LaunchConfiguration('robot_type'),
            'arm_prefix': arm_prefix,
            'namespace': namespace,
            'robot_ip': LaunchConfiguration('robot_ip'),
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': fake_sensor_commands,
            'joint_state_rate': str(config.get('joint_state_rate', 30)),
        }.items(),
    )

    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare('franka_fr3_moveit_config'),
                        'launch',
                        'move_group.launch.py',
                    ]
                )
            ]
        ),
        launch_arguments={
            'robot_ip': LaunchConfiguration('robot_ip'),
            'namespace': namespace,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'fake_sensor_commands': fake_sensor_commands,
            'use_rviz': 'false',
            'arm_prefix': arm_prefix,
            'robot_type': LaunchConfiguration('robot_type'),
        }.items(),
    )

    return (
        LaunchDescription(
            [
                robot_ip_arg,
                robot_type_arg,
                franka_launch,
                move_group_launch,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {
            'use_gazebo': False,
            'namespace': namespace,
            'load_gripper': load_gripper_enabled,
            'robot_type': cli_robot_type,
        },
    )


class TestHardwareControllers(FakeHardwareTestBase):
    """Single-session FR3 smoke test switching across single-arm controllers and gripper."""

    NODE_NAME = 'hardware_controllers_test'

    def _wait_for_future(self, future, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and not future.done():
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return future.done()

    def _exercise_gripper_move_action(self, namespace: str):
        gripper_joint_width = None

        def joint_state_callback(msg: JointState):
            nonlocal gripper_joint_width
            if len(msg.position) >= 2:
                gripper_joint_width = msg.position[0] + msg.position[1]

        joint_states_topic = namespaced_name('franka_gripper/joint_states', namespace)
        move_action_name = namespaced_name('franka_gripper/move', namespace)

        subscription = self.node.create_subscription(
            JointState, joint_states_topic, joint_state_callback, 10
        )
        action_client = ActionClient(self.node, Move, move_action_name)
        try:
            self.assertTrue(
                action_client.wait_for_server(timeout_sec=GRIPPER_ACTION_TIMEOUT_SEC),
                f'Gripper action server {move_action_name} not available',
            )

            for target_width in GRIPPER_TEST_WIDTHS:
                goal = Move.Goal()
                goal.width = target_width
                goal.speed = GRIPPER_SPEED

                send_future = action_client.send_goal_async(goal)
                self.assertTrue(
                    self._wait_for_future(send_future, GRIPPER_ACTION_TIMEOUT_SEC),
                    f'Timed out sending gripper Move goal width={target_width}',
                )
                goal_handle = send_future.result()
                self.assertIsNotNone(goal_handle)
                self.assertTrue(
                    goal_handle.accepted,
                    f'Gripper Move goal width={target_width} was rejected',
                )

                result_future = goal_handle.get_result_async()
                self.assertTrue(
                    self._wait_for_future(result_future, GRIPPER_ACTION_TIMEOUT_SEC),
                    f'Timed out waiting for gripper Move result width={target_width}',
                )
                wrapped_result = result_future.result()
                self.assertEqual(
                    wrapped_result.status,
                    GoalStatus.STATUS_SUCCEEDED,
                    f'Gripper Move goal width={target_width} ended with status '
                    f'{wrapped_result.status}',
                )

                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline:
                    rclpy.spin_once(self.node, timeout_sec=0.1)
                    if (
                        gripper_joint_width is not None
                        and abs(gripper_joint_width - target_width)
                        <= GRIPPER_WIDTH_TOLERANCE_M
                    ):
                        break

                self.assertIsNotNone(
                    gripper_joint_width,
                    f'Did not receive {joint_states_topic} messages',
                )
                self.assertAlmostEqual(
                    gripper_joint_width,
                    target_width,
                    delta=GRIPPER_WIDTH_TOLERANCE_M,
                )
        finally:
            self.node.destroy_subscription(subscription)
            action_client.destroy()

    def _consume_new_error_lines(
        self, proc_output, seen_error_count: int
    ) -> tuple[list[str], int]:
        all_error_lines = collect_unexpected_error_lines(
            proc_output, IN_RUN_IGNORE_PATTERNS
        )
        return all_error_lines[seen_error_count:], len(all_error_lines)

    def test_single_session_controllers_and_gripper(
        self, proc_output, use_gazebo, namespace, load_gripper, robot_type='fr3'
    ):
        """
        Verify broadcasters, gripper actions, and single-arm controller switching in one session.

        1. Waits for controller_manager, joint_state_broadcaster (and
           franka_robot_state_broadcaster on hardware, or initial
           gravity_compensation_example_controller in Gazebo) to be active and /joint_states
           to publish.
        2. Pre-loads and configures move_to_start_example_controller once.
        3. Exercises franka_gripper via /franka_gripper/move when load_gripper is enabled.
        4. Cycles move_to_start -> deactivate -> configure target -> activate target ->
           monitor -> deactivate across all selected single-arm controllers (including
           joint_impedance_with_ik_example_controller).
        """
        if namespace:
            self.controller_client.destroy()
            self.controller_client = ControllerServiceClient(
                self.node, controller_manager_name(namespace)
            )

        joint_states_topic = namespaced_name('joint_states', namespace)
        if use_gazebo:
            self.assertTrue(
                self.controller_client.wait_for_services(timeout_sec=60.0),
                'controller_manager services did not become available',
            )
            self.assertTrue(
                self.controller_client.wait_for_controller_state(
                    'joint_state_broadcaster',
                    ['active'],
                    timeout_sec=CONTROLLER_STATE_TIMEOUT,
                ),
                'joint_state_broadcaster did not become active',
            )
            joint_state = self.wait_for_joint_states(
                min_joints=7, timeout_sec=30.0, topic=joint_states_topic
            )
            self.assertTrue(
                EXPECTED_FR3_JOINTS.issubset(set(joint_state.name)),
                f'Expected FR3 joints {sorted(EXPECTED_FR3_JOINTS)}, got {joint_state.name}',
            )
            active, active_reason = wait_for_controller_active(
                self.controller_client, INITIAL_GAZEBO_CONTROLLER
            )
            self.assertTrue(
                active,
                f'Initial {INITIAL_GAZEBO_CONTROLLER} did not become active: {active_reason}',
            )
            self.assertTrue(
                self.controller_client.switch_controllers(
                    deactivate=[INITIAL_GAZEBO_CONTROLLER], strict=False
                ),
                f'Failed to deactivate initial {INITIAL_GAZEBO_CONTROLLER}',
            )
            time.sleep(POST_DEACTIVATE_SETTLE_SEC)
            self.assertTrue(
                self.controller_client.unload_controller(INITIAL_GAZEBO_CONTROLLER),
                f'Failed to unload initial {INITIAL_GAZEBO_CONTROLLER}',
            )
        else:
            self.wait_for_stack_ready()
            self.assertTrue(
                self.controller_client.wait_for_controller_state(
                    FRANKA_ROBOT_STATE_BROADCASTER,
                    ['active'],
                    timeout_sec=CONTROLLER_STATE_TIMEOUT,
                ),
                f'{FRANKA_ROBOT_STATE_BROADCASTER} did not become active',
            )
            self.wait_for_joint_states(min_joints=7, topic=joint_states_topic)

        ready, reason = ensure_controller_inactive(
            self.controller_client, MOVE_TO_START_CONTROLLER
        )
        self.assertTrue(
            ready,
            f'Failed to pre-load {MOVE_TO_START_CONTROLLER}: {reason}',
        )

        startup_error_lines, seen_error_count = self._consume_new_error_lines(
            proc_output, 0
        )
        self.assertEqual(
            startup_error_lines,
            [],
            f'Found unexpected [ERROR] log messages during startup: '
            f'{startup_error_lines}',
        )

        if load_gripper:
            with self.subTest(component='franka_gripper'):
                try:
                    self._exercise_gripper_move_action(namespace)
                finally:
                    new_error_lines, seen_error_count = self._consume_new_error_lines(
                        proc_output, seen_error_count
                    )
                self.assertEqual(
                    new_error_lines,
                    [],
                    f'Found unexpected [ERROR] log messages during franka_gripper: '
                    f'{new_error_lines}',
                )

        controllers = (
            SINGLE_ARM_GAZEBO_CONTROLLERS
            if use_gazebo
            else SINGLE_ARM_HARDWARE_CONTROLLERS
        )
        for controller_name in get_selected_controllers(
            controllers, load_gripper=load_gripper
        ):
            with self.subTest(controller=controller_name):
                ok, run_reason = run_controller_in_session(
                    self.node,
                    self.controller_client,
                    controller_name,
                    namespace=namespace,
                    run_move_to_start_first=True,
                )
                new_error_lines, seen_error_count = self._consume_new_error_lines(
                    proc_output, seen_error_count
                )
                if not ok:
                    self.fail(
                        f'{controller_name} failed: {run_reason}. '
                        f'[ERROR] log messages: {new_error_lines}'
                    )
                self.assertEqual(
                    new_error_lines,
                    [],
                    f'Found unexpected [ERROR] log messages during {controller_name}: '
                    f'{new_error_lines}',
                )


@launch_testing.post_shutdown_test()
class TestHardwareControllersShutdown(unittest.TestCase):
    """Verify the single-session FR3 launch exits without unexpected errors."""

    @classmethod
    def tearDownClass(cls):
        """Clean up any lingering Gazebo processes after shutdown."""
        if USE_GAZEBO:
            ensure_gz_sim_not_running()

    def test_has_no_error(self, proc_output):
        """Check no unexpected [ERROR] messages appear across the full run."""
        error_lines = collect_unexpected_error_lines(
            proc_output, SHUTDOWN_IGNORE_PATTERNS
        )
        self.assertEqual(
            error_lines,
            [],
            f'Found unexpected [ERROR] log messages: {error_lines}',
        )
