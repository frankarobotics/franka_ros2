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

"""Single-session FR3 Duo (dual-arm) smoke test (real hardware and Gazebo)."""

import os
from pathlib import Path
import sys
import time
import unittest

from franka_bringup.testing.controller_service_client import ControllerServiceClient
from franka_bringup.testing.fake_hardware_test_base import (
    collect_unexpected_error_lines,
    CONTROLLER_STATE_TIMEOUT,
    DEFAULT_SHUTDOWN_IGNORE_PATTERNS,
    FakeHardwareTestBase,
)
from franka_smoke_tests.controller_test_utils import (
    controller_manager_name,
    FR3_DUO_CONTROLLERS,
    get_controller_run_duration_sec,
    monitor_controller_active,
    namespaced_name,
    POST_DEACTIVATE_SETTLE_SEC,
    resolve_multi_robot_config_file,
    run_controller_in_session,
    wait_for_controller_active,
)
from franka_smoke_tests.motion_test_utils import ensure_gz_sim_not_running
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions


DUO_CONTROLLER = FR3_DUO_CONTROLLERS[0]
CONFIG_FILE_NAME = 'test_fr3_duo.config.yaml'
LEFT_ARM_JOINTS = {f'left_fr3v2_joint{idx}' for idx in range(1, 8)}
RIGHT_ARM_JOINTS = {f'right_fr3v2_joint{idx}' for idx in range(1, 8)}
EXPECTED_DUO_JOINTS = LEFT_ARM_JOINTS | RIGHT_ARM_JOINTS


def _resolve_config_path(config_file_name: str = CONFIG_FILE_NAME) -> str:
    return str(Path(__file__).resolve().parent / 'config' / config_file_name)


def _resolve_cli_launch_arg(arg_name: str, default: str = '') -> str:
    prefix = f'{arg_name}:='
    for arg in sys.argv[1:]:
        if arg.startswith(prefix):
            return arg[len(prefix):]
    return default


USE_GAZEBO = _resolve_cli_launch_arg('use_gazebo', 'false').lower() == 'true'


def _create_fr3_duo_launch(robot_config_file: str) -> IncludeLaunchDescription:
    """Create the fr3_duo.launch.py launch description for hardware runs."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare('franka_bringup'),
                        'launch',
                        'fr3_duo.launch.py',
                    ]
                )
            ]
        ),
        launch_arguments={
            'robot_config_file': robot_config_file,
            'controller_name': DUO_CONTROLLER,
        }.items(),
    )


def generate_test_description():
    """Launch FR3 Duo in Gazebo (`use_gazebo:=true`) or on real hardware."""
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
                            'gazebo_fr3_duo_example.launch.py',
                        ]
                    )
                ]
            ),
            launch_arguments={
                'gz_args': '-r -s --headless-rendering',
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
            },
        )

    config_file, config = resolve_multi_robot_config_file(
        _resolve_config_path(CONFIG_FILE_NAME),
        _resolve_cli_launch_arg('robot_ips', ''),
    )
    namespace = str(config.get('namespace', ''))
    robot_ips_arg = DeclareLaunchArgument(
        'robot_ips',
        default_value='',
        description='Optional override for robot_ips in test_fr3_duo.config.yaml '
        "(e.g. \"['172.16.0.5', '172.16.0.6']\").",
    )
    hardware_launch = _create_fr3_duo_launch(config_file)

    return (
        LaunchDescription(
            [
                robot_ips_arg,
                hardware_launch,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {
            'use_gazebo': False,
            'namespace': namespace,
        },
    )


class TestHardwareFr3Duo(FakeHardwareTestBase):
    """Single-session FR3 Duo smoke test for dual-arm impedance motion and reactivation."""

    NODE_NAME = 'hardware_fr3_duo_test'

    def test_fr3_duo_controller_motion_and_reactivation(
        self, proc_output, use_gazebo, namespace
    ):
        """
        Verify FR3 Duo dual-arm impedance controller monitoring, deactivation, and reactivation.

        1. Waits for controller_manager, joint_state_broadcaster, and all 14 dual-arm joints.
        2. Waits for fr3_duo_joint_impedance_example_controller to reach active and monitors
           that it stays active for a trajectory cycle.
        3. Deactivates and re-activates fr3_duo_joint_impedance_example_controller in-session
           via run_controller_in_session(..., run_move_to_start_first=False).
        """
        if namespace:
            self.controller_client.destroy()
            self.controller_client = ControllerServiceClient(
                self.node, controller_manager_name(namespace)
            )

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
        joint_states_topic = namespaced_name('joint_states', namespace)
        joint_state = self.wait_for_joint_states(
            min_joints=14, timeout_sec=30.0, topic=joint_states_topic
        )
        self.assertTrue(
            EXPECTED_DUO_JOINTS.issubset(set(joint_state.name)),
            f'Expected 14 duo joints {sorted(EXPECTED_DUO_JOINTS)}, got {joint_state.name}',
        )

        active, active_reason = wait_for_controller_active(
            self.controller_client, DUO_CONTROLLER, timeout_sec=60.0
        )
        self.assertTrue(
            active,
            f'{DUO_CONTROLLER} did not become active: {active_reason}',
        )

        run_duration = get_controller_run_duration_sec(DUO_CONTROLLER)
        kept_running, run_reason = monitor_controller_active(
            self.controller_client, DUO_CONTROLLER, run_duration
        )
        self.assertTrue(
            kept_running,
            f'{DUO_CONTROLLER} failed during active monitoring: {run_reason}',
        )

        self.assertTrue(
            self.controller_client.switch_controllers(
                deactivate=[DUO_CONTROLLER], strict=False
            ),
            f'Failed to deactivate {DUO_CONTROLLER}',
        )
        self.assertTrue(
            self.controller_client.wait_for_controller_state(
                DUO_CONTROLLER, ['inactive'], timeout_sec=CONTROLLER_STATE_TIMEOUT
            ),
            f'{DUO_CONTROLLER} did not reach inactive state after deactivation',
        )
        time.sleep(POST_DEACTIVATE_SETTLE_SEC)

        ok, reason = run_controller_in_session(
            self.node,
            self.controller_client,
            DUO_CONTROLLER,
            namespace=namespace,
            duration_sec=run_duration,
            run_move_to_start_first=False,
            unload_after=False,
        )
        self.assertTrue(
            ok,
            f'Reactivating {DUO_CONTROLLER} in session failed: {reason}',
        )

        error_lines = collect_unexpected_error_lines(
            proc_output, DEFAULT_SHUTDOWN_IGNORE_PATTERNS
        )
        self.assertEqual(
            error_lines,
            [],
            f'Found unexpected [ERROR] log messages: {error_lines}',
        )


@launch_testing.post_shutdown_test()
class TestHardwareFr3DuoShutdown(unittest.TestCase):
    """Verify the FR3 Duo launch exits without unexpected errors."""

    @classmethod
    def tearDownClass(cls):
        """Clean up any lingering Gazebo processes after shutdown."""
        if USE_GAZEBO:
            ensure_gz_sim_not_running()

    def test_has_no_error(self, proc_output):
        """Check no unexpected [ERROR] messages appear across the full run."""
        error_lines = collect_unexpected_error_lines(
            proc_output, DEFAULT_SHUTDOWN_IGNORE_PATTERNS
        )
        self.assertEqual(
            error_lines,
            [],
            f'Found unexpected [ERROR] log messages: {error_lines}',
        )
