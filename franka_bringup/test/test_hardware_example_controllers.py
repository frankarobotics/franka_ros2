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

import os
import unittest

from ament_index_python.packages import get_package_share_directory
from franka_bringup.launch_utils import load_yaml
from franka_bringup.testing.controller_service_client import ControllerServiceClient
from franka_bringup.testing.controller_test_utils import (
    CONTROLLER_ACTIVATION_TIMEOUT_SEC,
    controller_manager_name,
    CONTROLLER_MANAGER_SERVICE_TIMEOUT_SEC,
    get_controller_run_duration_sec,
    monitor_controller_active,
    MOVE_TO_START_CONTROLLER,
    namespaced_name,
    wait_for_controller_active,
    wait_for_process_finished,
)
from franka_bringup.testing.fake_hardware_test_base import collect_unexpected_error_lines
from franka_bringup.testing.hardware_test_cases import (
    example_case_id,
    EXAMPLE_PARAMETERS,
    filter_test_parameters,
    interleave_initialize_step,
)
from launch import (
    actions,
    launch_description_sources,
    LaunchDescription,
    substitutions,
)
import launch_ros.substitutions
import launch_testing
import launch_testing.actions
import rclpy


DEFAULT_LAUNCH_FILE = 'example.launch.py'

# The case definitions live in franka_bringup.testing.hardware_test_cases, which also
# serves the per-case ctest test registration in CMakeLists.txt. Each case is preceded
# by a move_to_start run, because the next test case relies on the start pose.
full_test_parameters = filter_test_parameters(
    interleave_initialize_step(EXAMPLE_PARAMETERS), example_case_id
)


def read_robot_namespace(config_file_name):
    """Return the namespace of the single robot configured in a test config file."""
    config_path = os.path.join(
        get_package_share_directory('franka_bringup'), 'test', 'config', config_file_name
    )
    namespaces = {str(config.get('namespace', '')) for config in load_yaml(config_path).values()}
    if len(namespaces) != 1:
        raise ValueError(f'{config_file_name} must configure exactly one robot namespace')
    return namespaces.pop()


@launch_testing.parametrize('test_parameter', full_test_parameters)
def generate_test_description(test_parameter):
    """Generate the test launch descriptions."""
    controller_name = test_parameter['controller_name']
    config_file_name = test_parameter['config_file_name']
    launch_file = test_parameter.get('launch_file', DEFAULT_LAUNCH_FILE)

    robot_ip_parameter_name = 'robot_ip'
    robot_ip = substitutions.LaunchConfiguration(robot_ip_parameter_name)

    config_file = substitutions.PathJoinSubstitution(
        [
            launch_ros.substitutions.FindPackageShare('franka_bringup'),
            'test',
            'config',
            config_file_name,
        ]
    )

    launch_arguments = {
        'robot_config_file': config_file,
        'robot_ips': robot_ip,
    }
    # The dedicated example launch files choose their controller themselves.
    if launch_file == DEFAULT_LAUNCH_FILE:
        launch_arguments['controller_names'] = controller_name

    example_launch_description = actions.IncludeLaunchDescription(
        launch_description_sources.PythonLaunchDescriptionSource(
            substitutions.PathJoinSubstitution(
                [
                    launch_ros.substitutions.FindPackageShare('franka_bringup'),
                    'launch',
                    launch_file,
                ]
            )
        ),
        launch_arguments=launch_arguments.items(),
    )

    test_description = (
        LaunchDescription(
            [
                actions.DeclareLaunchArgument(
                    robot_ip_parameter_name,
                    description='Hostname or IP address of the robot (required).',
                ),
                example_launch_description,
                launch_testing.actions.ReadyToTest(),
            ],
        ),
        {
            'controller_name': controller_name,
            'namespace': read_robot_namespace(config_file_name),
            'activation_timeout_sec': test_parameter.get(
                'activation_timeout_sec', CONTROLLER_ACTIVATION_TIMEOUT_SEC
            ),
            'ignored_error_patterns': test_parameter.get('ignored_error_patterns', []),
        },
    )
    print('Generated test description')
    return test_description


class TestExampleController(unittest.TestCase):
    """Class for testing an Example Controller."""

    @classmethod
    def setUpClass(cls):
        """Initialize the ROS context."""
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        """Shutdown the ROS context."""
        rclpy.shutdown()

    def setUp(self):
        """Create a ROS node for the test."""
        self.node = rclpy.create_node('hardware_example_controller_test')
        self.client = None

    def tearDown(self):
        """Destroy the controller_manager client and the test node."""
        if self.client is not None:
            self.client.destroy()
        self.node.destroy_node()

    def fail_with_errors(self, proc_output, message, ignored_error_patterns):
        """Fail the test and include the [ERROR] lines logged so far."""
        error_lines = collect_unexpected_error_lines(proc_output, ignored_error_patterns)
        self.fail(f'{message}. [ERROR] log messages: {error_lines}')

    def test_controller_runs_without_errors(
        self, proc_output, controller_name, namespace, activation_timeout_sec,
        ignored_error_patterns,
    ):
        """
        Check that the controller becomes active, keeps running and no errors are logged.

        move_to_start_example_controller additionally has to reach the start pose, because
        the next test case relies on it.
        """
        self.client = ControllerServiceClient(self.node, controller_manager_name(namespace))
        if not self.client.wait_for_services(timeout_sec=CONTROLLER_MANAGER_SERVICE_TIMEOUT_SEC):
            self.fail_with_errors(
                proc_output, 'controller_manager services not available', ignored_error_patterns
            )

        active, reason = wait_for_controller_active(
            self.client, controller_name, timeout_sec=activation_timeout_sec
        )
        if not active:
            self.fail_with_errors(
                proc_output, f'{controller_name} did not become active: {reason}',
                ignored_error_patterns,
            )

        if controller_name == MOVE_TO_START_CONTROLLER:
            finished, reason = wait_for_process_finished(
                self.node, self.client, controller_name,
                namespaced_name(controller_name, namespace),
            )
            if not finished:
                self.fail_with_errors(
                    proc_output, f'{controller_name} {reason}', ignored_error_patterns
                )
        else:
            kept_running, reason = monitor_controller_active(
                self.client, controller_name, get_controller_run_duration_sec()
            )
            if not kept_running:
                self.fail_with_errors(
                    proc_output, f'{controller_name} {reason}', ignored_error_patterns
                )

        error_lines = collect_unexpected_error_lines(proc_output, ignored_error_patterns)
        self.assertEqual(
            error_lines, [], f'Found [ERROR] log messages in launch output: {error_lines}'
        )
