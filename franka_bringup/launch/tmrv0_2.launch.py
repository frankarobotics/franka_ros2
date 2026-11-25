#  Copyright (c) 2026 Franka Robotics GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

############################################################################
# Parameters:
# robot_config_file: Configuration file name or path. If just a filename is
#                   provided (e.g., 'tmr.config.yaml'), it will be
#                   looked up in franka_bringup/config/ directory.
#                   (default: 'tmr.config.yaml')
# controller_name: Controller name to spawn (required).
# use_fake_hardware: Use fake hardware (default: 'false')
# fake_sensor_commands: Fake sensor commands (default: 'false')
# is_async: Run hardware interface in an async thread; overrides is_async from
#           the config file (default: 'false')
# thread_priority: Real-time scheduler priority for the async hardware thread;
#                  overrides thread_priority from the config file (default: '98')
# joint_state_rate: Rate for joint state publishing in Hz (default: '30')
# namespace: Namespace for the robot (default: '')
# robot_ip: Robot IP address; overrides robot_ip from the config file
#           (default: from the config file)
# use_rviz: Launch RViz for the robot, lowercase 'true' or 'false'; overrides
#           use_rviz from the config file (default: from the config file)
#
# The tmrv0_2.launch.py launch file provides a self-contained interface for
# launching a Franka Robotics TMR v0.2 mobile base. It generates the robot
# description from the tmr.urdf.xacro file and launches the necessary nodes
# for controlling the mobile base.
#
# Usage examples:
# 1. Launch with config file and controller:
#    ros2 launch franka_bringup tmrv0_2.launch.py \
#      controller_name:=swerve_drive_controller
#
# 2. Launch with default config for mobile_teleop:
#    ros2 launch franka_bringup tmrv0_2.launch.py \
#      robot_config_file:=tmr.config.yaml \
#      controller_name:=swerve_drive_controller
#
# NOTE: The franka_robot_state_broadcaster is NOT launched for TMR robots
# as it is not supported.
############################################################################

import os
import sys

from ament_index_python.packages import get_package_share_directory
import franka_bringup.launch_utils as launch_utils
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro

package_share = get_package_share_directory('franka_bringup')

load_yaml = launch_utils.load_yaml


def generate_robot_nodes(context):
    robot_config_file = LaunchConfiguration('robot_config_file').perform(context)

    # If config_file is just a filename (no path separators), look in
    # franka_bringup/config/
    if not os.path.isabs(robot_config_file) and os.path.sep not in robot_config_file:
        robot_config_file = os.path.join(package_share, 'config', robot_config_file)

    # Load configuration from file
    configs = load_yaml(robot_config_file)
    # Get the first config (assuming single TMR config in file)
    config = next(iter(configs.values()))

    # Extract parameters from config
    robot_type = str(config.get('robot_type', 'tmrv0_2'))
    arm_prefix = str(config.get('arm_prefix', ''))
    robot_ip = LaunchConfiguration('robot_ip').perform(context) or str(
        config.get('robot_ip', '172.16.16.10')
    )
    use_fake_hardware_str = str(config.get('use_fake_hardware', 'false'))
    use_fake_hardware = launch_utils.parse_launch_bool(use_fake_hardware_str)
    fake_sensor_commands_str = str(config.get('fake_sensor_commands', 'false'))
    is_async_str = LaunchConfiguration('is_async').perform(context) or str(
        config.get('is_async', 'false')
    )
    is_async = launch_utils.parse_launch_bool(is_async_str)
    thread_priority_str = LaunchConfiguration('thread_priority').perform(context) or str(
        config.get('thread_priority', '98')
    )
    namespace = str(config.get('namespace', ''))
    joint_state_rate = int(config.get('joint_state_rate', 30))
    use_rviz = launch_utils.parse_launch_bool(
        LaunchConfiguration('use_rviz').perform(context) or config.get('use_rviz', 'true')
    )

    controllers_yaml = LaunchConfiguration('controllers_yaml').perform(context)
    hw_sync_override = launch_utils.get_controller_manager_sync_override_file(
        not (is_async or use_fake_hardware)
    )

    # Build URDF path
    urdf_path = PathJoinSubstitution(
        [
            FindPackageShare('franka_bringup'),
            'urdf',
            'tmrv0_2.urdf.xacro',
        ]
    ).perform(context)

    robot_description = xacro.process_file(
        urdf_path,
        mappings={
            'robot_type': robot_type,
            'robot_ip': robot_ip,
            'use_fake_hardware': use_fake_hardware_str,
            'fake_sensor_commands': fake_sensor_commands_str,
            'is_async': is_async_str,
            'thread_priority': thread_priority_str,
        },
    ).toprettyxml(indent='  ')

    joint_state_publisher_sources = [
        'franka/joint_states',
    ]

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=namespace,
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[
                controllers_yaml,
                hw_sync_override,
                {'robot_type': robot_type},
                {'arm_prefix': arm_prefix},
            ],
            output={
                'stdout': 'screen',
                'stderr': 'screen',
            },
            on_exit=Shutdown(),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=namespace,
            parameters=[
                {
                    'source_list': joint_state_publisher_sources,
                    'rate': joint_state_rate,
                }
            ],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[
                'joint_state_broadcaster',
                '--controller-ros-args',
                f'--remap joint_states:={joint_state_publisher_sources[0]}',
            ],
            output='screen',
        ),
    ]

    # Spawn controller
    controller_name = LaunchConfiguration('controller_name').perform(context)
    if not controller_name:
        print('Error: No controller name provided. Please provide a controller name.')
        sys.exit(1)

    # Spawn the example as ros2_control controller
    nodes.append(
        Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=[controller_name, '--controller-manager-timeout', '30'],
            parameters=[
                PathJoinSubstitution(
                    [
                        FindPackageShare('franka_bringup'),
                        'config',
                        'controllers.yaml',
                    ]
                )
            ],
            output='screen',
        )
    )

    if use_rviz:
        nodes.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=[
                    '--display-config',
                    PathJoinSubstitution(
                        [
                            FindPackageShare('franka_description'),
                            'rviz',
                            'visualize_franka.rviz',
                        ]
                    ),
                ],
                output='screen',
            )
        )

    return nodes


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(
            'robot_config_file',
            default_value='tmr.config.yaml',
            description='Config file name (looked up in franka_bringup/config/) or full path.',
        ),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=PathJoinSubstitution(
                [FindPackageShare('franka_bringup'), 'config', 'controllers.yaml']
            ),
            description='Override the default controllers.yaml file',
        ),
        DeclareLaunchArgument(
            'controller_name',
            description='Controller name to spawn (required).',
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='',
            description='Robot IP address. Overrides robot_ip from the config file if set.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='',
            choices=['', 'true', 'false'],
            description="'true' or 'false'. Overrides use_rviz from the config file if set.",
        ),
        DeclareLaunchArgument(
            'is_async',
            default_value='',
            description="Run hardware interface in an async thread ('true' or 'false'). "
            'Overrides is_async from the config file if set.',
        ),
        DeclareLaunchArgument(
            'thread_priority',
            default_value='',
            description='Real-time scheduler priority for the async hardware thread. '
            'Overrides thread_priority from the config file if set.',
        ),
    ]

    return LaunchDescription(launch_args + [OpaqueFunction(function=generate_robot_nodes)])
