#  Copyright (c) 2025 Franka Robotics GmbH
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
# robot_type: ID of the type of arm used (default: '')
# arm_prefix: Prefix for arm topics (default: '')
# namespace: Namespace for the robot (default: '')
# robot_ip: Hostname or IP address of the robot (default: '172.16.0.3')
# load_gripper: Use Franka Gripper as an end-effector (default: 'false')
# use_fake_hardware: Use fake hardware (default: 'false')
# fake_sensor_commands: Fake sensor commands (default: 'false')
# is_async: Run hardware interface in an async thread (self_paced on real
#           hardware when built with realtime_tools >= 3.15.0 and a
#           compatible hardware_interface, falling back to detached
#           otherwise; detached on fake hardware) (default: 'false')
# thread_priority: Real-time scheduler priority for the async hardware
#                  thread (default: '98')
# joint_state_rate: Rate for joint state publishing in Hz (default: '30')
# load_franka_robot_state_broadcaster: Load franka_robot_state_broadcaster
#                                      (default: 'true'). Set to 'false' for
#                                      robots that do not support it (e.g., TMR).
#
# The franka.launch.py launch file provides a robust and flexible interface
# for launching core Franka Robotics components, including robot_state_publisher,
# ros2_control_node, joint_state_publisher, joint_state_broadcaster,
# franka_robot_state_broadcaster, and optionally franka_gripper, with support
# for both namespaced and non-namespaced environments.
# Example:
# ros2 launch franka_bringup franka.launch.py robot_type:=fr3 namespace:=NS1 robot_ip:=172.16.0.3

# This is an error prone commandline, you may prefer to write the parameters into a YAML file like:
#   franka_bringup/config/franka.config.yaml
# That is especially useful if you want to use multiple namespaces.
# In that case, it's not possible to specify the parameters on the command line,
# since each parameter would have to be somehow isolated or prefixed by the namespace.
# then later parsed by the launch file.
# See: example.launch.py for more details.
#
# You may wish to experiment with the namespace parameter to see how it affects topic names
# and service names. The default namespace is empty, which means that the
# topics and services are not namespaced. If you set the namespace to 'franka1',
# the topics and services will be namespaced with 'franka1'. For example, the
# joint_state_publisher will publish to '/franka1/joint_states' instead of '/joint_states'.
# and the controller_manager will look for the controllers in the 'franka1' namespace.
# To see the difference you can run the following command:
#   ros2 topic list | grep joint_states
#   ros2 service list | grep controller_manager
# This becomes usefull for example when you require multiple Franka robots doing
# possibly different but related tasks. So, you might have the "PICK" and "PLACE" robots
# in the same workspace, but they are not supposed to interfere with each other.
#
# This script generates a URDF file using the specified xacro file to configure the robot
# description and integrates with controllers.yaml for controller management.
# It is designed to be called (included) by higher-level launch files, such as example.launch.py,
# which will, by default, rely upon franka.config.yaml for robot-specific parameters.
# RViz is not launched by this script but can be included by higher-level launch files
# if use_rviz is enabled. Ensure urdf_file parameter (a xacro file) exists in
# franka_bringup/urdf to avoid runtime errors.
#
# This approach improves upon earlier launch scripts, which often lacked namespace
# support and were less modular, offering a more consistent and maintainable solution.
# While some may prefer the older scripts for their simplicity in specific scenarios,
# franka.launch.py enhances flexibility and scalability for diverse Franka Robotics
# applications.
############################################################################


import os

import franka_bringup.launch_utils as launch_utils
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro

# Generates the "default" nodes (controller_manager, robot_state_publisher, etc.)
# for the Franka robot. This function is called by the main launch file.
# It uses the xacro library to process the URDF file and generate the robot description.


def generate_robot_nodes(context):
    load_gripper_launch_configuration = LaunchConfiguration('load_gripper').perform(context)
    load_gripper = launch_utils.parse_launch_bool(load_gripper_launch_configuration)
    use_fake_hardware_str = LaunchConfiguration('use_fake_hardware').perform(context)
    use_fake_hardware = launch_utils.parse_launch_bool(use_fake_hardware_str)
    is_async_str = LaunchConfiguration('is_async').perform(context)
    is_async = launch_utils.parse_launch_bool(is_async_str)
    robot_type = LaunchConfiguration('robot_type').perform(context)
    arm_prefix = LaunchConfiguration('arm_prefix').perform(context)
    urdf_path = PathJoinSubstitution(
        [
            FindPackageShare('franka_bringup'),
            'urdf',
            'franka_arm.urdf.xacro',
        ]
    ).perform(context)
    robot_description = xacro.process_file(
        urdf_path,
        mappings={
            'robot_type': LaunchConfiguration('robot_type').perform(context),
            'arm_prefix': LaunchConfiguration('arm_prefix').perform(context),
            'robot_ip': LaunchConfiguration('robot_ip').perform(context),
            'hand': load_gripper_launch_configuration,
            'use_fake_hardware': use_fake_hardware_str,
            'fake_sensor_commands': LaunchConfiguration('fake_sensor_commands').perform(context),
            'is_async': is_async_str,
            'thread_priority': LaunchConfiguration('thread_priority').perform(context),
        },
    ).toprettyxml(indent='  ')

    namespace = LaunchConfiguration('namespace').perform(context)

    controllers_yaml = LaunchConfiguration('controllers_yaml').perform(context)
    hw_sync_override = launch_utils.get_controller_manager_sync_override_file(
        not (is_async or use_fake_hardware)
    )

    # CI-only real-time overlay (controllers.ci.yaml, shipped in the
    # franka_ros2 metapackage to keep franka_bringup/config clean), appended
    # when FRANKA_CI_AGENT_CORE_LAYOUT is set (run_hardware_tests.sh exports
    # it after establishing the core layout); later parameter files override
    # earlier ones per key.
    # Unset: the node runs unpinned, as in previous franka_ros2 versions.
    rt_overlay = (
        [
            PathJoinSubstitution(
                [FindPackageShare('franka_ros2'), '.ci', 'controllers.ci.yaml']
            )
        ]
        if os.environ.get('FRANKA_CI_AGENT_CORE_LAYOUT')
        else []
    )

    joint_state_publisher_sources = [
        'franka/joint_states',
        'franka_gripper/joint_states',
    ]
    joint_state_rate = int(LaunchConfiguration('joint_state_rate').perform(context))

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace=namespace,
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            namespace=namespace,
            parameters=[
                controllers_yaml,
                *rt_overlay,
                hw_sync_override,
                {'robot_type': robot_type},
                {'load_gripper': load_gripper},
                {'arm_prefix': arm_prefix},
            ],
            output='screen',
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
            output='screen',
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

    load_broadcaster = launch_utils.parse_launch_bool(
        LaunchConfiguration('load_franka_robot_state_broadcaster').perform(context)
    )
    if load_broadcaster and not use_fake_hardware:
        nodes.append(
            Node(
                package='controller_manager',
                executable='spawner',
                namespace=namespace,
                arguments=['franka_robot_state_broadcaster'],
                output='screen',
            ),
        )

    nodes += [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [
                            FindPackageShare('franka_gripper'),
                            'launch',
                            'gripper.launch.py',
                        ]
                    )
                ]
            ),
            launch_arguments={
                'namespace': namespace,
                'robot_ip': LaunchConfiguration('robot_ip').perform(context),
                'use_fake_hardware': LaunchConfiguration('use_fake_hardware').perform(context),
            }.items(),
            condition=IfCondition(LaunchConfiguration('load_gripper')),
        ),
    ]

    return nodes


# The generate_launch_description function is the entry point (like 'main')
# We use it to declare the launch arguments and call the generate_robot_nodes function.


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(
            'robot_type', default_value='', description='ID of the type of arm used'
        ),
        DeclareLaunchArgument('arm_prefix', default_value='', description='Prefix for arm topics'),
        DeclareLaunchArgument(
            'namespace', default_value='', description='Namespace for the robot'
        ),
        DeclareLaunchArgument(
            'robot_ip',
            default_value='172.16.0.3',
            description='Hostname or IP address of the robot',
        ),
        DeclareLaunchArgument(
            'load_gripper',
            default_value='false',
            description='Use Franka Gripper as an end-effector',
        ),
        DeclareLaunchArgument(
            'use_fake_hardware', default_value='false', description='Use fake hardware'
        ),
        DeclareLaunchArgument(
            'fake_sensor_commands',
            default_value='false',
            description='Fake sensor commands',
        ),
        DeclareLaunchArgument(
            'is_async',
            default_value='false',
            description=(
                'Run hardware interface in an async thread '
                '(self_paced on real hardware when built with '
                'realtime_tools >= 3.15.0 and a compatible '
                'hardware_interface, falling back to detached otherwise; '
                'detached on fake hardware)'
            ),
        ),
        DeclareLaunchArgument(
            'thread_priority',
            default_value='98',
            description='Real-time scheduler priority for the async hardware thread',
        ),
        DeclareLaunchArgument(
            'joint_state_rate',
            default_value='30',
            description='Rate for joint state publishing (Hz)',
        ),
        DeclareLaunchArgument(
            'load_franka_robot_state_broadcaster',
            default_value='true',
            description='Load franka_robot_state_broadcaster (default: true). '
            'Set to false for robots that do not support it (e.g., TMR).',
        ),
        DeclareLaunchArgument(
            'controllers_yaml',
            default_value=PathJoinSubstitution(
                [FindPackageShare('franka_bringup'), 'config', 'controllers.yaml']
            ),
            description='Override the default controllers.yaml file.',
        ),
    ]

    return LaunchDescription(launch_args + [OpaqueFunction(function=generate_robot_nodes)])
