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

"""Validate all first-party launch files parse without errors."""

import importlib.util
import os

from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)

from launch import LaunchContext, LaunchDescription

import pytest


EXPECTED_MOVE_GROUP_ROBOT_TYPES = ['fer', 'fp3', 'fr3', 'fr3v2', 'fr3v2_1']

LAUNCH_FILES = [
    ('franka_bringup', 'franka.launch.py'),
    ('franka_bringup', 'fr3_duo.launch.py'),
    ('franka_bringup', 'mobile_fr3_duo.launch.py'),
    ('franka_bringup', 'example.launch.py'),
    ('franka_bringup', 'tmrv0_2.launch.py'),
    ('franka_bringup', 'mobile_teleop.launch.py'),
    ('franka_bringup', 'joint_impedance_with_ik_example_controller.launch.py'),
    ('franka_gripper', 'gripper.launch.py'),
    ('franka_fr3_moveit_config', 'moveit.launch.py'),
    ('franka_fr3_moveit_config', 'move_group.launch.py'),
    ('franka_mobile_fr3_duo_moveit_config', 'moveit.launch.py'),
    ('franka_mobile_fr3_duo_moveit_config', 'moveit_nodes.launch.py'),
    ('franka_gazebo_bringup', 'visualize_franka_robot.launch.py'),
    ('franka_gazebo_bringup', 'gazebo_franka_arm_example_controller.launch.py'),
    ('franka_gazebo_bringup', 'gazebo_fr3_duo_example.launch.py'),
    ('franka_gazebo_bringup', 'gazebo_mobile_fr3_duo_example.launch.py'),
    ('franka_gazebo_bringup', 'gazebo_tmr_example_controller.launch.py'),
    ('franka_mobile_sensors', 'franka_mobile_sensors.launch.py'),
    ('franka_vision_and_manipulation_kit', 'franka_vision_and_manipulation_kit.launch.py'),
]


def load_launch_module(package_name: str, launch_file_name: str) -> tuple[str, object]:
    """Load a launch file as a Python module."""
    # This test intentionally spans launch files owned by other packages (e.g.
    # the MoveIt configs). Those cannot be declared as franka_bringup test
    # dependencies without a circular dependency, so in isolated
    # (--packages-up-to) builds they may be absent. Skip rather than fail there;
    # full-workspace CI still exercises every launch file.
    try:
        package_directory = get_package_share_directory(package_name)
    except PackageNotFoundError:
        pytest.skip(f'Package {package_name} not available in this build')
    launch_file = os.path.join(package_directory, 'launch', launch_file_name)

    assert os.path.exists(launch_file), f'Launch file not found: {launch_file}'

    module_name = (
        f'launch_test_{package_name}_{launch_file_name.removesuffix(".py").replace(".", "_")}'
    )
    spec = importlib.util.spec_from_file_location(module_name, launch_file)
    assert spec is not None and spec.loader is not None, (
        f'Unable to create an import spec for {launch_file}'
    )

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    assert hasattr(module, 'generate_launch_description'), (
        f'{launch_file} has no generate_launch_description()'
    )

    return launch_file, module


def load_launch_description(
    package_name: str, launch_file_name: str
) -> tuple[str, LaunchDescription]:
    """Load a launch file as a Python module and return its LaunchDescription."""
    launch_file, module = load_launch_module(package_name, launch_file_name)
    return launch_file, module.generate_launch_description()


@pytest.mark.parametrize(
    'package_name,launch_file_name',
    LAUNCH_FILES,
    ids=[f'{package_name}/{launch_file_name}' for package_name, launch_file_name in LAUNCH_FILES],
)
def test_launch_file_parses(package_name: str, launch_file_name: str) -> None:
    """Verify launch file loads and generates a valid LaunchDescription."""
    launch_file, launch_description = load_launch_description(package_name, launch_file_name)

    assert launch_description is not None
    assert launch_description.entities, (
        f'{package_name}/{launch_file_name} generated an empty LaunchDescription'
    )

    declared_arguments = launch_description.get_launch_arguments(conditional_inclusion=True)
    assert all(argument.name for argument in declared_arguments), (
        f'{launch_file} contains an invalid launch argument declaration'
    )


def test_move_group_declares_all_launch_arguments() -> None:
    """Verify move_group.launch.py declares all expected launch arguments with descriptions."""
    _, launch_description = load_launch_description(
        'franka_fr3_moveit_config', 'move_group.launch.py'
    )
    declared_arguments = {
        argument.name: argument
        for argument in launch_description.get_launch_arguments(conditional_inclusion=True)
    }
    expected_defaults: dict[str, str | None] = {
        'db': 'False',
        'robot_type': 'fr3',
        'robot_ip': None,
        'load_gripper': 'true',
        'use_fake_hardware': 'false',
        'fake_sensor_commands': 'false',
        'namespace': '',
        'arm_prefix': '',
    }
    assert expected_defaults.keys() <= declared_arguments.keys()
    for name, expected_default in expected_defaults.items():
        argument = declared_arguments[name]
        description = argument.description
        assert description and description != 'no description given', (
            f'Launch argument {name!r} in move_group.launch.py has no description'
        )
        if expected_default is None:
            assert argument.default_value is None, (
                f'Launch argument {name!r} in move_group.launch.py should be required'
            )
        else:
            assert argument.default_value is not None, (
                f'Launch argument {name!r} in move_group.launch.py is missing a default value'
            )
            actual_default = ''.join(
                substitution.text for substitution in argument.default_value
            )
            assert actual_default == expected_default, (
                f'Launch argument {name!r} default {actual_default!r} != {expected_default!r}'
            )
    assert declared_arguments['robot_type'].choices == EXPECTED_MOVE_GROUP_ROBOT_TYPES


@pytest.mark.parametrize('robot_type', EXPECTED_MOVE_GROUP_ROBOT_TYPES)
def test_move_group_resolves_supported_robot_types(robot_type: str) -> None:
    """Verify each supported robot_type has URDF/SRDF xacros and mapped MoveIt YAML configs."""
    _, module = load_launch_module('franka_fr3_moveit_config', 'move_group.launch.py')
    description_share = get_package_share_directory('franka_description')
    urdf_xacro = os.path.join(description_share, 'robots', robot_type, f'{robot_type}.urdf.xacro')
    srdf_xacro = os.path.join(description_share, 'robots', robot_type, f'{robot_type}.srdf.xacro')
    assert os.path.isfile(urdf_xacro), f'Missing URDF xacro for {robot_type}: {urdf_xacro}'
    assert os.path.isfile(srdf_xacro), f'Missing SRDF xacro for {robot_type}: {srdf_xacro}'

    expected_joints = [f'{robot_type}_joint{index}' for index in range(1, 8)]
    kinematics = module.load_yaml(
        'franka_fr3_moveit_config', 'config/kinematics.yaml', '', robot_type
    )
    assert f'{robot_type}_arm' in kinematics

    joint_limits = module.load_yaml(
        'franka_fr3_moveit_config', 'config/fr3_joint_limits.yaml', '', robot_type
    )
    assert set(expected_joints) <= joint_limits['joint_limits'].keys()

    controllers = module.load_yaml(
        'franka_fr3_moveit_config', 'config/fr3_controllers.yaml', '', robot_type
    )
    assert controllers[f'{robot_type}_arm_controller']['joints'] == expected_joints

    context = LaunchContext()
    context.launch_configurations['robot_type'] = robot_type
    context.launch_configurations['arm_prefix'] = ''
    nodes = module.generate_robot_nodes(context)
    assert len(nodes) == 1
