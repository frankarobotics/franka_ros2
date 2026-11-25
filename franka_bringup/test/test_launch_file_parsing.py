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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

import pytest
from ros2_control_test_helpers import expected_async_params, parse_hardware_components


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


def _build_launch_context(
    launch_description: LaunchDescription, overrides: dict[str, str]
) -> LaunchContext:
    """Populate a LaunchContext with declared defaults and caller overrides."""
    context = LaunchContext()
    for entity in launch_description.entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.default_value is not None:
            context.launch_configurations[entity.name] = ''.join(
                sub.perform(context) for sub in entity.default_value
            )
    context.launch_configurations.update(overrides)
    return context


def _capture_robot_description(
    monkeypatch: pytest.MonkeyPatch, module: object, context: LaunchContext
) -> str:
    """Run generate_robot_nodes(context) and capture the expanded URDF from xacro."""
    captured: list[str] = []
    real_process_file = module.xacro.process_file

    def recording_process_file(*args, **kwargs):
        doc = real_process_file(*args, **kwargs)
        captured.append(doc.toxml())
        return doc

    monkeypatch.setattr(module.xacro, 'process_file', recording_process_file)
    nodes = module.generate_robot_nodes(context)
    assert nodes
    assert len(captured) == 1
    return captured[0]


def _evaluate_launch_arguments(
    context: LaunchContext, include_action: IncludeLaunchDescription
) -> dict[str, str]:
    """Evaluate an IncludeLaunchDescription's launch_arguments into a str dict."""
    return {
        perform_substitutions(context, normalize_to_list_of_substitutions(key)): (
            perform_substitutions(context, normalize_to_list_of_substitutions(val))
        )
        for key, val in include_action.launch_arguments
    }


def test_franka_launch_default_sync_and_opt_in_async_scheduling(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify franka.launch.py defaults to sync and selects self_paced vs detached when async."""
    _, module = load_launch_module('franka_bringup', 'franka.launch.py')
    launch_description = module.generate_launch_description()

    default_context = _build_launch_context(
        launch_description, {'robot_type': 'fr3', 'robot_ip': '172.16.0.4'}
    )
    default_components = parse_hardware_components(
        _capture_robot_description(monkeypatch, module, default_context)
    )
    assert len(default_components) == 1
    assert default_components[0].is_async == 'False'
    assert default_components[0].async_params == {}

    async_real_context = _build_launch_context(
        launch_description,
        {
            'robot_type': 'fr3',
            'robot_ip': '172.16.0.4',
            'is_async': 'true',
            'thread_priority': '96',
        },
    )
    async_real_components = parse_hardware_components(
        _capture_robot_description(monkeypatch, module, async_real_context)
    )
    assert len(async_real_components) == 1
    assert async_real_components[0].is_async == 'True'
    assert async_real_components[0].async_params == expected_async_params(
        'self_paced', '96'
    )

    async_fake_context = _build_launch_context(
        launch_description,
        {
            'robot_type': 'fr3',
            'use_fake_hardware': 'true',
            'is_async': 'true',
            'thread_priority': '96',
        },
    )
    async_fake_components = parse_hardware_components(
        _capture_robot_description(monkeypatch, module, async_fake_context)
    )
    assert len(async_fake_components) == 1
    assert async_fake_components[0].is_async == 'True'
    assert async_fake_components[0].async_params == expected_async_params(
        'detached', '96'
    )


def test_example_launch_forwards_is_async_and_thread_priority() -> None:
    """Verify example.launch.py forwards is_async default and CLI override to franka.launch.py."""
    _, module = load_launch_module('franka_bringup', 'example.launch.py')
    launch_description = module.generate_launch_description()

    default_context = _build_launch_context(
        launch_description,
        {'controller_names': 'gravity_compensation_example_controller'},
    )
    default_nodes = module.generate_robot_nodes(default_context)
    include_actions = [
        node for node in default_nodes if isinstance(node, IncludeLaunchDescription)
    ]
    assert len(include_actions) == 1
    default_args = _evaluate_launch_arguments(default_context, include_actions[0])
    assert default_args['is_async'] == 'false'
    assert default_args['thread_priority'] == '98'

    override_context = _build_launch_context(
        launch_description,
        {
            'controller_names': 'gravity_compensation_example_controller',
            'is_async': 'true',
        },
    )
    override_nodes = module.generate_robot_nodes(override_context)
    override_includes = [
        node for node in override_nodes if isinstance(node, IncludeLaunchDescription)
    ]
    override_args = _evaluate_launch_arguments(override_context, override_includes[0])
    assert override_args['is_async'] == 'true'


def test_tmrv0_2_launch_default_sync_and_opt_in_self_paced_async(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify tmrv0_2.launch.py defaults to is_async=false and emits self_paced when true."""
    _, module = load_launch_module('franka_bringup', 'tmrv0_2.launch.py')
    launch_description = module.generate_launch_description()

    default_context = _build_launch_context(
        launch_description, {'controller_name': 'swerve_drive_controller'}
    )
    default_components = parse_hardware_components(
        _capture_robot_description(monkeypatch, module, default_context)
    )
    assert len(default_components) == 1
    assert default_components[0].is_async == 'False'
    assert default_components[0].async_params == {}

    async_context = _build_launch_context(
        launch_description,
        {
            'controller_name': 'swerve_drive_controller',
            'is_async': 'true',
            'thread_priority': '95',
        },
    )
    async_components = parse_hardware_components(
        _capture_robot_description(monkeypatch, module, async_context)
    )
    assert len(async_components) == 1
    assert async_components[0].is_async == 'True'
    assert async_components[0].async_params == expected_async_params('self_paced', '95')
