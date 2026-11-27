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
import pathlib
import re
import tempfile

from ament_index_python.packages import (
    get_package_share_directory,
    PackageNotFoundError,
)

from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.utilities import evaluate_parameters, normalize_parameters

import pytest
import rclpy
from rclpy.node import Node as RclpyNode
from ros2_control_test_helpers import (
    expected_async_params,
    get_detected_async_scheduling_policy,
    parse_hardware_components,
)
import yaml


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
        get_detected_async_scheduling_policy(), '96'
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


def test_tmrv0_2_launch_default_sync_and_opt_in_async_uses_detected_default(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify tmrv0_2.launch.py defaults to is_async=false and emits detected policy when true."""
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
    assert async_components[0].async_params == expected_async_params(
        get_detected_async_scheduling_policy(), '95'
    )


def _load_controller_manager_yaml_params(yaml_path: str) -> dict[str, object]:
    """Extract controller_manager ros__parameters from a multi-wildcard YAML file."""
    with open(yaml_path, 'r', encoding='utf-8') as yaml_file:
        text = yaml_file.read()
    blocks = ['/**:\n' + part for part in re.split(r'^/\*\*:\s*\n', text, flags=re.MULTILINE)[1:]]
    for block in blocks:
        parsed = yaml.safe_load(block) or {}
        cm_block = parsed.get('/**', {}).get('controller_manager', {})
        if 'ros__parameters' in cm_block:
            return cm_block['ros__parameters']
    raise AssertionError(f'No controller_manager.ros__parameters block in {yaml_path}')


def _capture_ros2_control_parameters(
    monkeypatch: pytest.MonkeyPatch, module: object, context: LaunchContext
) -> tuple[object, ...]:
    """Capture and evaluate the parameters passed to the ros2_control_node Node action."""
    captured_params: list[list[object]] = []
    real_node = module.Node

    def recording_node(*args, **kwargs):
        if kwargs.get('executable') == 'ros2_control_node':
            captured_params.append(list(kwargs.get('parameters', [])))
        return real_node(*args, **kwargs)

    monkeypatch.setattr(module, 'Node', recording_node)
    if hasattr(module, 'generate_robot_nodes'):
        module.generate_robot_nodes(context)
    else:
        launch_description = module.generate_launch_description()
        context = _build_launch_context(launch_description, dict(context.launch_configurations))
    assert len(captured_params) == 1
    return evaluate_parameters(context, normalize_parameters(captured_params[0]))


def _resolve_effective_controller_manager_param(
    evaluated_params: tuple[object, ...],
    param_name: str,
    namespace: str = '',
) -> object:
    """Resolve an effective controller_manager parameter via real rcl parameter parsing."""
    with tempfile.TemporaryDirectory(prefix='franka_rcl_param_test_') as temp_dir:
        cli_args: list[str] = ['--ros-args']
        for index, item in enumerate(evaluated_params):
            if isinstance(item, (str, pathlib.Path)):
                cli_args.extend(['--params-file', str(item)])
            elif isinstance(item, dict):
                dict_yaml = pathlib.Path(temp_dir) / f'inline_{index}.yaml'
                dict_yaml.write_text(
                    yaml.safe_dump({'/**': {'ros__parameters': item}}, default_flow_style=False),
                    encoding='utf-8',
                )
                cli_args.extend(['--params-file', str(dict_yaml)])
            else:
                raise AssertionError(f'Unexpected evaluated parameter entry: {item!r}')

        rcl_ctx = rclpy.Context()
        rcl_ctx.init()
        node = None
        try:
            node = RclpyNode(
                'controller_manager',
                namespace=namespace,
                context=rcl_ctx,
                cli_args=cli_args,
                automatically_declare_parameters_from_overrides=True,
            )
            return node.get_parameter(param_name).value
        finally:
            if node is not None:
                node.destroy_node()
            rcl_ctx.shutdown()


def test_controllers_yaml_enables_expect_blocking_read_write() -> None:
    """Verify controllers.yaml and fr3_ros_controllers.yaml set expect_blocking_read_write."""
    bringup_yaml = os.path.join(
        get_package_share_directory('franka_bringup'), 'config', 'controllers.yaml'
    )
    bringup_cm_params = _load_controller_manager_yaml_params(bringup_yaml)
    assert bringup_cm_params['hardware_synchronization'] == {
        'expect_blocking_read_write': True
    }

    try:
        moveit_share = get_package_share_directory('franka_fr3_moveit_config')
    except PackageNotFoundError:
        pytest.skip('franka_fr3_moveit_config not available in this build')
    moveit_yaml = os.path.join(moveit_share, 'config', 'fr3_ros_controllers.yaml')
    moveit_cm_params = _load_controller_manager_yaml_params(moveit_yaml)
    assert moveit_cm_params['hardware_synchronization'] == {
        'expect_blocking_read_write': True
    }


def test_franka_launch_expect_blocking_read_write_overrides(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: pathlib.Path,
) -> None:
    """Verify effective expect_blocking_read_write on franka.launch.py across modes and YAMLs."""
    _, module = load_launch_module('franka_bringup', 'franka.launch.py')
    launch_description = module.generate_launch_description()
    param_key = 'hardware_synchronization.expect_blocking_read_write'

    for namespace in ('', 'ns1'):
        sync_real_ctx = _build_launch_context(
            launch_description,
            {'robot_type': 'fr3', 'robot_ip': '172.16.0.4', 'namespace': namespace},
        )
        sync_real_params = _capture_ros2_control_parameters(monkeypatch, module, sync_real_ctx)
        assert (
            _resolve_effective_controller_manager_param(sync_real_params, param_key, namespace)
            is True
        )

        async_real_ctx = _build_launch_context(
            launch_description,
            {
                'robot_type': 'fr3',
                'robot_ip': '172.16.0.4',
                'is_async': 'true',
                'namespace': namespace,
            },
        )
        async_real_params = _capture_ros2_control_parameters(monkeypatch, module, async_real_ctx)
        assert (
            _resolve_effective_controller_manager_param(async_real_params, param_key, namespace)
            is False
        )

        sync_fake_ctx = _build_launch_context(
            launch_description,
            {
                'robot_type': 'fr3',
                'use_fake_hardware': 'true',
                'is_async': 'false',
                'namespace': namespace,
            },
        )
        sync_fake_params = _capture_ros2_control_parameters(monkeypatch, module, sync_fake_ctx)
        assert (
            _resolve_effective_controller_manager_param(sync_fake_params, param_key, namespace)
            is False
        )

    # Custom controllers_yaml that opens with a wildcard /** block before /**/controller_manager.
    custom_yaml = tmp_path / 'custom_controllers.yaml'
    custom_yaml.write_text(
        '/**:\n'
        '  ros__parameters:\n'
        '    use_sim_time: false\n'
        '/**:\n'
        '  controller_manager:\n'
        '    ros__parameters:\n'
        '      update_rate: 1000\n'
        '      hardware_synchronization:\n'
        '        expect_blocking_read_write: true\n',
        encoding='utf-8',
    )
    custom_sync_ctx = _build_launch_context(
        launch_description,
        {
            'robot_type': 'fr3',
            'robot_ip': '172.16.0.4',
            'controllers_yaml': str(custom_yaml),
        },
    )
    custom_sync_params = _capture_ros2_control_parameters(monkeypatch, module, custom_sync_ctx)
    assert _resolve_effective_controller_manager_param(custom_sync_params, param_key) is True

    custom_async_ctx = _build_launch_context(
        launch_description,
        {
            'robot_type': 'fr3',
            'robot_ip': '172.16.0.4',
            'is_async': 'true',
            'controllers_yaml': str(custom_yaml),
        },
    )
    custom_async_params = _capture_ros2_control_parameters(monkeypatch, module, custom_async_ctx)
    assert _resolve_effective_controller_manager_param(custom_async_params, param_key) is False

    # Custom controllers_yaml that omits hardware_synchronization entirely.
    minimal_yaml = tmp_path / 'minimal_controllers.yaml'
    minimal_yaml.write_text(
        '/**:\n'
        '  controller_manager:\n'
        '    ros__parameters:\n'
        '      update_rate: 1000\n',
        encoding='utf-8',
    )
    minimal_sync_ctx = _build_launch_context(
        launch_description,
        {
            'robot_type': 'fr3',
            'robot_ip': '172.16.0.4',
            'controllers_yaml': str(minimal_yaml),
        },
    )
    minimal_sync_params = _capture_ros2_control_parameters(monkeypatch, module, minimal_sync_ctx)
    assert _resolve_effective_controller_manager_param(minimal_sync_params, param_key) is True

    # Numeric '1' launch booleans disable expect_blocking_read_write just like 'true'.
    for flag_override in ({'is_async': '1'}, {'use_fake_hardware': '1'}):
        one_ctx = _build_launch_context(
            launch_description,
            {'robot_type': 'fr3', 'robot_ip': '172.16.0.4', **flag_override},
        )
        one_params = _capture_ros2_control_parameters(monkeypatch, module, one_ctx)
        assert _resolve_effective_controller_manager_param(one_params, param_key) is False


def test_tmrv0_2_and_duo_launch_expect_blocking_read_write_overrides(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: pathlib.Path,
) -> None:
    """Verify effective expect_blocking_read_write in tmrv0_2, fr3_duo, and mobile_fr3_duo."""
    param_key = 'hardware_synchronization.expect_blocking_read_write'
    _, tmr_module = load_launch_module('franka_bringup', 'tmrv0_2.launch.py')
    tmr_ld = tmr_module.generate_launch_description()

    tmr_sync_ctx = _build_launch_context(
        tmr_ld, {'controller_name': 'swerve_drive_controller'}
    )
    tmr_sync_params = _capture_ros2_control_parameters(monkeypatch, tmr_module, tmr_sync_ctx)
    assert _resolve_effective_controller_manager_param(tmr_sync_params, param_key) is True

    minimal_yaml = tmp_path / 'tmr_minimal_controllers.yaml'
    minimal_yaml.write_text(
        '/**:\n'
        '  controller_manager:\n'
        '    ros__parameters:\n'
        '      update_rate: 1000\n',
        encoding='utf-8',
    )
    tmr_minimal_ctx = _build_launch_context(
        tmr_ld,
        {
            'controller_name': 'swerve_drive_controller',
            'controllers_yaml': str(minimal_yaml),
        },
    )
    tmr_minimal_params = _capture_ros2_control_parameters(
        monkeypatch, tmr_module, tmr_minimal_ctx
    )
    assert _resolve_effective_controller_manager_param(tmr_minimal_params, param_key) is True

    for async_val in ('true', '1'):
        tmr_async_ctx = _build_launch_context(
            tmr_ld, {'controller_name': 'swerve_drive_controller', 'is_async': async_val}
        )
        tmr_async_params = _capture_ros2_control_parameters(
            monkeypatch, tmr_module, tmr_async_ctx
        )
        assert _resolve_effective_controller_manager_param(tmr_async_params, param_key) is False

    tmr_fake_config = os.path.join(
        get_package_share_directory('franka_bringup'),
        'test',
        'config',
        'test_fake_hardware_tmr.config.yaml',
    )
    tmr_fake_ctx = _build_launch_context(
        tmr_ld,
        {
            'robot_config_file': tmr_fake_config,
            'controller_name': 'swerve_drive_controller',
        },
    )
    tmr_fake_params = _capture_ros2_control_parameters(monkeypatch, tmr_module, tmr_fake_ctx)
    assert _resolve_effective_controller_manager_param(tmr_fake_params, param_key) is False

    tmr_fake_one_config = tmp_path / 'tmr_fake_one.config.yaml'
    tmr_fake_one_config.write_text(
        'tmr:\n'
        '  robot_type: tmrv0_2\n'
        '  use_fake_hardware: "1"\n',
        encoding='utf-8',
    )
    tmr_fake_one_ctx = _build_launch_context(
        tmr_ld,
        {
            'robot_config_file': str(tmr_fake_one_config),
            'controller_name': 'swerve_drive_controller',
        },
    )
    tmr_fake_one_params = _capture_ros2_control_parameters(
        monkeypatch, tmr_module, tmr_fake_one_ctx
    )
    assert _resolve_effective_controller_manager_param(tmr_fake_one_params, param_key) is False

    _, duo_module = load_launch_module('franka_bringup', 'fr3_duo.launch.py')
    duo_ld = duo_module.generate_launch_description()
    duo_ctx = _build_launch_context(
        duo_ld, {'controller_name': 'fr3_duo_joint_impedance_example_controller'}
    )
    duo_params = _capture_ros2_control_parameters(monkeypatch, duo_module, duo_ctx)
    assert _resolve_effective_controller_manager_param(duo_params, param_key) is False

    _, mobile_duo_module = load_launch_module('franka_bringup', 'mobile_fr3_duo.launch.py')
    mobile_duo_ld = mobile_duo_module.generate_launch_description()
    mobile_duo_ctx = _build_launch_context(
        mobile_duo_ld,
        {'controller_name': 'mobile_fr3_duo_joint_impedance_example_controller'},
    )
    mobile_duo_params = _capture_ros2_control_parameters(
        monkeypatch, mobile_duo_module, mobile_duo_ctx
    )
    assert _resolve_effective_controller_manager_param(mobile_duo_params, param_key) is False


def test_fr3_moveit_launch_expect_blocking_read_write(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Verify effective expect_blocking_read_write in franka_fr3_moveit_config/moveit.launch.py."""
    _, moveit_module = load_launch_module('franka_fr3_moveit_config', 'moveit.launch.py')
    param_key = 'hardware_synchronization.expect_blocking_read_write'

    for namespace in ('', 'ns1'):
        real_ctx = LaunchContext()
        real_ctx.launch_configurations['robot_ip'] = '172.16.0.4'
        real_ctx.launch_configurations['use_fake_hardware'] = 'false'
        real_ctx.launch_configurations['namespace'] = namespace
        real_params = _capture_ros2_control_parameters(monkeypatch, moveit_module, real_ctx)
        assert (
            _resolve_effective_controller_manager_param(real_params, param_key, namespace) is True
        )

        for fake_val in ('true', '1'):
            fake_ctx = LaunchContext()
            fake_ctx.launch_configurations['robot_ip'] = 'dont-care'
            fake_ctx.launch_configurations['use_fake_hardware'] = fake_val
            fake_ctx.launch_configurations['namespace'] = namespace
            fake_params = _capture_ros2_control_parameters(monkeypatch, moveit_module, fake_ctx)
            assert (
                _resolve_effective_controller_manager_param(fake_params, param_key, namespace)
                is False
            )
