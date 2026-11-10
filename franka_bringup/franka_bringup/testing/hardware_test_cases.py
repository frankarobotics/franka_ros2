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
Hardware test case definitions, shared between the test files and CMake.

This module is stdlib-only, so that franka_bringup/CMakeLists.txt can
enumerate the cases at configure time and register one ctest test per case:

    python3 -m franka_bringup.testing.hardware_test_cases --list example
    python3 -m franka_bringup.testing.hardware_test_cases --list generic

Each printed line is '<ctest test name>|<case selection>'. The case selection
is passed to the test via the FRANKA_HW_TEST_CASES environment variable and
selects the parametrized cases of that ctest test (see filter_test_parameters).

Every example-suite ctest test pairs its case with the preceding move_to_start
run, because the cases rely on the robot having reached the start pose. A
'ctest --repeat until-pass' retry of a failed case therefore re-establishes
the start pose before re-running the case. Generic-suite cases run
move_to_start internally, so their ctest tests contain only the case itself.
"""

import argparse
import os
import re
import sys

CASE_SELECTION_ENV_VAR = 'FRANKA_HW_TEST_CASES'

EXAMPLE_SUITE = 'example'
GENERIC_SUITE = 'generic'

EXAMPLE_INITIALIZE_STEP = {
    'controller_name': 'move_to_start_example_controller',
    'config_file_name': 'test_0.config.yaml',
}

# The IK example needs the compute_ik service of move_group, which only its own launch file
# starts.
_IK_LAUNCH_FILE = 'joint_impedance_with_ik_example_controller.launch.py'
_IK_ACTIVATION_TIMEOUT_SEC = 60.0
# move_group logs these on every start, the IK example does not use its planning pipeline or
# trajectory execution.
_MOVE_GROUP_IGNORED_ERROR_PATTERNS = [
    'No 3D sensor plugin(s) defined for octomap updates',
]

EXAMPLE_PARAMETERS = [
    {
        'controller_name': 'cartesian_elbow_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'cartesian_orientation_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'cartesian_orientation_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'cartesian_pose_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'cartesian_pose_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'cartesian_velocity_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'elbow_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'gravity_compensation_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'gravity_compensation_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'gripper_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_with_ik_example_controller',
        'config_file_name': 'test_0.config.yaml',
        'launch_file': _IK_LAUNCH_FILE,
        'activation_timeout_sec': _IK_ACTIVATION_TIMEOUT_SEC,
        'ignored_error_patterns': _MOVE_GROUP_IGNORED_ERROR_PATTERNS,
    },
    {
        'controller_name': 'joint_impedance_with_ik_example_controller',
        'config_file_name': 'test_1.config.yaml',
        'launch_file': _IK_LAUNCH_FILE,
        'activation_timeout_sec': _IK_ACTIVATION_TIMEOUT_SEC,
        'ignored_error_patterns': _MOVE_GROUP_IGNORED_ERROR_PATTERNS,
    },
    {
        'controller_name': 'joint_position_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'joint_velocity_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'model_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'model_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'gravity_compensation_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
    {
        'controller_name': 'joint_position_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
    {
        'controller_name': 'move_to_start_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
]

GENERIC_PARAMETERS = [
    {
        'name': 'joint_position_example_controller',
        'description': 'Joint position control test',
        'needs_move_to_start': True,
    },
    {
        'name': 'cartesian_velocity_example_controller',
        'description': 'Cartesian velocity control test',
        'needs_move_to_start': True,
    },
    {
        'name': 'cartesian_orientation_example_controller',
        'description': 'Cartesian orientation control test',
        'needs_move_to_start': True,
    },
]


def example_case_id(parameter):
    """Identify an example-suite case by '<controller_name>/<config_file_name>'."""
    return f"{parameter['controller_name']}/{parameter['config_file_name']}"


def generic_case_id(parameter):
    """Identify a generic-suite case by its controller name."""
    return parameter['name']


def interleave_initialize_step(parameters):
    """
    Put the move_to_start initialize step in front of every example case.

    The cases rely on the robot having reached the start pose in the preceding case.
    """
    result = []
    for parameter in parameters:
        result.extend([EXAMPLE_INITIALIZE_STEP, parameter])
    return result


def filter_test_parameters(parameters, case_id):
    """
    Reduce parametrized cases to the ones selected via FRANKA_HW_TEST_CASES.

    Only the first occurrence of each selected case id is kept. Without the
    environment variable the list is returned unchanged (full suite).
    """
    raw_value = os.environ.get(CASE_SELECTION_ENV_VAR, '').strip()
    if not raw_value:
        return parameters
    remaining = list(dict.fromkeys(raw_value.split(',')))  # deduplicate, preserve order
    filtered = []
    for parameter in parameters:
        if case_id(parameter) in remaining:
            remaining.remove(case_id(parameter))
            filtered.append(parameter)
    if not filtered:
        raise ValueError(f'no test cases match {CASE_SELECTION_ENV_VAR}={raw_value!r}')
    return filtered


def _ctest_name(suite, case_id):
    # example + 'cartesian_pose_example_controller/test_0.config.yaml'
    #   -> 'test_hardware_example__cartesian_pose_example_controller__test_0'
    safe = re.sub(r'[^A-Za-z0-9]+', '_', case_id.removesuffix('.config.yaml')).strip('_')
    return f'test_hardware_{suite}__{safe}'


def listing_lines(suite):
    """Yield '<ctest test name>|<case selection>' lines for CMake consumption."""
    if suite == EXAMPLE_SUITE:
        initialize_id = example_case_id(EXAMPLE_INITIALIZE_STEP)
        for parameter in EXAMPLE_PARAMETERS:
            case_id = example_case_id(parameter)
            yield f'{_ctest_name(suite, case_id)}|{initialize_id},{case_id}'
    else:
        for parameter in GENERIC_PARAMETERS:
            case_id = generic_case_id(parameter)
            yield f'{_ctest_name(suite, case_id)}|{case_id}'


def main():
    argument_parser = argparse.ArgumentParser(description=__doc__)
    argument_parser.add_argument(
        '--list',
        choices=[EXAMPLE_SUITE, GENERIC_SUITE],
        required=True,
        dest='suite',
        help="print the suite's cases as '<ctest test name>|<case selection>' lines",
    )
    args = argument_parser.parse_args()
    for line in listing_lines(args.suite):
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
