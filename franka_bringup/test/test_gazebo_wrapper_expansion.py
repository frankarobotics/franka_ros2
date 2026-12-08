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
Expansion guard for all Gazebo bringup wrappers.

Ensures that each .gazebo.urdf.xacro expands without XacroException and
produces at least one <ros2_control> block (hardware not lost after migration).
"""

import pytest

from ros2_control_test_helpers import (
    expand_wrapper_urdf,
    expected_async_params,
    get_gazebo_bringup_wrapper,
    parse_hardware_components,
)
import xacro

GAZEBO_WRAPPERS = [
    'fr3_duo.gazebo.urdf.xacro',
    'fr3_duo_with_sensors.gazebo.urdf.xacro',
    'mobile_fr3_duo_v0_2.gazebo.urdf.xacro',
    'mobile_fr3_duo_v0_2_with_sensors.gazebo.urdf.xacro',
]

GAZEBO_ASYNC_MACRO_SNIPPETS = {
    'fr3_duo': """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test">
  <xacro:include filename="$(find franka_gazebo_bringup)/urdf/fr3_duo.ros2_control.xacro"/>
  <xacro:fr3_duo_ros2_control
      robot_types="${['fr3v2', 'fr3v2']}"
      arm_prefixes="${['left', 'right']}"
      is_async="true"
      thread_priority="97"
      include_effort_command="true"
      include_finger_joint="false">
    <hardware_plugin>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware_plugin>
  </xacro:fr3_duo_ros2_control>
</robot>
""",
    'mobile_fr3_duo': """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test">
  <xacro:include filename="$(find franka_gazebo_bringup)/urdf/mobile_fr3_duo.ros2_control.xacro"/>
  <xacro:mobile_fr3_duo_ros2_control
      mobile_robot_type="tmrv0_2"
      robot_types="${['tmrv0_2', 'fr3v2', 'fr3v2']}"
      arm_prefixes="${['left', 'right']}"
      is_async="true"
      thread_priority="97"
      include_effort_command="true"
      include_finger_joint="false"
      include_passive_base="true">
    <hardware_plugin>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware_plugin>
  </xacro:mobile_fr3_duo_ros2_control>
</robot>
""",
}


@pytest.mark.parametrize('wrapper_name', GAZEBO_WRAPPERS)
class TestGazeboWrapperExpansion:
    """Each gazebo wrapper must expand cleanly and emit ros2_control hardware."""

    def test_expands_without_exception(self, wrapper_name: str):
        """xacro.process_file succeeds (no XacroException on stale params)."""
        wrapper = get_gazebo_bringup_wrapper(wrapper_name)
        # All wrappers expand with defaults; no extra mappings needed.
        urdf = expand_wrapper_urdf(wrapper, mappings={})
        assert len(urdf) > 0

    def test_contains_ros2_control_block(self, wrapper_name: str):
        """Expanded URDF contains at least one <ros2_control> element."""
        wrapper = get_gazebo_bringup_wrapper(wrapper_name)
        urdf = expand_wrapper_urdf(wrapper, mappings={})
        assert '<ros2_control' in urdf, (
            f'{wrapper_name} expanded but contains no <ros2_control> block — '
            f'hardware emission lost'
        )


class TestGazeboAsyncScheduling:
    """Gazebo ros2_control macros keep scheduling_policy=detached."""

    @pytest.mark.parametrize(
        'snippet',
        GAZEBO_ASYNC_MACRO_SNIPPETS.values(),
        ids=GAZEBO_ASYNC_MACRO_SNIPPETS.keys(),
    )
    def test_gazebo_async_macro_uses_detached_scheduling(self, snippet: str):
        """Gazebo duo ros2_control macros emit scheduling_policy=detached."""
        doc = xacro.parse(snippet)
        xacro.process_doc(doc)
        components = parse_hardware_components(doc.toxml())
        assert len(components) == 1
        assert components[0].is_async == 'True'
        assert components[0].async_params == expected_async_params(
            'detached', '97', print_warnings='true'
        )
