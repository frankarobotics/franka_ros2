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
Trajectory goal and Gazebo cleanup utilities for smoke tests.

This module provides:
- ``execute_full_body_trajectory_goal`` for sending a ``FollowJointTrajectory`` goal
  to ``full_body_controller``
- ``ensure_gz_sim_not_running`` for cleaning up orphaned Gazebo simulation processes
"""

import math
import subprocess
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from franka_smoke_tests.controller_test_utils import FULL_BODY_CONTROLLER_JOINTS
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node as RclpyNode
from trajectory_msgs.msg import JointTrajectoryPoint

__all__ = [
    'FULL_BODY_CONTROLLER_JOINTS',
    'ensure_gz_sim_not_running',
    'execute_full_body_trajectory_goal',
]


def ensure_gz_sim_not_running() -> None:
    """Terminate orphaned Gazebo processes left by a crashed or timed-out run."""
    subprocess.run(['pkill', '-2', '-f', '^gz sim'], check=False)
    time.sleep(2)
    subprocess.run(['pkill', '-9', '-f', '^gz sim'], check=False)
    subprocess.run(['pkill', '-9', '-f', 'ruby.*gz'], check=False)
    subprocess.run(['pkill', '-9', '-f', 'ros_gz_bridge'], check=False)
    subprocess.run(['pkill', '-9', '-f', 'ros_gz_sim'], check=False)
    time.sleep(2)


def _duration_msg(seconds: float) -> Duration:
    whole_seconds = int(math.floor(seconds))
    nanoseconds = int(round((seconds - whole_seconds) * 1_000_000_000))
    if nanoseconds >= 1_000_000_000:
        whole_seconds += 1
        nanoseconds -= 1_000_000_000
    return Duration(sec=whole_seconds, nanosec=nanoseconds)


def _extract_joint_positions(current_joint_state) -> dict[str, float]:
    if isinstance(current_joint_state, dict):
        return {str(k): float(v) for k, v in current_joint_state.items()}
    names = getattr(current_joint_state, 'name', None) or []
    positions = getattr(current_joint_state, 'position', None) or []
    return {str(name): float(pos) for name, pos in zip(names, positions)}


def execute_full_body_trajectory_goal(
    node: RclpyNode,
    current_joint_state,
    action_name: str = '/full_body_controller/follow_joint_trajectory',
    duration_sec: float = 3.0,
    delta_rad: float = 0.1,
    timeout_sec: float = 15.0,
) -> tuple[bool, str]:
    """
    Send a 2-point ``FollowJointTrajectory`` goal to ``full_body_controller`` and wait.

    Displaces ``left_fr3v2_joint4`` and ``right_fr3v2_joint4`` by ``delta_rad`` at
    ``duration_sec / 2`` and returns to the initial arm pose at ``duration_sec`` with
    zero velocities, keeping ``planar_x``, ``planar_y``, ``planar_theta`` at ``0.0``.
    """
    joint_positions = _extract_joint_positions(current_joint_state)
    arm_joints = FULL_BODY_CONTROLLER_JOINTS[3:]
    missing_arm_joints = [j for j in arm_joints if j not in joint_positions]
    if missing_arm_joints:
        return (
            False,
            f'missing arm joints in current_joint_state: {missing_arm_joints}',
        )

    initial_positions = [
        0.0 if j in ('planar_x', 'planar_y', 'planar_theta') else joint_positions[j]
        for j in FULL_BODY_CONTROLLER_JOINTS
    ]
    midpoint_positions = [
        (pos + delta_rad)
        if j in ('left_fr3v2_joint4', 'right_fr3v2_joint4')
        else pos
        for j, pos in zip(FULL_BODY_CONTROLLER_JOINTS, initial_positions)
    ]
    zero_velocities = [0.0] * len(FULL_BODY_CONTROLLER_JOINTS)

    midpoint = JointTrajectoryPoint(
        positions=midpoint_positions,
        velocities=list(zero_velocities),
        time_from_start=_duration_msg(duration_sec / 2.0),
    )
    endpoint = JointTrajectoryPoint(
        positions=list(initial_positions),
        velocities=list(zero_velocities),
        time_from_start=_duration_msg(duration_sec),
    )

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(FULL_BODY_CONTROLLER_JOINTS)
    goal.trajectory.points = [midpoint, endpoint]

    action_client = ActionClient(node, FollowJointTrajectory, action_name)
    try:
        if not action_client.wait_for_server(timeout_sec=timeout_sec):
            return False, f'action server {action_name} not available'

        send_future = action_client.send_goal_async(goal)
        deadline = time.monotonic() + timeout_sec
        while not send_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.01)
        if not send_future.done():
            return False, f'timed out sending goal to {action_name}'

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False, f'goal rejected by {action_name}'

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + timeout_sec
        while not result_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.01)
        if not result_future.done():
            return False, f'timed out waiting for result from {action_name}'

        wrapped_result = result_future.result()
        if wrapped_result is None:
            return False, f'empty result from {action_name}'
        result = getattr(wrapped_result, 'result', None)
        error_code = getattr(result, 'error_code', None)
        if (
            wrapped_result.status != GoalStatus.STATUS_SUCCEEDED
            or error_code != FollowJointTrajectory.Result.SUCCESSFUL
        ):
            error_string = getattr(result, 'error_string', '')
            return False, (
                f'goal failed (status={wrapped_result.status}, '
                f'error_code={error_code}, error_string={error_string!r})'
            )
        return True, 'goal succeeded'
    finally:
        action_client.destroy()
