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

from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from franka_smoke_tests import motion_test_utils
from franka_smoke_tests.motion_test_utils import (
    ensure_gz_sim_not_running,
    execute_full_body_trajectory_goal,
    FULL_BODY_CONTROLLER_JOINTS,
)
import pytest


class FakeClock:

    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


@pytest.fixture
def clock(monkeypatch):
    fake_clock = FakeClock()
    monkeypatch.setattr(motion_test_utils.time, 'monotonic', fake_clock.monotonic)
    monkeypatch.setattr(motion_test_utils.time, 'sleep', fake_clock.sleep)
    return fake_clock


def test_ensure_gz_sim_not_running_kills_only_gazebo_processes(clock, monkeypatch):
    commands = []
    monkeypatch.setattr(
        motion_test_utils.subprocess,
        'run',
        lambda cmd, check=False: commands.append(cmd),
    )

    ensure_gz_sim_not_running()

    patterns = [cmd[-1] for cmd in commands]
    assert patterns == [
        '^gz sim',
        '^gz sim',
        'ruby.*gz',
        'ros_gz_bridge',
        'ros_gz_sim',
    ]
    assert 'controller_manager' not in patterns
    assert 'robot_state_publisher' not in patterns


def test_execute_full_body_trajectory_goal_builds_and_executes_goal(clock, monkeypatch):
    sent_goals = []
    destroyed_clients = []

    class FakeGoalHandle:
        def __init__(self, accepted=True, status=GoalStatus.STATUS_SUCCEEDED, error_code=0):
            self.accepted = accepted
            self._status = status
            self._error_code = error_code

        def get_result_async(self):
            wrapped = SimpleNamespace(
                status=self._status,
                result=SimpleNamespace(
                    error_code=self._error_code, error_string=''
                ),
            )
            return SimpleNamespace(done=lambda: True, result=lambda: wrapped)

    class FakeActionClient:
        def __init__(self, node, action_type, action_name):
            self.action_name = action_name

        def wait_for_server(self, timeout_sec=None):
            return True

        def send_goal_async(self, goal):
            sent_goals.append(goal)
            handle = FakeGoalHandle(
                accepted=True,
                status=GoalStatus.STATUS_SUCCEEDED,
                error_code=FollowJointTrajectory.Result.SUCCESSFUL,
            )
            return SimpleNamespace(done=lambda: True, result=lambda: handle)

        def destroy(self):
            destroyed_clients.append(self.action_name)

    monkeypatch.setattr(motion_test_utils, 'ActionClient', FakeActionClient)
    monkeypatch.setattr(motion_test_utils.rclpy, 'spin_once', lambda *_args, **_kw: None)

    arm_joint_names = [
        f'{prefix}_fr3v2_joint{idx}'
        for prefix in ('left', 'right')
        for idx in range(1, 8)
    ]
    joint_state = SimpleNamespace(
        name=arm_joint_names,
        position=[0.1 * i for i in range(len(arm_joint_names))],
    )

    ok, reason = execute_full_body_trajectory_goal(
        SimpleNamespace(),
        joint_state,
        action_name='/full_body_controller/follow_joint_trajectory',
        duration_sec=3.0,
        delta_rad=0.1,
    )
    assert ok
    assert reason == 'goal succeeded'
    assert destroyed_clients == ['/full_body_controller/follow_joint_trajectory']
    assert len(sent_goals) == 1

    goal = sent_goals[0]
    assert tuple(goal.trajectory.joint_names) == FULL_BODY_CONTROLLER_JOINTS
    assert len(goal.trajectory.points) == 2

    midpoint, endpoint = goal.trajectory.points
    assert midpoint.time_from_start.sec == 1
    assert midpoint.time_from_start.nanosec == 500_000_000
    assert endpoint.time_from_start.sec == 3
    assert endpoint.time_from_start.nanosec == 0
    assert list(midpoint.positions[:3]) == [0.0, 0.0, 0.0]
    assert list(endpoint.positions[:3]) == [0.0, 0.0, 0.0]
    left_j4_idx = FULL_BODY_CONTROLLER_JOINTS.index('left_fr3v2_joint4')
    right_j4_idx = FULL_BODY_CONTROLLER_JOINTS.index('right_fr3v2_joint4')
    assert midpoint.positions[left_j4_idx] == pytest.approx(
        endpoint.positions[left_j4_idx] + 0.1
    )
    assert midpoint.positions[right_j4_idx] == pytest.approx(
        endpoint.positions[right_j4_idx] + 0.1
    )
    assert list(midpoint.velocities) == [0.0] * len(FULL_BODY_CONTROLLER_JOINTS)
    assert list(endpoint.velocities) == [0.0] * len(FULL_BODY_CONTROLLER_JOINTS)

    incomplete_state = SimpleNamespace(name=['left_fr3v2_joint1'], position=[0.0])
    ok, reason = execute_full_body_trajectory_goal(SimpleNamespace(), incomplete_state)
    assert not ok
    assert 'missing arm joints' in reason
