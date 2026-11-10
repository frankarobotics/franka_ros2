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

from franka_bringup.testing import controller_test_utils
from franka_bringup.testing.controller_test_utils import (
    controller_manager_name,
    DEFAULT_RUN_DURATION_SEC,
    get_controller_run_duration_sec,
    monitor_controller_active,
    namespaced_name,
    RUN_DURATION_ENV_VAR,
    wait_for_controller_active,
)
import pytest

CONTROLLER = 'test_controller'


class FakeClock:

    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeClient:
    """Reports the controller state given by state_at(time) for CONTROLLER."""

    def __init__(self, clock, state_at):
        self._clock = clock
        self._state_at = state_at

    def list_controllers(self):
        state = self._state_at(self._clock.now)
        if state is None:
            return [SimpleNamespace(name='other_controller', state='active')]
        return [SimpleNamespace(name=CONTROLLER, state=state)]


@pytest.fixture
def clock(monkeypatch):
    fake_clock = FakeClock()
    monkeypatch.setattr(controller_test_utils.time, 'monotonic', fake_clock.monotonic)
    monkeypatch.setattr(controller_test_utils.time, 'sleep', fake_clock.sleep)
    return fake_clock


def test_wait_for_controller_active_after_loading_and_configuring(clock):
    def state_at(now):
        return None if now < 2.0 else ('inactive' if now < 3.0 else 'active')

    active, reason = wait_for_controller_active(FakeClient(clock, state_at), CONTROLLER)

    assert active
    assert reason == 'active'
    assert clock.now == pytest.approx(3.0)


def test_wait_for_controller_active_gives_up_when_activation_was_rejected(clock):
    active, reason = wait_for_controller_active(
        FakeClient(clock, lambda now: None if now < 2.0 else 'inactive'),
        CONTROLLER,
        timeout_sec=45.0,
        inactive_grace_sec=10.0,
    )

    assert not active
    assert 'stayed inactive for 10s' in reason
    assert clock.now == pytest.approx(12.0)


def test_wait_for_controller_active_times_out_when_never_loaded(clock):
    active, reason = wait_for_controller_active(
        FakeClient(clock, lambda now: None), CONTROLLER, timeout_sec=5.0
    )

    assert not active
    assert reason == 'not active after 5s (last state: not loaded)'
    assert clock.now == pytest.approx(5.0)


def test_monitor_controller_active_for_full_duration(clock):
    kept_running, reason = monitor_controller_active(
        FakeClient(clock, lambda now: 'active'), CONTROLLER, duration_sec=5.0
    )

    assert kept_running
    assert reason == 'active for 5.0s'


def test_monitor_controller_active_detects_deactivation(clock):
    kept_running, reason = monitor_controller_active(
        FakeClient(clock, lambda now: 'active' if now < 1.2 else 'inactive'),
        CONTROLLER,
        duration_sec=5.0,
    )

    assert not kept_running
    assert reason == 'left the active state after 1.5s (state: inactive)'


def test_get_controller_run_duration_sec(monkeypatch):
    monkeypatch.delenv(RUN_DURATION_ENV_VAR, raising=False)
    assert get_controller_run_duration_sec() == DEFAULT_RUN_DURATION_SEC

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, ' 12.5 ')
    assert get_controller_run_duration_sec() == 12.5

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, 'long')
    with pytest.raises(ValueError, match='must be a number of seconds'):
        get_controller_run_duration_sec()

    monkeypatch.setenv(RUN_DURATION_ENV_VAR, '-1')
    with pytest.raises(ValueError, match='must not be negative'):
        get_controller_run_duration_sec()


def test_namespaced_names():
    assert controller_manager_name() == '/controller_manager'
    assert controller_manager_name('test_namespace') == '/test_namespace/controller_manager'
    assert namespaced_name(CONTROLLER, '/test_namespace/') == f'/test_namespace/{CONTROLLER}'
    assert namespaced_name(CONTROLLER) == f'/{CONTROLLER}'
