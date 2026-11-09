# franka_smoke_tests

Real-hardware smoke test package for `franka_ros2`.

## Overview

`franka_smoke_tests` isolates the physical-robot launch tests from `franka_bringup` so that
unit, xacro, launch-parsing, and fake-hardware tests remain in `franka_bringup` while real-hardware
smoke tests run exclusively in the dedicated CI hardware stage (`franka_smoke_tests/scripts/run_hardware_tests.sh`).

## Test Suite

- `franka_smoke_tests/controller_test_utils.py` — Shared utilities for controller state management,
  `move_to_start_example_controller` reset/completion checks, trajectory-aligned zero-velocity run
  durations, and single-session controller switching.
- `test/test_controller_test_utils.py` — Unit tests for `controller_test_utils.py`.
- `test/test_hardware_controllers.py` — Launches `franka.launch.py` and `move_group.launch.py`
  once (`test_0.config.yaml`, `robot_type:=fr3v2`, `load_gripper:=true`), pre-loads
  `move_to_start_example_controller`, exercises `franka_gripper` (`/franka_gripper/move`), and
  cycles `move_to_start_example_controller` -> deactivate -> configure target -> activate target ->
  monitor for trajectory-aligned zero-velocity duration -> deactivate across all 13 single-arm
  example controllers (including `joint_impedance_with_ik_example_controller`).
- `test/config/test_0.config.yaml` — Single-arm FR3 hardware test configuration.

## Running

Via the hardware test runner script (handles Desk control token, joint unlock, FCI activation,
and real-time core affinity):

```bash
./src/franka_smoke_tests/scripts/run_hardware_tests.sh <robot_ip> <user>:<password>
```

Or directly via `colcon test` when FCI is already active (the robot IP is configured at build time
via `colcon build --cmake-args -DROBOT_IP=<robot_ip>`, defaulting to `172.16.0.1`):

```bash
# Optional environment variables for franka_smoke_tests:
#   FRANKA_HW_TEST_CONTROLLER_RUN_SEC  base active run duration in seconds (default: 5)
#   FRANKA_HW_TEST_ROBOT_TYPE          robot_type override (default from test_0.config.yaml)
#   FRANKA_HW_TEST_LOAD_GRIPPER        true, false, or auto (default: load_gripper from test_0.config.yaml; auto probes TCP port 1338)
#   FRANKA_HW_TEST_CASES               comma-separated subset of controllers to run
colcon test --base-paths src --packages-select franka_smoke_tests \
  --event-handlers console_direct+ \
  --ctest-args --tests-regex 'test_hardware'
```
