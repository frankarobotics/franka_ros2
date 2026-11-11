# franka_smoke_tests

Gazebo and real-hardware smoke tests for `franka_ros2` (single-arm FR3, FR3 Duo, and Mobile FR3 Duo).

## Running

### Gazebo Smoke Tests

```bash
GZ_IP=127.0.0.1 colcon test --base-paths src --packages-select franka_smoke_tests \
  --event-handlers console_direct+ \
  --ctest-args --tests-regex 'test_gazebo'
```

### Real-Hardware Smoke Tests

Via the hardware test runner script (acquires the Desk control token, unlocks joints, activates FCI, pins real-time core affinity, and runs `--tests-regex 'test_hardware'`):

```bash
./src/franka_smoke_tests/scripts/run_hardware_tests.sh <robot_ip> <user>:<password>
```

Or directly via `colcon test` when FCI is already active (`ROBOT_IP` is set at build time via `colcon build --cmake-args -DROBOT_IP=<robot_ip>`, defaulting to `172.16.0.1`):

```bash
# Optional environment variables:
#   FRANKA_HW_TEST_CONTROLLER_RUN_SEC  base active run duration in seconds (default: 5)
#   FRANKA_HW_TEST_ROBOT_TYPE          robot_type override (default from test_0.config.yaml)
#   FRANKA_HW_TEST_LOAD_GRIPPER        true, false, or auto (auto probes TCP port 1338)
#   FRANKA_HW_TEST_CASES               comma-separated subset of controllers to run
colcon test --base-paths src --packages-select franka_smoke_tests \
  --event-handlers console_direct+ \
  --ctest-args --tests-regex 'test_hardware'
```
