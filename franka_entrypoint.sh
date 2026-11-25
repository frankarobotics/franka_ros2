#!/bin/bash

# Clone Franka dependencies into the workspace
vcs import /ros2_ws/src < /ros2_ws/src/dependency.repos --recursive --skip-existing

if git -C /ros2_ws/src/ros2_control grep -q manage_overruns -- hardware_interface 2>/dev/null; then
  echo "WARNING: /ros2_ws/src/ros2_control still carries the removed manage_overruns patch." >&2
  echo "  Reset it before building: git -C src/ros2_control checkout -- hardware_interface" >&2
  if [ ! -d /ros2_ws/src/realtime_tools ]; then
    echo "  Also import realtime_tools: vcs import src < src/dependency.repos --recursive" >&2
  fi
fi

exec "$@"
