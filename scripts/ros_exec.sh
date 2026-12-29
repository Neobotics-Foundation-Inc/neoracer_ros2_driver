#!/bin/bash
# Run a command with ROS 2 Humble and the driver workspace sourced, for the
# neoracer units' ExecStart and ExecStop lines:
#   ExecStart=/home/racecar/ros2_ws/src/neoracer_ros2_driver/scripts/ros_exec.sh python3 .../X.py
# The units set no discovery range: Humble has no ROS_AUTOMATIC_DISCOVERY_RANGE,
# and the tools on a laptop reach the car's nodes through its router.
set -e

source /opt/ros/humble/setup.bash
source "${RACECAR_WS:-/home/racecar/ros2_ws}/install/setup.bash"
exec "$@"
