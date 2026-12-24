#!/usr/bin/env bash
# Independent MoveIt planner. No test.out, controller manager or s360eco_comm.
set -e
axis_vision_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
axis_ros_setup="${AXIS_HGGD_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
axis_ws_setup="${AXIS_HGGD_WS_SETUP:-$HOME/ESTUN_ros_ws/install/setup.bash}"
source "$axis_ros_setup"
source "$axis_ws_setup"
export ROS_DOMAIN_ID=52
export ROS_LOCALHOST_ONLY=1
export RCUTILS_LOGGING_USE_STDOUT=0
exec ros2 launch "$axis_vision_dir/hggd_plan_only.launch.py"
