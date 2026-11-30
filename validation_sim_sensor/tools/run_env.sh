#!/bin/bash
# usage: run_env.sh <harness args>   (sourced ROS env + Gazebo paths of the force-insertion workspace)
source /opt/ros/humble/setup.bash
source /home/alessia/HELENE-force-insertion/install/setup.bash
export IGN_GAZEBO_RESOURCE_PATH=$(ros2 pkg prefix hw_description)/share:$(ros2 pkg prefix controller_helene)/share
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$(ros2 pkg prefix ign_ros2_control)/lib
cd "$(dirname "$0")"
exec python3 harness.py "$@"
