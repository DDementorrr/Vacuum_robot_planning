#!/usr/bin/env bash
set -euo pipefail
project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
git submodule update --init --recursive slam_ws/third_party/FAST_LIO
source /opt/ros/noetic/setup.bash
catkin_make -C slam_ws -j2 -l2
source slam_ws/devel/setup.bash
catkin_make -C simulation_ws --pkg vacuum_robot_simulation -j2 -l2
source /opt/ros/noetic/setup.bash
catkin_make -C adhesion_robot_ws --pkg surface_trajectory_bridge surface_motion_control -j2 -l2
