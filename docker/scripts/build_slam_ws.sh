#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/noetic/setup.bash
cd "${SLAM_WS:-$HOME/slam_ws}"
catkin_make

