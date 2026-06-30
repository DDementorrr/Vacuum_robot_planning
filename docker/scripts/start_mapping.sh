#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/noetic/setup.bash
if [ -f "${SLAM_WS:-$HOME/slam_ws}/devel/setup.bash" ]; then
  source "${SLAM_WS:-$HOME/slam_ws}/devel/setup.bash"
fi

roslaunch point_lio mapping_mid360.launch

