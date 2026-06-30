#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/noetic/setup.bash
cd "${ADHESION_WS:-$HOME/adhesion_robot_ws}"
catkin_make

