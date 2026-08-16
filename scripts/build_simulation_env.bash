#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PX4_DIR="${PX4_DIR:-${HOME}/PX4/PX4-Autopilot}"
BUILD_JOBS="${BUILD_JOBS:-2}"

source /opt/ros/noetic/setup.bash
catkin_make -C "${PROJECT_ROOT}/slam_ws" -j"${BUILD_JOBS}" -l"${BUILD_JOBS}"

source "${PROJECT_ROOT}/slam_ws/devel/setup.bash"
if [[ ! -e "${PROJECT_ROOT}/simulation_ws/src/CMakeLists.txt" ]]; then
  catkin_init_workspace "${PROJECT_ROOT}/simulation_ws/src"
fi
catkin_make -C "${PROJECT_ROOT}/simulation_ws" -j"${BUILD_JOBS}" -l"${BUILD_JOBS}"

make -C "${PX4_DIR}" -j"${BUILD_JOBS}" px4_sitl_default sitl_gazebo-classic
