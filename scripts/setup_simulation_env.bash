#!/usr/bin/env bash

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "This script must be sourced: source scripts/setup_simulation_env.bash" >&2
  exit 1
fi

_vacuum_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export VACUUM_ROBOT_PROJECT_ROOT="$(cd "${_vacuum_script_dir}/.." && pwd)"
export PX4_DIR="${PX4_DIR:-${HOME}/PX4/PX4-Autopilot}"

_vacuum_require_file() {
  if [[ ! -f "$1" ]]; then
    echo "Missing required setup file: $1" >&2
    return 1
  fi
}

_vacuum_require_file /opt/ros/noetic/setup.bash || return 1
_vacuum_require_file "${VACUUM_ROBOT_PROJECT_ROOT}/slam_ws/devel/setup.bash" || return 1
_vacuum_require_file "${VACUUM_ROBOT_PROJECT_ROOT}/simulation_ws/devel/setup.bash" || return 1
_vacuum_require_file "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" || return 1

source /opt/ros/noetic/setup.bash
source "${VACUUM_ROBOT_PROJECT_ROOT}/slam_ws/devel/setup.bash"
source "${VACUUM_ROBOT_PROJECT_ROOT}/simulation_ws/devel/setup.bash" --extend

export ROS_PACKAGE_PATH="${PX4_DIR}:${PX4_DIR}/Tools/simulation/gazebo-classic/sitl_gazebo-classic:${ROS_PACKAGE_PATH:-}"
source "${PX4_DIR}/Tools/simulation/gazebo-classic/setup_gazebo.bash" \
  "${PX4_DIR}" "${PX4_DIR}/build/px4_sitl_default"

unset _vacuum_script_dir
unset -f _vacuum_require_file
