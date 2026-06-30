#!/usr/bin/env bash
set -euo pipefail

SCRIPT_NAME="${1:-velocity_run.py}"

source /opt/ros/noetic/setup.bash
if [ -f "${ADHESION_WS:-$HOME/adhesion_robot_ws}/devel/setup.bash" ]; then
  source "${ADHESION_WS:-$HOME/adhesion_robot_ws}/devel/setup.bash"
fi

rosrun adhesion_robot_rc_control "$SCRIPT_NAME"

