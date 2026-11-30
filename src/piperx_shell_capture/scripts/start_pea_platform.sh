#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0 PYTHONUNBUFFERED=1
# Opens the UI only. Does not connect devices, enable motors or start a driver.
exec python3 -m piperx_shell_capture.pea_gui "$@"
