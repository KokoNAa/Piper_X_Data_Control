#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
export ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
exec python3 -m piperx_shell_capture.platform_gui "$@"
