#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 PYTHONDONTWRITEBYTECODE=1
exec python3 -B "$HOME/agx_arm_ws/right_j1_handover/operator_panel.py" --integrated driver \
    --owner piperx_shell_capture.robot_control_driver "$@"
