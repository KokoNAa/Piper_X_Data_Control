#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
# Refuses before opening CAN unless manual commissioning is explicitly complete.
# Do not run beside read_only_feedback.py or another control driver on the same arm.
exec python3 -m piperx_shell_capture.robot_control_driver \
  --config "$HOME/agx_arm_ws/robot_control_config/hardware.yaml" --ros-args \
  -r __ns:=/right -p can_port:=can0 -p arm_type:=piper_x \
  -p effector_type:=agx_gripper -p auto_enable:=false -p control_enabled:=false -p speed_percent:=5
