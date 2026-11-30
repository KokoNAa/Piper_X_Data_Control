#!/usr/bin/env bash
set -eo pipefail
# Run only AFTER connecting and identifying the physical CAN adapter.
# Does not enter drag mode, enable motors or accept motion commands.
# speed_percent=0 skips the driver's startup speed/mode configuration command.
# ROS/ament setup scripts read optional variables that may be unset.
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
if [[ $# -ne 2 ]]; then
  echo 'Usage: bash read_only_driver.sh <verified CAN interface> <left|right>' >&2
  exit 2
fi
case "$2" in left|right) ;; *) echo 'arm must be left or right' >&2; exit 2;; esac
ip -details link show "$1"
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$script_dir/read_only_feedback.py" --ros-args \
  -r "__ns:=/$2" -p "can_port:=$1" -p arm_type:=piper_x \
  -p effector_type:=agx_gripper -p auto_enable:=false \
  -p control_enabled:=false -p speed_percent:=0
