#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
export ROS_LOCALHOST_ONLY=1
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$script_dir/joint_monitor.py" --start-driver "$@"
