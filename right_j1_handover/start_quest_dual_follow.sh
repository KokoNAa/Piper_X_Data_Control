#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "$0")"
unset PYTHONPATH
source "$HOME/agx_arm_ws/setup_piperx.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
exec 9>"${XDG_RUNTIME_DIR:-$HOME}/touchgen-right-quest-follow.lock"
flock -n 9 || { echo '已有 Quest 实机遥操会话。' >&2; exit 1; }
exec python -Bu quest_dual_follow.py
