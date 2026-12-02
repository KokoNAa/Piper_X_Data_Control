#!/usr/bin/env bash
set -eo pipefail

speed=${1:-8}
mode=${2:-stairvla}
usage='Usage: bash start_quest_right_follow.sh [3|5|8] [high|normal|response|response7|response10|stream30|replay|firmware100|stairvla] (response/stream30/stairvla require 8)'
case "$speed" in
    3|5|8) ;;
    *) echo "$usage" >&2; exit 2 ;;
esac
firmware_trial=0
replay_only=0
case "$mode" in
    high) follow_options=(--high-follow); wrist_crossing=0 ;;
    stairvla)
        [ "$speed" = 8 ] || { echo "$usage" >&2; exit 2; }
        follow_options=(--stairvla)
        wrist_crossing=0
        ;;
    normal) follow_options=(--wrist-crossing); wrist_crossing=1 ;;
    stream30|replay)
        [ "$speed" = 8 ] || { echo "$usage" >&2; exit 2; }
        follow_options=(--wrist-crossing --response-profile 10 --stream-30)
        wrist_crossing=1
        if [ "$mode" = replay ]; then
            follow_options+=(--replay-latest)
            replay_only=1
        fi
        mode=normal
        ;;
    firmware100)
        [ "$speed" = 8 ] || { echo "$usage" >&2; exit 2; }
        follow_options=(--wrist-crossing --response-profile 100 --stream-30 --firmware-100)
        firmware_trial=1
        wrist_crossing=0
        ;;
    response|response7|response10)
        [ "$speed" = 8 ] || { echo "$usage" >&2; exit 2; }
        follow_options=(--wrist-crossing --response-profile)
        if [ "$mode" != response ]; then follow_options+=("${mode#response}"); fi
        wrist_crossing=1
        mode=normal
        ;;
    *) echo "$usage" >&2; exit 2 ;;
esac
cd -- "$(dirname -- "$0")"
unset PYTHONPATH
source "$HOME/agx_arm_ws/setup_piperx.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
exec 9>"${XDG_RUNTIME_DIR:-$HOME}/touchgen-right-quest-follow.lock"
flock -n 9 || { echo '右臂 Quest 连续遥操已启动。' >&2; exit 1; }

workspace=$(python -c 'from operator_panel import load_config; from quest_dual_follow import quest_workspace_mm; print(*quest_workspace_mm(load_config(integrated=True)))')
read -r -a workspace_mm <<< "$workspace"
token=$(python -c 'import secrets; print(secrets.token_hex(16))')
url="http://localhost:8765/?right_j1_trial=$token&j1_check=workspace&continuous=1&follow_speed=$speed&follow_hz=30&follow_mode=$mode&wrist_crossing=$wrist_crossing&firmware_trial=$firmware_trial&replay_only=$replay_only"
adb -d reverse tcp:8765 tcp:8765
adb -d shell -n "am start -a android.intent.action.VIEW -d '$url' -p com.oculus.browser"
exec python -Bu quest_right_follow_trial.py --continuous --speed-deg-s "$speed" "${follow_options[@]}" \
    --workspace-mm "${workspace_mm[@]}" --token "$token"
