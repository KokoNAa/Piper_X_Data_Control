#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0 PYTHONUNBUFFERED=1
if [[ ${1:-} == --workbench-only ]]; then
    shift
    exec python3 -m piperx_shell_capture.platform_gui "$@"
fi
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${1:-} == --can-only ]]; then
    exec python3 "$script_dir/connect_collection_devices.py" "$@"
fi
exec python3 "$script_dir/connect_collection_devices.py" --launch-platform "$@"
