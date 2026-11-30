#!/usr/bin/env bash
set -eo pipefail
source "$HOME/agx_arm_ws/setup_piperx.bash"
set -u
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sdk_prefix="/opt/ros/$ROS_DISTRO"
sdk_lib="$sdk_prefix/lib/$(g++ -dumpmachine)"
g++ -std=c++11 -O2 "$script_dir/camera_inventory.cpp" \
  -I"$sdk_prefix/include" -L"$sdk_lib" -Wl,-rpath,"$sdk_lib" \
  -lrealsense2 -o "$script_dir/camera_inventory.bin"
