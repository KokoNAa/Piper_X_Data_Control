#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ "$root" != "$(realpath -m "$HOME/agx_arm_ws")" ]]; then
    printf '%s\n' '请将仓库克隆或解压到 $HOME/agx_arm_ws（平台目前从这个位置读取本机配置）。' >&2
    exit 2
fi
if [[ "$EUID" == 0 ]]; then
    printf '%s\n' '请用日常 Ubuntu 账户运行安装脚本。系统依赖步骤会调用 sudo。' >&2
    exit 2
fi
case "${1:-}" in
    ''|--skip-apt) ;;
    *) echo 'Usage: ./install.sh [--skip-apt]' >&2; exit 2 ;;
esac
source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 22.04 ]]; then
    echo '本版本需要 Ubuntu 22.04 和 ROS 2 Humble。' >&2
    exit 2
fi
cd "$root"
if [[ "$(readlink "/proc/$$/fd/9" 2>/dev/null || true)" != "$root/.piperx-install.lock" ]]; then
    exec 9>"$root/.piperx-install.lock"
fi
flock -n 9 || { echo '安装已经在运行。' >&2; exit 1; }
if [[ -e install || -L install || -e .venv || -L .venv ]]; then
    /usr/bin/python3 scripts/check_idle.py
    for target in install .venv; do
        if [[ -e "$target" && ! -L "$target" ]]; then
            printf '已有独立安装目录 %s，请为发行版使用新的工作区。\n' "$root/$target" >&2
            exit 1
        fi
    done
fi
if [[ "${1:-}" != --skip-apt ]]; then
    if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
        printf '%s\n' '请先按 README 配置 ROS 2 Humble APT 源，再运行 ./install.sh。' >&2
        exit 1
    fi
    sudo apt-get update
    sudo apt-get install -y git iproute2 can-utils adb android-sdk-platform-tools-common zenity xdg-user-dirs build-essential pkg-config \
        python3-venv python3-colcon-common-extensions python3-yaml python3-numpy python3-scipy \
        python3-opencv python3-pil python3-pyqt5 python3-pytest \
        ros-humble-ros-base ros-humble-ament-cmake ros-humble-rosbag2-storage-default-plugins ros-humble-rosidl-default-generators \
        ros-humble-rviz2 ros-humble-xacro ros-humble-robot-state-publisher \
        ros-humble-joint-state-publisher-gui ros-humble-realsense2-camera ros-humble-librealsense2
fi
[[ -r /opt/ros/humble/setup.bash ]] || { echo '找不到 ROS 2 Humble。' >&2; exit 1; }
scripts/dependencies.sh
mkdir -p .releases
release="$(mktemp -d "$root/.releases/build.XXXXXXXX")"
unset PYTHONHOME PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
set +u
source /opt/ros/humble/setup.bash
set -u
/usr/bin/python3 -m venv --system-site-packages "$release/venv"
"$release/venv/bin/python" -m pip install -r requirements.txt "$root/vendor/pyAgxArm"
export PATH="$release/venv/bin:$PATH"
colcon --log-base "$release/log" build --base-paths src \
    --build-base "$release/build" --install-base "$release/install" \
    --packages-up-to agx_arm_ctrl agx_arm_description piperx_shell_capture touchgen_quest3_sim \
    --cmake-args -DBUILD_TESTING=OFF
set +u
source "$release/install/local_setup.bash"
set -u
"$release/venv/bin/python" -c 'import rclpy, rosbag2_py, pyAgxArm, PyQt5.QtWidgets, aiohttp, piperx_shell_capture.platform_gui; from touchgen_quest3_sim.kinematics import dual_description; dual_description()'
"$release/venv/bin/python" scripts/configure_rig.py init
scripts/install_desktop.sh
ln -s "$release/install" "$release/install-link"
ln -s "$release/venv" "$release/venv-link"
mv -Tf "$release/install-link" install
mv -Tf "$release/venv-link" .venv
printf '已安装 PiPER-X Data Control %s。使用 ./piperx devices 查看设备。\n' "$(cat VERSION)"
