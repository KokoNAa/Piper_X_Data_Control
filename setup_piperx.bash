# Source from Bash. ROS Humble uses the Ubuntu system Python 3.10 ABI.
if [[ -z ${BASH_VERSION:-} ]]; then
    printf '%s\n' 'Use Bash to source setup_piperx.bash.' >&2
    return 1
fi
piperx_ws="$HOME/agx_arm_ws"
if [[ ! -r "$piperx_ws/.venv/bin/activate" || ! -r "$piperx_ws/install/setup.bash" ]]; then
    printf '%s\n' 'Run ./install.sh before opening the platform.' >&2
    return 1
fi
if declare -F conda >/dev/null; then
    while (( ${CONDA_SHLVL:-0} > 0 )); do
        conda deactivate || return 1
    done
fi
unset PYTHONHOME PYTHONPATH
source /opt/ros/humble/setup.bash || return 1
source "$piperx_ws/.venv/bin/activate" || return 1
source "$piperx_ws/install/local_setup.bash" || return 1
