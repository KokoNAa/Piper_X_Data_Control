#!/usr/bin/env python3
"""Refuse a workspace release change while its processes still own devices."""
import os
from pathlib import Path

OWNERS = {
    'piperx_shell_capture.platform_gui', 'piperx_shell_capture.quest_teleop',
    'piperx_shell_capture.robot_control_driver', 'piperx_shell_capture.rc3',
    'piperx_shell_capture.pea_cli', 'quest_bridge', 'read_only_feedback.py',
    'connect_collection_devices.py', 'start_cameras.py', 'quest_right_follow_trial.py',
    'quest_dual_follow.py', 'agx_arm_ctrl_single_node', 'realsense2_camera_node',
}
root = Path(__file__).resolve().parents[1]
for proc in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        if proc.stat().st_uid != os.getuid():
            continue
        argv = [v for v in proc.read_bytes().decode().split('\0') if v]
        args = {Path(v).name for v in argv}
        if not args & OWNERS:
            continue
        env = (proc.parent / 'environ').read_bytes().split(b'\0')
        venv = [Path(os.fsdecode(v.removeprefix(b'VIRTUAL_ENV='))) for v in env if v.startswith(b'VIRTUAL_ENV=')]
        cwd = (proc.parent / 'cwd').resolve(strict=True)
    except (OSError, UnicodeError):
        continue
    if cwd.is_relative_to(root) or any(p.is_relative_to(root) for p in venv) or any(
            Path(arg).is_absolute() and Path(arg).is_relative_to(root) for arg in argv):
        raise SystemExit(f'请先关闭工作台和设备进程（PID {proc.parent.name}，{sorted(args & OWNERS)[0]}）。')
