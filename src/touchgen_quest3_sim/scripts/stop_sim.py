#!/usr/bin/env python3
import json, os, signal, subprocess, time
from pathlib import Path
session = Path.home()/'agx_arm_ws/quest3_sim_runtime/session.json'
if not session.is_file():
    raise SystemExit('没有运行中的 Quest 仿真记录。')
record = json.loads(session.read_text())
proc = Path('/proc/%d' % record['pid'])
if proc.exists():
    ticks = (proc/'stat').read_text().rsplit(')',1)[1].split()[19]
    if ticks != record['start_ticks'] or b'touchgen_quest3_sim' not in (proc/'cmdline').read_bytes():
        raise SystemExit('Process identity changed; nothing stopped.')
    os.killpg(record['pgid'], signal.SIGINT)
    deadline=time.monotonic()+8
    while proc.exists() and time.monotonic()<deadline:
        time.sleep(.15)
    if proc.exists():
        raise SystemExit('仿真进程尚未退出，请查看启动日志。')
subprocess.run(['adb','-s',record['serial'],'reverse','--remove','tcp:8765'],capture_output=True)
session.unlink(missing_ok=True)
print('Stopped the isolated Quest simulation session.')
