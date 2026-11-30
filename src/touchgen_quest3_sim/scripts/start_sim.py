#!/usr/bin/env python3
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import yaml
from ament_index_python.packages import get_package_share_directory
from piperx_shell_capture.quest_teleop import bridge_ready

workspace = Path.home() / 'agx_arm_ws'
runtime = workspace / 'quest3_sim_runtime'
runtime.mkdir(exist_ok=True)
session_file = runtime / 'session.json'
if session_file.exists():
    old = json.loads(session_file.read_text())
    cmdline = Path('/proc/%d/cmdline' % old['pid'])
    if cmdline.exists() and b'touchgen_quest3_sim' in cmdline.read_bytes():
        print('Simulation session already running:', old['pid'])
        raise SystemExit(0)
with socket.socket() as probe:
    if probe.connect_ex(('127.0.0.1', 8765)) == 0:
        raise SystemExit('8765 已被占用，请先关闭已有的 Quest 会话。')
template = Path(get_package_share_directory('agx_arm_description')) / 'rviz/display.rviz'
config = yaml.safe_load(template.read_text())
manager = config['Visualization Manager']
manager['Global Options']['Fixed Frame'] = 'world'
for display in manager['Displays']:
    if display['Class'] == 'rviz_default_plugins/RobotModel':
        display['Description Topic']['Value'] = '/quest3_sim/robot_description'
        display['Description Topic']['Durability Policy'] = 'Transient Local'
        display['Links'] = {'All Links Enabled': True, 'Expand Tree': False}
    if display['Class'] == 'rviz_default_plugins/TF':
        display['Enabled'] = False
        display['Value'] = False
manager['Displays'].append({'Class': 'rviz_default_plugins/MarkerArray', 'Name': 'Hand targets', 'Enabled': True,
                            'Topic': {'Value': '/quest3_sim/model/targets', 'Reliability Policy': 'Reliable', 'Durability Policy': 'Volatile', 'History Policy': 'Keep Last', 'Depth': 5}})
manager['Views']['Current']['Focal Point'].update({'X': .25, 'Y': 0., 'Z': .25})
manager['Views']['Current']['Distance'] = 1.8
config['Window Geometry'].update({'Width': 1200, 'Height': 760, 'X': 40, 'Y': 40})
(runtime / 'quest3_sim.rviz').write_text(yaml.safe_dump(config, sort_keys=False))
env = os.environ.copy()
if not (env.get('DISPLAY') or env.get('WAYLAND_DISPLAY')):
    raise SystemExit('请在 Ubuntu 桌面终端启动 Quest 仿真。')
env.update({'ROS_DOMAIN_ID': '87', 'ROS_LOCALHOST_ONLY': '1', 'QT_QPA_PLATFORM': 'xcb', 'PYTHONDONTWRITEBYTECODE': '1'})
serial = subprocess.check_output(['adb', '-d', 'get-serialno'], text=True, timeout=8).strip()
device = ['adb', '-s', serial]
browser = subprocess.check_output(device + ['shell', 'pm', 'path', 'com.oculus.browser'], text=True, timeout=8)
if not browser.strip().startswith('package:'):
    raise SystemExit('未识别 Quest 浏览器，请连接 Quest 并允许 USB 调试。')
subprocess.run(device + ['reverse', 'tcp:8765', 'tcp:8765'], check=True, timeout=8)
command = ['bash', '-c', 'source "$HOME/agx_arm_ws/setup_piperx.bash"; exec ros2 launch touchgen_quest3_sim simulation.launch.py']
with (runtime / 'launch.log').open('w') as log:
    process = subprocess.Popen(command, env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
ticks = Path('/proc/%d/stat' % process.pid).read_text().rsplit(')', 1)[1].split()[19]
record = {'pid': process.pid, 'pgid': process.pid, 'start_ticks': ticks, 'serial': serial, 'ros_domain': 87,
          'url': 'http://localhost:8765', 'log': str(runtime / 'launch.log')}
try:
    deadline = time.monotonic() + 8
    while not bridge_ready():
        if process.poll() is not None or time.monotonic() >= deadline:
            raise RuntimeError(f"Quest 仿真启动失败，查看 {record['log']}")
        time.sleep(.15)
    subprocess.run(device + ['shell', 'am', 'start', '-a', 'android.intent.action.VIEW',
                             '-d', 'http://localhost:8765/', '-p', 'com.oculus.browser'], check=True, timeout=10)
    session_file.write_text(json.dumps(record, indent=2))
except BaseException:
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
    subprocess.run(device + ['reverse', '--remove', 'tcp:8765'], capture_output=True)
    raise
print(json.dumps(record, indent=2))
