#!/usr/bin/env python3
"""Synthetic ROS/UI acceptance. Never opens CAN or publishes robot control topics."""
import os
os.environ.update(ROS_DOMAIN_ID='88', ROS_LOCALHOST_ONLY='1', QT_QPA_PLATFORM='offscreen')
import json
from pathlib import Path
import queue
import signal
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import yaml
from PyQt5 import QtWidgets as W
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState, Image

from piperx_shell_capture.pea import load_pea_config
from piperx_shell_capture.pea_gui import PeaPanel
from piperx_shell_capture.platform_live import LiveStore

source = Path(__file__).resolve().parents[1]
work = Path(tempfile.mkdtemp(prefix='pea_acceptance_'))
cfg = load_pea_config(source / 'config/pea_hardware.yaml')
for key in ('output_root', 'simulation_root', 'rc3_output_root'):
    cfg[key] = str(work / key)
Path(cfg['rc3_output_root']).mkdir()
sentinel = Path(cfg['rc3_output_root']) / 'untouched.txt'; sentinel.write_text('KEEP RC3 DATA')
path = work / 'hardware.yaml'; path.write_text(yaml.safe_dump(cfg))
report = dict(simulated=True, hardware_validated=False, CAN_opened=False, robot_motion_commands_sent=0, checks=[])
app = W.QApplication([]); app.setQuitOnLastWindowClosed(False)
panel = PeaPanel(LiveStore(), config_path=path)
panel.resize(1250, 1100); panel.show(); app.processEvents()
assert not panel.start_button.isEnabled() and not panel.probe_button.isEnabled()
panel.preview_button.click(); assert '0 条' in panel.result.text()
panel.check_button.click(); assert '自检通过' in panel.result.text(), panel.result.text()
panel.plan_button.click(); assert len(panel.plan_rows) == 60
panel.plan_choice.setCurrentIndex(2); assert panel.purpose.currentData() == 'evaluation'
panel.grab().save(str(work / 'pea_offline.png'))
report['checks'].append('PEA UI offline preview, numerical check, balanced plan and disconnected guards')
panel.close(); panel.timer.stop()

mock = dict(cfg); mock['simulated'] = True
mock['streams'] = {k: dict(v, topic='/pea_mock/' + k) for k, v in cfg['streams'].items()}
mock['tcp_frame'] = 'pea_mock/base_link'
mock_path = work / 'mock.yaml'; mock_path.write_text(yaml.safe_dump(mock))
load_pea_config(mock_path)
rclpy.init(); node = rclpy.create_node('pea_acceptance_mock')
pubs = {}
for key in ('joints', 'tcp', 'fixed_rgb', 'right_rgb'):
    kind = JointState if key == 'joints' else PoseStamped if key == 'tcp' else Image
    pubs[key] = node.create_publisher(kind, '/pea_mock/' + key, 10)
stop = threading.Event(); pause = threading.Event()
def publishing():
    while not stop.is_set():
        if not pause.is_set():
            stamp = node.get_clock().now().to_msg()
            j = JointState(); j.header.stamp = stamp; j.header.frame_id = mock['tcp_frame']
            j.name = cfg['joint_names'] + [cfg['gripper_joint']]; j.position = [0.] * 6 + [.03]
            p = PoseStamped(); p.header.stamp = stamp; p.header.frame_id = mock['tcp_frame']
            p.pose.position.x = .3; p.pose.position.z = .3; p.pose.orientation.w = 1.
            pubs['joints'].publish(j); pubs['tcp'].publish(p)
            for key in ('fixed_rgb', 'right_rgb'):
                m = Image(); m.header.stamp = stamp; m.header.frame_id = key
                m.height = 48; m.width = 64; m.step = 192; m.encoding = 'rgb8'
                m.data = np.full((48, 64, 3), 100, np.uint8).tobytes(); pubs[key].publish(m)
        time.sleep(1 / 30)
worker = threading.Thread(target=publishing, daemon=True); worker.start()
children = []

def spawn(repeat):
    fields = dict(purpose='demonstration', condition='nominal', method='baseline', layout='layout_001',
                  pair='pair_001', repeat=repeat, operator='SOFTWARE_TEST_ONLY')
    child = subprocess.Popen([sys.executable, '-u', '-m', 'piperx_shell_capture.pea_cli', '--config', str(mock_path),
                              'record', '--fields', json.dumps(fields)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True)
    children.append(child); inbox = queue.Queue(); lines = []
    def read():
        for line in child.stdout:
            lines.append(line)
            if line.startswith('@pea '):
                inbox.put(json.loads(line[5:]))
    threading.Thread(target=read, daemon=True).start()
    return child, inbox, lines

def expect(child, inbox, lines, kind, timeout=15):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            m = inbox.get(timeout=.2)
        except queue.Empty:
            if child.poll() is not None:
                raise RuntimeError('recorder exited: ' + ''.join(lines))
            continue
        if m['type'] == kind:
            return m
    raise RuntimeError('wait timeout: ' + ''.join(lines))

def send(child, **msg):
    child.stdin.write(json.dumps(msg) + '\n'); child.stdin.flush()

try:
    child, inbox, lines = spawn(1); state = expect(child, inbox, lines, 'state')
    episode = Path(state['path'])
    for event in ('scene_ready', 'execute_start', 'release'):
        send(child, action='event', event=event); expect(child, inbox, lines, 'state')
        time.sleep(.2)
    send(child, action='event', event='task_complete'); expect(child, inbox, lines, 'rejected')
    time.sleep(3.1)
    send(child, action='event', event='task_complete'); expect(child, inbox, lines, 'state')
    send(child, action='finish', outcome='success'); expect(child, inbox, lines, 'saved')
    assert child.wait(timeout=10) == 0
    meta = json.loads((episode / 'episode.json').read_text())
    assert meta['simulated'] and meta['outcome'] == 'success' and (episode / 'checksums.json').exists()
    assert episode.parent == Path(cfg['simulation_root'])
    from piperx_shell_capture.pea_export import export_demonstration
    try:
        export_demonstration(episode)
        raise AssertionError('synthetic export was accepted')
    except ValueError:
        pass
    report['checks'].append('synthetic ROS raw recording, stage rejection, stability hold, finalization and export isolation')
    child, inbox, lines = spawn(2); state = expect(child, inbox, lines, 'state')
    child.send_signal(signal.SIGINT); expect(child, inbox, lines, 'saved'); child.wait(timeout=10)
    assert json.loads((Path(state['path']) / 'episode.json').read_text())['outcome'] == 'aborted'
    report['checks'].append('SIGINT preserves aborted raw record and checksums')
    child, inbox, lines = spawn(3); state = expect(child, inbox, lines, 'state')
    pause.set(); expect(child, inbox, lines, 'saved'); child.wait(timeout=10)
    assert json.loads((Path(state['path']) / 'episode.json').read_text())['outcome'] == 'aborted'
    report['checks'].append('stream loss aborts and preserves recording')
    assert sentinel.read_text() == 'KEEP RC3 DATA'
    assert sorted(p.name for p in Path(cfg['rc3_output_root']).iterdir()) == ['.capture.lock', 'untouched.txt']
    assert node.count_publishers('/right/control/move_p') == 0
    assert node.count_publishers('/right/control/joint_states') == 0
    report.update(passed=True, work=str(work))
finally:
    stop.set(); worker.join(timeout=2)
    for child in children:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.terminate(); child.wait(timeout=5)
    node.destroy_node(); rclpy.try_shutdown()
    (work / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps(report, ensure_ascii=False, indent=2))
