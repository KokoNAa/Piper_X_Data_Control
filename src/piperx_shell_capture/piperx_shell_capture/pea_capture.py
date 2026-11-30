"""Independent PEA raw recorder. Imports ROS only in hardware recording commands."""
from collections import deque
import fcntl
import json
import os
from pathlib import Path
import threading
import time
import uuid

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
from std_msgs.msg import String

from .core import atomic_json, ordered_joints, sha256
from .image_codec import storage_config, storage_message
from .pea import CartesianActionPipeline, PeaSession, exclusive_json, fingerprint
from .pea_robot import RosPoseTransport, execute_chunk, motion_lock, require_commissioning, run_probe
from .pea_tasks import LEFT, task_id, record_task


class PeaCapture(Node):
    def __init__(self, cfg):
        super().__init__('pea_capture_' + uuid.uuid4().hex[:8])
        self.cfg = cfg; self.storage = storage_config(cfg)
        self.lock = threading.RLock(); self.latest = {}; self.last_change = {}; self.times = {}
        self.writer = None; self.directory = None; self.handles = []; self.session = None; self.fatal = None
        self.policy_transport = None; self.policy_pipeline = None; self.policy_guard = None; self.gripper_pub = None
        self.policy_sink = None
        self.subs = []
        for key, spec in cfg['streams'].items():
            qos = (QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
                   if spec.get('reliability') == 'reliable' else qos_profile_sensor_data)
            self.subs.append(self.create_subscription(get_message(spec['type']), spec['topic'],
                             lambda msg, k=key: self.receive(k, msg), qos))
        self.subs.append(self.create_subscription(String, '/pea/control/action_chunks', self.receive_policy, 1))

    def receive_policy(self, msg):
        with self.lock:
            if not self.writer or not self.session or self.session.meta['purpose'] != 'evaluation':
                return
            try:
                row = json.loads(msg.data)
                if row.get('episode_id') != self.session.meta['episode_id']:
                    return
                if len(msg.data) > 100000:
                    raise ValueError('policy packet too large')
                self.writer.write('/pea/control/action_chunks', serialize_message(msg), self.get_clock().now().nanoseconds)
                if self.policy_sink:
                    self.policy_sink(dict(row, action='policy_chunk', received_monotonic_ns=time.monotonic_ns()))
            except (ValueError, TypeError) as exc:
                self.fatal = 'invalid policy packet: ' + str(exc)

    def receive(self, key, msg):
        now = time.monotonic_ns()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        row = dict(stream=key, receive_monotonic_ns=now, source_timestamp_ns=stamp,
                   frame_id=msg.header.frame_id)
        try:
            kind = self.cfg['streams'][key]['type']
            if kind == 'sensor_msgs/msg/JointState':
                row['q'] = ordered_joints(msg, self.cfg['joint_names']).tolist()
                row['gripper_width_m'] = dict(zip(msg.name, msg.position)).get(self.cfg['gripper_joint'])
                if row['gripper_width_m'] is None or not np.isfinite(row['gripper_width_m']):
                    raise ValueError('missing measured gripper width')
            elif kind == 'geometry_msgs/msg/PoseStamped':
                p, q = msg.pose.position, msg.pose.orientation
                row['tcp_xyz_xyzw'] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
                if not np.isfinite(row['tcp_xyz_xyzw']).all() or abs(np.linalg.norm(row['tcp_xyz_xyzw'][3:]) - 1) > .01:
                    raise ValueError('invalid measured TCP pose/quaternion')
        except (KeyError, ValueError) as exc:
            row['error'] = str(exc)
        with self.lock:
            if key not in self.latest or self.latest[key]['source_timestamp_ns'] != stamp:
                self.last_change[key] = now
                self.times.setdefault(key, deque(maxlen=200)).append(now)
            self.latest[key] = row
            if self.writer is not None:
                try:
                    packet, info = storage_message(key, msg, self.cfg)
                    spec = self.storage['streams'][key]
                    ros_ns = self.get_clock().now().nanoseconds
                    self.writer.write(spec['topic'], serialize_message(packet), ros_ns)
                    self.index.write(json.dumps(dict(row, **info, storage_topic=spec['topic'],
                                                     receive_ros_ns=ros_ns), allow_nan=False) + '\n')
                except Exception as exc:
                    self.fatal = f'raw write failed: {exc}'

    def missing(self):
        now = time.monotonic_ns(); result = []
        with self.lock:
            for key, spec in self.cfg['streams'].items():
                if not spec['required']:
                    continue
                row = self.latest.get(key)
                if (not row or row.get('error') or row['source_timestamp_ns'] <= 0 or
                        now - row['receive_monotonic_ns'] > self.cfg['probe']['feedback_timeout_s'] * 1e9 or
                        now - self.last_change.get(key, 0) > self.cfg['probe']['feedback_timeout_s'] * 1e9):
                    result.append(key + ': missing/stale/invalid measured feedback')
                    continue
                times = [t for t in self.times.get(key, []) if now - t < 2e9]
                hz = (len(times) - 1) * 1e9 / (times[-1] - times[0]) if len(times) > 1 else 0
                if hz < spec['min_hz']:
                    result.append(f'{key}: measured rate {hz:.1f} Hz below requirement')
        return result

    def begin(self, fields):
        with self.lock:
            return self._begin(fields)

    def _begin(self, fields):
        missing = self.missing()
        if missing:
            raise ValueError('; '.join(missing))
        session=PeaSession(self.cfg, fields, simulated=self.cfg['simulated'], now_ns=time.monotonic_ns())
        root = Path(self.cfg['simulation_root'] if self.cfg['simulated'] else self.cfg['output_root']); root.mkdir(parents=True, exist_ok=True)
        for path in [root / '.capture.lock', Path(self.cfg['rc3_output_root']) / '.capture.lock']:
            path.parent.mkdir(parents=True,exist_ok=True)
            f = path.open('a'); self.handles.append(f)
            try:
                fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('RC3 or PEA recorder is already active') from exc
        for p in root.glob('*/episode.json'):
            old = json.loads(p.read_text())
            if record_task(old)!=task_id(self.cfg):
                raise ValueError('dataset contains another PEA task; use a separate task data root')
            if all(old.get(k) == fields.get(k) for k in ('purpose', 'condition', 'method', 'layout', 'pair', 'repeat')):
                raise ValueError('this trial already has a retained attempt; choose a new repeat ID')
        self.session = session
        episode = ('pea_left_' if task_id(self.cfg)==LEFT else 'pea_') + time.strftime('%Y%m%dT%H%M%S') + '_' + uuid.uuid4().hex[:8]
        self.directory = root / episode; self.directory.mkdir(exist_ok=False)
        self.session.meta.update(episode_id=episode, started_wall_time_ns=time.time_ns(),
                                 config_sha256=fingerprint(self.cfg), storage_config=self.storage,
                                 policy_adapter_attached=False, policy_actions_executed=0, next_policy_sequence=0, pea_effect_validated=False)
        self.index = (self.directory / 'index.jsonl').open('x', buffering=1)
        self.commands = (self.directory / 'commands.jsonl').open('x', buffering=1)
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(self.directory / 'raw'), storage_id='sqlite3'),
                         rosbag2_py.ConverterOptions('', ''))
        for spec in self.storage['streams'].values():
            self.writer.create_topic(rosbag2_py.TopicMetadata(name=spec['topic'], type=spec['type'], serialization_format='cdr'))
        for topic in ('/pea_capture/events', '/pea_capture/commands', '/pea/control/action_chunks'):
            self.writer.create_topic(rosbag2_py.TopicMetadata(name=topic, type='std_msgs/msg/String', serialization_format='cdr'))
        self.save()
        return self.directory

    def save(self):
        atomic_json(self.directory / 'episode.json', self.session.meta)

    def event(self, name):
        with self.lock:
            if self.missing() or self.fatal:
                raise ValueError(self.fatal or '; '.join(self.missing()))
            # Test the transition before opening a command interface.
            import copy
            trial = copy.deepcopy(self.session)
            trial.event(name, time.monotonic_ns())
            if name == 'execute_start' and self.session.meta['purpose'] == 'evaluation':
                self.arm_policy_interface()
            self.session.event(name, time.monotonic_ns())
            self.writer.write('/pea_capture/events', serialize_message(String(data=json.dumps(self.session.meta['events'][-1]))),
                              self.get_clock().now().nanoseconds)
            self.save()

    def sample(self):
        with self.lock:
            if self.missing() or self.fatal:
                raise ValueError(self.fatal or '; '.join(self.missing()))
            tcp = self.latest['tcp']; joint = self.latest['joints']
            return dict(pose=tcp['tcp_xyz_xyzw'], frame_id=tcp['frame_id'], q=joint['q'],
                        gripper_width_m=joint['gripper_width_m'], source_timestamp_ns=tcp['source_timestamp_ns'],
                        receive_monotonic_ns=tcp['receive_monotonic_ns'])

    def log_command(self, row):
        with self.lock:
            self.commands.write(json.dumps(row, allow_nan=False) + '\n')
            self.commands.flush(); os.fsync(self.commands.fileno())
            self.writer.write('/pea_capture/commands', serialize_message(String(data=json.dumps(row))),
                              self.get_clock().now().nanoseconds)

    def probe(self, cancelled):
        require_commissioning(self.cfg)
        if self.session.meta['purpose'] == 'demonstration' or (self.session.meta['purpose'] == 'evaluation' and self.session.meta['method'] == 'baseline'):
            raise ValueError('demonstrations and baseline evaluation do not run a probe')
        if len(self.session.meta['events']) != 1 or self.session.meta['events'][0]['event'] != 'scene_ready':
            raise ValueError('probe is allowed only after scene_ready and before execute_start')
        if (self.directory / 'probe.json').exists() or self.session.meta.get('probe'):
            raise ValueError('one probe per episode; preserve failed attempt and start a new record')
        reference = None
        if self.cfg.get('reference_file'):
            ref_path = Path(self.cfg['reference_file']).expanduser()
            reference = json.loads(ref_path.read_text())
            self.session.meta['reference_sha256'] = sha256(ref_path)
            exclusive_json(self.directory / 'reference.json', reference)
        if self.session.meta['method'] == 'pea' and reference is None:
            raise ValueError('PEA evaluation needs a hardware calibration reference')
        with motion_lock(self.cfg, own_capture=True):
            transport = RosPoseTransport(self, self.cfg, self.sample, self.log_command)
            try:
                trace = run_probe(transport, self.cfg, self.session.meta['condition'], reference, cancelled)
            except BaseException:
                if getattr(transport, 'partial_trace', None):
                    exclusive_json(self.directory / 'probe.json', transport.partial_trace)
                raise
            finally:
                transport.close()
        exclusive_json(self.directory / 'probe.json', trace)
        self.session.meta['probe'] = dict(file='probe.json', returned=trace['returned'], estimate=trace.get('estimate'))
        self.save()
        return trace

    def arm_policy_interface(self):
        require_commissioning(self.cfg)
        self.policy_guard = motion_lock(self.cfg, own_capture=True)
        self.policy_guard.__enter__()
        try:
            self.policy_transport = RosPoseTransport(self, self.cfg, self.sample, self.log_command)
            from sensor_msgs.msg import JointState
            self.gripper_pub = self.create_publisher(JointState, '/right/control/joint_states', 1)
            original = self.policy_transport.command
            def command(target, info):
                original(target, info)
                msg = JointState(); msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = [self.cfg['gripper_joint']]; msg.position = [info['gripper_width_m']]
                self.gripper_pub.publish(msg)
            self.policy_transport.command = command
            estimate = (self.session.meta.get('probe') or {}).get('estimate')
            self.policy_pipeline = CartesianActionPipeline(self.cfg, self.sample()['pose'],
                                    self.session.meta['condition'], self.session.meta['method'], estimate)
            self.session.meta['policy_adapter_attached'] = True
        except BaseException:
            self.close_policy(); raise

    def policy_chunk(self, actions, sequence, cancelled):
        events = {e['event'] for e in self.session.meta['events']}
        if not self.policy_transport or 'execute_start' not in events or 'release' in events:
            raise ValueError('policy actions require an active evaluation before release')
        if type(sequence) is not int or sequence != self.session.meta['next_policy_sequence']:
            raise ValueError('policy sequence mismatch; duplicate or out-of-order chunk refused')
        try:
            n = execute_chunk(self.policy_transport, self.policy_pipeline, actions, cancelled)
            self.session.meta['policy_actions_executed'] += n
            self.session.meta['next_policy_sequence'] += 1
            self.save()
        except BaseException as exc:
            self.fatal = f'policy execution failed: {exc}'
            raise

    def close_policy(self):
        if self.policy_transport:
            self.policy_transport.close(); self.policy_transport = None
        if self.gripper_pub:
            self.destroy_publisher(self.gripper_pub); self.gripper_pub = None
        if self.policy_guard:
            self.policy_guard.__exit__(None, None, None); self.policy_guard = None

    def finish(self, outcome, note='', success_evidence=None):
        with self.lock:
            if outcome == 'success' and (self.fatal or self.missing()):
                raise ValueError('cannot label a stream failure as success')
            if outcome == 'success' and self.session.meta['purpose'] == 'evaluation' and not self.session.meta['policy_actions_executed']:
                raise ValueError('no policy actions executed through the experiment interface')
            self.session.finish(outcome, time.monotonic_ns(), note, success_evidence)
            self.close_policy()
            self.session.meta['policy_path_exercised'] = bool(self.session.meta['policy_actions_executed'] > 0)
            self.session.meta['fatal'] = self.fatal
            self.writer = None
            for f in (self.index, self.commands):
                f.flush(); os.fsync(f.fileno()); f.close()
            self.save()
            files = [p for p in self.directory.rglob('*') if p.is_file() and p.name != 'checksums.json']
            exclusive_json(self.directory / 'checksums.json', {str(p.relative_to(self.directory)): sha256(p) for p in files})
            return self.directory

    def destroy_node(self):
        self.close_policy()
        for f in self.handles:
            f.close()
        self.handles.clear()
        return super().destroy_node()
