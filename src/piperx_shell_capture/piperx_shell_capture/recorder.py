"""Read-only ROS subscriptions, raw rosbag2 storage and interactive events."""
import json
import fcntl
import os
from pathlib import Path
import shutil
import threading
import time
import uuid
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
import rosbag2_py
from std_msgs.msg import String

from . import __version__
from .core import Protocol, atomic_json, ordered_joints, safe_id, sha256
from .tasks import task_key, profile, event_topic, episode_annotations, check_existing_episode, capture_mode_metadata, staged_replay
from .image_codec import storage_config, storage_message, storage_settings


def header_ns(msg):
    if not hasattr(msg, 'header'):
        return None
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class Capture(Node):
    def __init__(self, config):
        super().__init__(task_key(config) + '_capture_' + uuid.uuid4().hex[:8])
        self.cfg = config
        self.storage_cfg = storage_config(config)
        self.lock = threading.RLock()
        self.latest = {}
        self.last_advance = {}
        self.received_counts = {}
        self.writer = None
        self.index = None
        self.directory = None
        self.protocol = Protocol(config['quality'], task_key(config), config.get('workflow'))
        self.meta = None
        self.fatal = None
        self.dataset_lock = None
        self.prefix_q = None
        self.prefix_drift = 0.0
        self.ready_q = None
        self.ready_drift = 0.0
        self.recent_joints = deque(maxlen=2000)
        self.subscriptions_owned = []
        for key, spec in config['streams'].items():
            qos = (QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
                   if spec.get('reliability') == 'reliable' else qos_profile_sensor_data)
            self.subscriptions_owned.append(self.create_subscription(
                get_message(spec['type']), spec['topic'],
                lambda msg, k=key: self.receive(k, msg), qos))
        self.event_topic = event_topic(config)
        self.event_pub = self.create_publisher(String, self.event_topic, 10)

    def receive(self, key, msg):
        now_mono = time.monotonic_ns()
        now_ros = self.get_clock().now().nanoseconds
        row = {'stream': key, 'receive_monotonic_ns': now_mono,
               'receive_ros_ns': now_ros, 'source_timestamp_ns': header_ns(msg)}
        if hasattr(msg, 'header'):
            row['frame_id'] = msg.header.frame_id
        spec = self.cfg['streams'][key]
        try:
            if spec['type'] == 'sensor_msgs/msg/JointState':
                row['q'] = ordered_joints(msg, self.cfg['joint_names']).tolist()
                row['names'] = list(msg.name)
                row['position'] = list(msg.position)
                row['velocity'] = list(msg.velocity)
                row['effort'] = list(msg.effort)
                row['gripper_width_m'] = dict(zip(msg.name, msg.position)).get(self.cfg['gripper_joint'])
                if not all(np.isfinite(x).all() for x in [row['position'], row['velocity'], row['effort']]):
                    raise ValueError('nonfinite JointState')
            elif spec['type'] == 'geometry_msgs/msg/PoseStamped':
                p, q = msg.pose.position, msg.pose.orientation
                row['tcp_xyz_xyzw'] = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
                if not np.isfinite(row['tcp_xyz_xyzw']).all():
                    raise ValueError('nonfinite TCP')
            elif spec['type'] == 'sensor_msgs/msg/Image':
                row.update(height=msg.height, width=msg.width, encoding=msg.encoding,
                           payload_bytes=len(msg.data))
                if msg.height <= 0 or msg.width <= 0 or len(msg.data) != msg.height * msg.step:
                    raise ValueError('invalid Image dimensions/payload')
            elif spec['type'] == 'sensor_msgs/msg/CompressedImage':
                row.update(format=msg.format, payload_bytes=len(msg.data))
                if not msg.data:
                    raise ValueError('empty compressed image')
        except (KeyError, ValueError) as exc:
            row['error'] = str(exc)
        with self.lock:
            previous = self.latest.get(key)
            if previous is None or row['source_timestamp_ns'] != previous['source_timestamp_ns']:
                self.last_advance[key] = now_mono
            self.latest[key] = row
            self.received_counts[key] = self.received_counts.get(key, 0) + 1
            if key == self.cfg['joint_source'] and 'q' in row:
                self.recent_joints.append((now_mono, row['q']))
                track = (self.protocol.next_stage in ('cue_end','cue_removed','choices_ready','teaching_start')
                         if staged_replay(self.cfg) else self.protocol.next_stage not in ('first_contact','task_complete',None))
                if self.prefix_q is not None and track:
                    self.prefix_drift = max(self.prefix_drift, float(np.max(np.abs(np.array(row['q']) - self.prefix_q))))
                if self.ready_q is not None and self.protocol.next_stage == 'execute_start':
                    self.ready_drift = max(self.ready_drift, float(np.max(np.abs(np.array(row['q']) - self.ready_q))))
            if self.writer is not None and now_mono >= self.meta['start_monotonic_ns']:
                try:
                    packet,encoded_info=storage_message(key,msg,self.cfg)
                    stored=self.storage_cfg['streams'][key]
                    row.update(encoded_info,storage_topic=stored['topic'],storage_type=stored['type'])
                    self.writer.write(stored['topic'], serialize_message(packet), now_ros)
                    self.index.write(json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n')
                except Exception as exc:
                    self.fatal = f'write failed: {exc}'

    def missing(self):
        now = time.monotonic_ns()
        result = []
        with self.lock:
            for key, spec in self.cfg['streams'].items():
                if not spec['required']:
                    continue
                row = self.latest.get(key)
                if row is None:
                    result.append(f'{key}: no messages on {spec["topic"]}')
                elif row.get('error'):
                    result.append(f'{key}: {row["error"]}')
                elif not row['source_timestamp_ns'] or row['source_timestamp_ns'] <= 0:
                    result.append(f'{key}: missing source timestamp')
                elif (now - self.last_advance.get(key, 0)) / 1e9 > self.cfg['quality']['stale_seconds']:
                    result.append(f'{key}: timestamp stopped advancing')
                elif (now - row['receive_monotonic_ns']) / 1e9 > self.cfg['quality']['stale_seconds']:
                    result.append(f'{key}: stale feedback')
        return result

    def begin(self, args):
        with self.lock:
            if args.repeat < 1:
                raise ValueError('repeat must be positive')
            safe_id(args.layout); safe_id(args.group)
            annotations = episode_annotations(self.cfg, args)
            missing = self.missing()
            if missing:
                raise ValueError('; '.join(missing))
            root = Path(self.cfg['output_root'])
            root.mkdir(parents=True, exist_ok=True)
            self.dataset_lock = (root / '.capture.lock').open('a')
            try:
                fcntl.flock(self.dataset_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('another recorder is active in this dataset') from exc
            # A layout, including all targets/repeats, belongs to one split.
            for path in root.glob('*/episode.json'):
                from .annotations import load_episode_metadata
                old = load_episode_metadata(path.parent)
                check_existing_episode(old, self.cfg, args, annotations)
            if shutil.disk_usage(root).free < 1024**3:
                raise ValueError('less than 1 GiB free space')
            episode_id = args.episode or time.strftime('%Y%m%dT%H%M%S') + '_' + uuid.uuid4().hex[:8]
            self.directory = root / safe_id(episode_id)
            self.directory.mkdir(exist_ok=False)
            self.meta = {
                'schema': f'piperx.{task_key(self.cfg)}.episode.v1', 'collector_version': __version__,
                'episode_id': episode_id, 'task': profile(self.cfg)['name'],
                'layout_id': safe_id(args.layout), 'group_id': safe_id(args.group),
                'target': args.target, 'repeat': args.repeat, 'split': args.split,
                'mode': args.mode, 'simulated': self.cfg['simulated'],
                'deferred_contact_annotation': bool(getattr(args, 'defer_contact_annotation', False)),
                'history_policy': 'exclude_teaching_and_cleanup' if staged_replay(self.cfg) else 'full_recording',
                'operator': args.operator, 'instruction': self.cfg['instruction'],
                'status': 'recording', 'outcome': None, 'events': [],
                'config': self.storage_cfg, 'capture_config': self.cfg,
                'image_storage': storage_settings(self.cfg), 'arm': self.cfg['arm'],
                'start_wall_time_ns': time.time_ns(), 'start_monotonic_ns': time.monotonic_ns(),
                'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
                'timestamps': {'bag': 'ROS receipt time ns', 'source': 'original header stamp ns',
                               'receive_monotonic_ns': 'collector callback monotonic clock ns'},
                'units': {'joints': 'rad', 'tcp_position': 'm', 'quaternion_order': 'xyzw'},
                'joint_source': self.cfg['joint_source'],
                'collector_source_hashes': {p.name: sha256(p) for p in Path(__file__).parent.glob('*.py')},
                **capture_mode_metadata(args.mode),
                'exact_current_match': False, 'hardware_validated': False,
                'calibration': None,
                'collection_plan': getattr(args, 'plan_provenance', None),
                **annotations,
            }
            calibration = self.cfg.get('calibration_file')
            if calibration:
                path = Path(calibration).expanduser()
                shutil.copyfile(path, self.directory / 'calibration.yaml')
                self.meta['calibration'] = {'file': 'calibration.yaml', 'sha256': sha256(path)}
            atomic_json(self.directory / 'episode.json', self.meta)
            self.index = (self.directory / 'index.jsonl').open('x', buffering=1)
            self.writer = rosbag2_py.SequentialWriter()
            self.writer.open(rosbag2_py.StorageOptions(uri=str(self.directory / 'raw'), storage_id='sqlite3'),
                             rosbag2_py.ConverterOptions('', ''))
            for spec in self.storage_cfg['streams'].values():
                self.writer.create_topic(rosbag2_py.TopicMetadata(name=spec['topic'], type=spec['type'], serialization_format='cdr'))
            self.writer.create_topic(rosbag2_py.TopicMetadata(name=self.event_topic, type='std_msgs/msg/String', serialization_format='cdr'))
            self._write_event({'event': 'episode_start', 'monotonic_ns': self.meta['start_monotonic_ns']})
            return self.directory

    def _write_event(self, row):
        row = dict(row, episode_id=self.meta['episode_id'], ros_time_ns=self.get_clock().now().nanoseconds)
        msg = String(data=json.dumps(row, ensure_ascii=False))
        self.writer.write(self.event_topic, serialize_message(msg), row['ros_time_ns'])
        # A DDS/context failure must not prevent durable episode finalization.
        try:
            if rclpy.ok(context=self.context):
                self.event_pub.publish(msg)
        except Exception as exc:
            self.meta.setdefault('event_publish_errors', []).append(str(exc))
        self.meta['events'].append(row)
        atomic_json(self.directory / 'episode.json', self.meta)

    def event(self, event):
        with self.lock:
            if self.meta.get('deferred_contact_annotation') and event in ('first_contact', 'task_complete'):
                raise ValueError('contact/completion must be annotated from video after recording')
            missing = self.missing()
            if missing:
                raise ValueError('; '.join(missing))
            if staged_replay(self.cfg):
                if event == 'teaching_start' and self.prefix_drift > self.cfg['quality']['prefix_joint_drift_rad']:
                    raise ValueError('robot moved before teaching_start; abort and recollect')
                if event == 'execute_ready':
                    recent = [(t,q) for t,q in self.recent_joints if time.monotonic_ns()-t <= 1_000_000_000]
                    if len(recent)<2 or recent[-1][0]-recent[0][0] < 750_000_000:
                        raise ValueError('wait for at least one second of fresh stationary joint feedback')
                    if float(np.ptp(np.array([q for _,q in recent]),axis=0).max()) > self.cfg['quality']['prefix_joint_drift_rad']:
                        raise ValueError('robot is not stationary yet; wait before execute_ready')
                if event == 'execute_start' and self.ready_drift > self.cfg['quality']['prefix_joint_drift_rad']:
                    raise ValueError('robot moved after execute_ready; abort and recollect')
            if event == 'execute_start' and self.prefix_drift > self.cfg['quality']['prefix_joint_drift_rad']:
                raise ValueError(f'robot moved during cue prefix ({self.prefix_drift:.4f} rad); abort and recollect')
            row = self.protocol.mark(event, time.monotonic_ns())
            if event == 'cue_start':
                self.prefix_q = np.array(self.latest[self.cfg['joint_source']]['q'])
                self.meta['cue_start_joint_rad'] = self.prefix_q.tolist()
            if event == 'execute_ready':
                self.ready_q = np.array(self.latest[self.cfg['joint_source']]['q'])
                self.ready_drift = 0.0
                self.meta['execute_ready_joint_rad'] = self.ready_q.tolist()
            if event == 'execute_start':
                self.meta['execute_start_joint_rad'] = self.latest[self.cfg['joint_source']]['q']
                self.meta['prefix_max_joint_drift_rad'] = self.prefix_drift
                if staged_replay(self.cfg):
                    self.meta['ready_max_joint_drift_rad'] = self.ready_drift
            self._write_event(row)

    def finish(self, outcome, touched_target=None, non_target_contacts=0, note=''):
        with self.lock:
            if outcome == 'pending_annotation' and (not self.meta.get('deferred_contact_annotation') or
                                                   self.protocol.next_stage != 'first_contact'):
                raise ValueError('done requires all prefix events including execute_start')
            if outcome == 'success':
                if self.protocol.next_stage is not None:
                    raise ValueError('success requires every protocol event')
                if touched_target != self.meta['target'] or non_target_contacts != 0:
                    raise ValueError('exclusive success requires correct target and no other contact')
            self._write_event({'event': 'episode_end', 'monotonic_ns': time.monotonic_ns()})
            self.meta.update(status=('pending_annotation' if outcome == 'pending_annotation' else
                                    'aborted' if outcome == 'aborted' else 'complete'),
                             outcome='unreviewed' if outcome == 'pending_annotation' else outcome,
                             touched_target=touched_target, non_target_contacts=non_target_contacts,
                             note=note, annotation_source='operator', fatal=self.fatal)
            self.index.flush()
            os.fsync(self.index.fileno())
            self.index.close()
            self.index = None
            # Humble closes/finalizes metadata when the writer is released.
            self.writer = None
            atomic_json(self.directory / 'episode.json', self.meta)
            return self.directory

    def destroy_node(self):
        if self.dataset_lock is not None:
            self.dataset_lock.close()
            self.dataset_lock = None
        return super().destroy_node()


def start_spin(node):
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    return executor, thread
