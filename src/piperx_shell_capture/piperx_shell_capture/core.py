"""ROS-independent protocol, configuration and trajectory checks."""
import hashlib
import json
import math
import re
from pathlib import Path

import numpy as np
import yaml
from .tasks import PROFILES, profile, task_key, timing_rules

STAGES = ('cue_start', 'cue_end', 'occlusion_complete', 'scene_clear',
          'execute_start', 'first_contact', 'task_complete')
TARGETS = ('left', 'center', 'right')
SUPPORTED = {'sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage',
             'sensor_msgs/msg/JointState', 'sensor_msgs/msg/CameraInfo',
             'geometry_msgs/msg/PoseStamped', 'diagnostic_msgs/msg/DiagnosticArray'}


def safe_id(value):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,95}', value):
        raise ValueError('ID must use letters/numbers/_/./-, max 96 characters')
    return value


def atomic_json(path, value):
    path = Path(path)
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
    temp.replace(path)


def sha256(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def camera_keys(cfg):
    return tuple(key for key in ('fixed_rgb', 'left_rgb', 'right_rgb') if key in cfg['streams'])


def load_config(path):
    cfg = yaml.safe_load(Path(path).read_text())
    from .image_codec import storage_settings
    storage_settings(cfg)
    task = task_key(cfg)
    if task == 'rc3' and cfg.get('instruction') != PROFILES['rc3']['instruction']:
        raise ValueError('RC3 instruction must be target-independent and match the fixed task instruction')
    for _, _, key in timing_rules(cfg):
        if key not in cfg['quality']:
            raise ValueError(f'missing quality threshold: {key}')
    if not isinstance(cfg.get('simulated'), bool):
        raise ValueError('simulated must be an explicit boolean')
    if len(cfg['joint_names']) != 6 or len(set(cfg['joint_names'])) != 6:
        raise ValueError('six unique joint names required')
    seen = set()
    for key, spec in cfg['streams'].items():
        if spec.get('reliability', 'best_effort') not in ('best_effort', 'reliable'):
            raise ValueError(f'invalid stream reliability: {key}')
        if spec['type'] not in SUPPORTED or not spec['topic'].startswith('/'):
            raise ValueError(f'invalid stream: {key}')
        if spec['topic'] in seen:
            raise ValueError('duplicate topics are not allowed')
        seen.add(spec['topic'])
    source = cfg['streams'][cfg['joint_source']]
    if source['type'] != 'sensor_msgs/msg/JointState' or not source['required']:
        raise ValueError('joint_source must be a required JointState stream')
    required_cameras = ('fixed_rgb', 'right_rgb') if task == 'rc3' else ('fixed_rgb', 'left_rgb', 'right_rgb')
    for key in required_cameras:
        if key not in cfg['streams']:
            raise ValueError(f'missing required camera stream: {key}')
    for key in camera_keys(cfg):
        spec = cfg['streams'][key]
        if not spec['required'] or spec['type'] not in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'):
            raise ValueError('all configured RGB streams must be required image streams')
    for value in cfg['quality'].values():
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError('quality thresholds must be positive and finite')
    cfg['output_root'] = str(Path(cfg['output_root']).expanduser())
    return cfg


def ordered_joints(msg, names):
    if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
        raise ValueError('malformed JointState names/position')
    values = dict(zip(msg.name, msg.position))
    result = np.array([values[n] for n in names], dtype=float)
    if not np.isfinite(result).all():
        raise ValueError('nonfinite joint measurement')
    return result


class Protocol:
    def __init__(self, quality, task='shell', workflow=None):
        self.quality = quality
        cfg = {'schema': f'piperx.{task}.config.v1', 'workflow': workflow}
        self.stages = profile(cfg)['stages']
        self.rules = timing_rules(cfg)
        self.events = []

    @property
    def next_stage(self):
        return self.stages[len(self.events)] if len(self.events) < len(self.stages) else None

    def mark(self, event, now):
        if event is None or event != self.next_stage:
            raise ValueError(f'expected {self.next_stage}, got {event}')
        times = {x['event']: x['monotonic_ns'] for x in self.events}
        for end, start, threshold in self.rules:
            if event == end and (now - times[start]) / 1e9 < self.quality[threshold]:
                raise ValueError(f'{end}: wait at least {self.quality[threshold]} s after {start}')
        if self.events and now <= self.events[-1]['monotonic_ns']:
            raise ValueError('event time must increase')
        row = {'event': event, 'monotonic_ns': now}
        self.events.append(row)
        return row


def joint_samples(directory, cfg):
    rows = []
    source = cfg['joint_source']
    for line in (Path(directory) / 'index.jsonl').open():
        row = json.loads(line)
        if row['stream'] == source and 'q' in row and not row.get('error'):
            rows.append(row)
    return rows


def replay_plan(directory, cfg, speed_scale=None):
    """Reconstruct measured joint positions; these are NOT original commands."""
    directory = Path(directory)
    from .annotations import load_episode_metadata
    meta = load_episode_metadata(directory)
    from .quality import inspect_episode
    if not inspect_episode(directory, write=False)['data_quality_pass']:
        raise ValueError('episode quality checks failed; replay refused')
    if meta['status'] != 'complete' or meta['outcome'] != 'success':
        raise ValueError('replay requires a completed successful demonstration')
    if bool(meta['simulated']) != bool(cfg['simulated']):
        raise ValueError('simulation/hardware trajectory mismatch')
    if task_key(meta['config']) != task_key(cfg) or meta['config']['arm'] != cfg['arm']:
        raise ValueError('replay task/arm mismatch')
    events = {x['event']: x['monotonic_ns'] for x in meta['events']}
    samples = [r for r in joint_samples(directory, cfg)
               if events['execute_start'] <= r['receive_monotonic_ns'] <= events['task_complete']]
    if len(samples) < 3:
        raise ValueError('insufficient execution samples')
    # Repeated firmware timestamps are not new measurements.
    samples = [r for i, r in enumerate(samples)
               if i == 0 or r['source_timestamp_ns'] != samples[i-1]['source_timestamp_ns']]
    times = np.array([r['receive_monotonic_ns'] for r in samples], dtype=np.int64)
    t = (times - times[0]) / 1e9
    if np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > cfg['quality']['max_gap_seconds']:
        raise ValueError('nonmonotonic timestamps or a gap in execution feedback')
    q = np.array([r['q'] for r in samples])
    limits = np.array(cfg['replay']['limits'], dtype=float)
    if limits.shape != (6, 2) or np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]):
        raise ValueError('trajectory exceeds configured joint limits')
    scale = cfg['replay']['speed_scale'] if speed_scale is None else speed_scale
    if not math.isfinite(scale) or not 0 < scale <= 1:
        raise ValueError('speed scale must be in (0, 1]')
    t = t / scale
    hz = cfg['replay']['hz']
    grid = np.arange(0, t[-1], 1 / hz)
    grid = np.append(grid, t[-1])
    out = np.column_stack([np.interp(grid, t, q[:, j]) for j in range(6)])
    v = np.diff(out, axis=0) / np.diff(grid)[:, None]
    a = np.diff(v, axis=0) / ((np.diff(grid)[1:] + np.diff(grid)[:-1])[:, None] / 2)
    vmax = float(np.abs(v).max())
    amax = float(np.abs(a).max()) if a.size else 0.0
    if vmax > cfg['replay']['max_joint_speed_rad_s']:
        raise ValueError(f'joint speed {vmax:.3f} exceeds limit; lower speed scale')
    if amax > cfg['replay']['max_joint_accel_rad_s2']:
        raise ValueError(f'joint acceleration {amax:.3f} exceeds limit; lower speed scale')
    return {'schema': f'piperx.{task_key(cfg)}.replay.v1', 'source_episode': meta['episode_id'],
            'source': 'measured_joint_positions_retimed', 'simulated': cfg['simulated'],
            'joint_names': cfg['joint_names'], 'time_seconds': grid.tolist(),
            'positions_rad': out.tolist(), 'speed_scale': scale,
            'max_speed_rad_s': vmax, 'max_accel_rad_s2': amax,
            'gripper': 'not commanded; touch tasks require a fixed opening',
            'collision_checked': False, 'hardware_validated': False}
