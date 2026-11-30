"""Causal frame indices and explicitly reconstructed joint action labels."""
import json
from pathlib import Path
import numpy as np
from .core import atomic_json, joint_samples, camera_keys
from .quality import inspect_episode
from .tasks import task_key, profile, history_ranges


def export_episode(directory, hz=10, horizon=4):
    directory = Path(directory)
    if not 1 <= hz <= 100 or not 1 <= horizon <= 100:
        raise ValueError('invalid sample rate/horizon')
    report = inspect_episode(directory)
    if not report['data_quality_pass']:
        raise ValueError('quality checks failed: ' + '; '.join(report['errors']))
    from .annotations import load_episode_metadata
    meta = load_episode_metadata(directory)
    if meta.get('deferred_contact_annotation') and meta['outcome'] != 'success':
        raise ValueError('deferred drag export requires an explicitly reviewed successful demonstration')
    cfg = meta['config']
    rows = joint_samples(directory, cfg)
    times = np.array([r['receive_monotonic_ns'] for r in rows], dtype=np.int64)
    positions = np.array([r['q'] for r in rows], dtype=np.float64)
    gripper = np.array([r.get('gripper_width_m') if r.get('gripper_width_m') is not None else np.nan for r in rows])
    states = np.column_stack([positions, gripper])
    events = {e['event']: e['monotonic_ns'] for e in meta['events']}
    step = round(1e9 / hz)
    query = np.arange(events['execute_start'], events['task_complete'], step, dtype=np.int64)
    current_idx = np.searchsorted(times, query, side='right') - 1
    if np.any(current_idx < 0):
        raise ValueError('missing causal robot observation')
    future = query[:, None] + np.arange(1, horizon+1)[None, :] * step
    target_idx = np.searchsorted(times, future, side='left')
    valid = (target_idx < len(times)) & (future <= events['task_complete'])
    target_idx = np.clip(target_idx, 0, len(times)-1)
    actions = states[target_idx]
    action_valid = valid[:, :, None] & np.isfinite(actions)
    actions = np.where(action_valid, actions, 0.0)
    camera_rows = {key: [] for key in camera_keys(cfg)}
    raw_counts = {key: 0 for key in camera_rows}
    allowed = history_ranges(meta)
    for line in (directory / 'index.jsonl').open():
        row = json.loads(line)
        if row['stream'] in camera_rows:
            key = row['stream']; raw_index = raw_counts[key]; raw_counts[key] += 1
            if allowed is None or any(a <= row['receive_monotonic_ns'] < b for a,b in allowed):
                camera_rows[key].append(dict(row, raw_frame_index=raw_index))
    arrays = {'query_monotonic_ns': query, 'current_joint_and_gripper': states[current_idx],
              'action_joint_position_targets': actions.astype(np.float32),
              'action_valid_mask': action_valid, 'action_loss_mask': np.ones(len(query), dtype=bool)}
    camera_manifest = {}
    for key, frames in camera_rows.items():
        received = np.array([r['receive_monotonic_ns'] for r in frames], dtype=np.int64)
        idx = np.searchsorted(received, query, side='right') - 1
        if np.any(idx < 0):
            raise ValueError(f'{key}: no causal frame')
        age = (query - received[idx]) / 1e9
        if np.any(age > cfg['quality']['stale_seconds']):
            raise ValueError(f'{key}: stale causal frame')
        arrays[key + '_frame_index'] = idx
        arrays[key + '_age_seconds'] = age
        camera_manifest[key] = [{'frame_index': i, 'raw_frame_index': r['raw_frame_index'], 'bag_receive_ros_ns': r['receive_ros_ns'],
                                 'storage_topic': cfg['streams'][key]['topic'], 'storage_type': cfg['streams'][key]['type'],
                                 'source_timestamp_ns': r['source_timestamp_ns'],
                                 'receive_monotonic_ns': r['receive_monotonic_ns']} for i, r in enumerate(frames)]
    output = directory / f'export_{hz:g}hz_h{horizon}'
    output.mkdir(exist_ok=False)
    np.savez_compressed(output / 'samples.npz', **arrays)
    atomic_json(output / 'frames.json', camera_manifest)
    atomic_json(output / 'metadata.json', {
        'schema': f'piperx.{task_key(cfg)}.joint-export.v1', 'episode_id': meta['episode_id'],
        'task': profile(cfg)['name'],
        'simulated': meta['simulated'], 'hz': hz, 'horizon': horizon,
        'capture_mode': meta['mode'], 'execution_source': meta.get('execution_source'),
        'image_storage': meta.get('image_storage',{'codec':'raw'}),
        'annotation_revision': meta.get('annotation_revision'),
        'camera_streams': list(camera_rows),
        'action_semantics': 'absolute future measured joint positions (rad) + gripper width (m)',
        'action_source': 'reconstructed from feedback, not original controller commands',
        'missing_gripper': 'zero-filled action value with false mask; current state uses NaN',
        'compatible_with_mikasa_ee_delta_pose': False,
        'current_observation_alignment': 'last callback received at or before decision; never nearest future frame',
        'history': ('frames.json is filtered to cue history and formal replay only; never use full raw bag history'
                    if allowed is not None else 'all earlier frames remain in raw bag/frames.json; cue prefix must enter memory encoder'),
        'allowed_history_ranges_monotonic_ns': allowed,
        'cue_start_monotonic_ns': events['cue_start'], 'cue_end_monotonic_ns': events['cue_end'],
        'execute_start_monotonic_ns': events['execute_start'],
        'phase_times_monotonic_ns': {key: events[key] for key in profile(cfg)['stages']},
        'target_labels': 'stored in episode.json only; not policy observations',
        'strict_counterfactual_verified': False,
    })
    return output
