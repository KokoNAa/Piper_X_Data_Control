"""Export PEA demonstration labels from feedback, without changing the source recording."""
import json
from pathlib import Path

import numpy as np

from .core import sha256
from .pea import exclusive_json
from .pea_tasks import LEFT,record_task,PROFILES,check_success_evidence


def export_demonstration(directory, hz=10, horizon=16):
    directory = Path(directory).expanduser().resolve()
    meta = json.loads((directory / 'episode.json').read_text())
    if (meta.get('schema') != 'piperx.pea.episode.v1' or meta.get('simulated') is not False or
            meta.get('purpose') != 'demonstration' or meta.get('condition') != 'nominal' or
            meta.get('status') != 'complete' or meta.get('outcome') != 'success'):
        raise ValueError('only successful nominal hardware PEA demonstrations can be exported for training')
    selected_task=record_task(meta)
    check_success_evidence(meta,meta.get('success_evidence'))
    if meta.get('instruction',PROFILES[selected_task]['instruction'])!=PROFILES[selected_task]['instruction']:
        raise ValueError('recorded task instruction mismatch')
    if not 1 <= hz <= 30 or type(horizon) is not int or not 1 <= horizon <= 100:
        raise ValueError('invalid export rate/horizon')
    checks = json.loads((directory / 'checksums.json').read_text())
    if not checks or 'episode.json' not in checks or 'index.jsonl' not in checks:
        raise ValueError('recording checksum manifest is incomplete')
    for name, expected in checks.items():
        path = (directory / name).resolve()
        if directory not in path.parents or sha256(path) != expected:
            raise ValueError('recording checksum failed: ' + name)
    times = {e['event']: e['monotonic_ns'] for e in meta['events']}
    start, end = times['execute_start'], times['task_complete']
    rows = [json.loads(s) for s in (directory / 'index.jsonl').read_text().splitlines()]
    joints = [r for r in rows if r['stream'] == 'joints' and not r.get('error')]
    ts = np.array([r['receive_monotonic_ns'] for r in joints], dtype=np.int64)
    if len(ts) < 3 or np.any(np.diff(ts) <= 0):
        raise ValueError('missing or nonmonotonic joint feedback')
    states = np.array([r['q'] + [r['gripper_width_m']] for r in joints], dtype=float)
    query = np.arange(start, end, int(1e9 / hz), dtype=np.int64)
    current = np.searchsorted(ts, query, side='right') - 1
    if len(query) == 0 or np.any(current < 0) or np.any(query - ts[current] > 250_000_000):
        raise ValueError('stale current state at query time')
    future = query[:, None] + (np.arange(1, horizon + 1) * int(1e9 / hz))[None, :]
    target = np.searchsorted(ts, future, side='left')
    valid = (target < len(ts)) & (future <= end)
    target = np.clip(target, 0, len(ts) - 1)
    valid &= np.abs(ts[target] - future) <= 250_000_000
    actions = states[target]
    mask = valid[:, :, None] & np.isfinite(actions)
    frames = {}
    for key in ('fixed_rgb', 'right_rgb'):
        images = [r for r in rows if r['stream'] == key and not r.get('error')]
        it = np.array([r['receive_monotonic_ns'] for r in images], dtype=np.int64)
        chosen = np.searchsorted(it, query, side='right') - 1
        if len(it) == 0 or np.any(chosen < 0) or np.any(query - it[chosen] > 250_000_000):
            raise ValueError('missing/stale camera at query time: ' + key)
        frames[key] = [images[i] for i in chosen]
    output = directory / f'pea_export_{hz}hz_h{horizon}'
    output.mkdir(exist_ok=False)
    np.savez_compressed(output / 'samples.npz', query_monotonic_ns=query,
                        current_joint_and_gripper=states[current].astype(np.float32),
                        action_joint_position_targets=np.where(mask, actions, 0).astype(np.float32),
                        action_valid_mask=mask)
    exclusive_json(output / 'frames.json', frames)
    exclusive_json(output / 'metadata.json', dict(schema='piperx.pea.joint-export.v1',
                   source_episode=meta['episode_id'], source_manifest_sha256=sha256(directory / 'checksums.json'),
                   simulated=False, sample_hz=hz, horizon=horizon,
                   task_id=selected_task,instruction=PROFILES[selected_task]['instruction'],
                   success_protocol=meta.get('success_protocol','left_target_region_v1' if selected_task==LEFT else 'stack_v1'),
                   success_definition=meta.get('success_definition',PROFILES[selected_task]['success_definition']),
                   annotation_only_fields=['success_evidence']+(['placement_region','placement_reference'] if meta.get('placement_region') else []),
                   action_semantics='absolute future measured joint positions (rad) + gripper width (m)',
                   action_source='reconstructed from measured feedback, not original controller commands',
                   history='only execution queries; preparation/probe frames are not training observations',
                   compatible_with_pea_cartesian_delta=False))
    return output
