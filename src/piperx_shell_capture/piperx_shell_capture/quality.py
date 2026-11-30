"""Offline quality checks: no auto-generated task-success claims."""
import json
from pathlib import Path
import numpy as np

from .core import STAGES, atomic_json, sha256, camera_keys
from .tasks import profile, task_key, timing_rules, episode_annotations, staged_replay


def inspect_episode(directory, write=True):
    directory = Path(directory)
    from .annotations import load_episode_metadata
    meta = load_episode_metadata(directory)
    cfg = meta['config']
    groups = {key: [] for key in cfg['streams']}
    start = meta['start_monotonic_ns']
    end = meta['events'][-1]['monotonic_ns']
    outside = {key: 0 for key in cfg['streams']}
    for line in (directory / 'index.jsonl').open():
        row = json.loads(line)
        # A callback may have captured its receipt time before begin(), then
        # waited on the writer lock. Such a raw row is outside this episode;
        # it must not create a spurious start-to-first-message gap.
        if start <= row['receive_monotonic_ns'] <= end:
            groups[row['stream']].append(row)
        else:
            outside[row['stream']] += 1
    errors, warnings, summaries = [], [], {}
    pending = meta['status'] == 'pending_annotation'
    if pending:
        errors.append('contact/completion annotation pending; export is blocked')
    expected = profile(cfg)['stages']
    stages = [e['event'] for e in meta['events'] if e['event'] in expected]
    if stages != list(expected):
        errors.append('incomplete protocol events')
    if meta['status'] != 'complete' or meta.get('fatal'):
        errors.append('episode aborted/incomplete or write failed')
    if meta['outcome'] != 'success':
        warnings.append('not a successful demonstration; retain separately')
    if meta.get('calibration') is None:
        warnings.append('camera extrinsics/TCP calibration not attached')
    if meta['mode'] == 'drag':
        warnings.append('operator hand visibility requires manual review')
    if meta['mode'] == 'replay' and not groups.get('command'):
        errors.append('replay capture contains no command messages')
    if meta['mode'] == 'native_replay':
        if meta.get('execution_source') != 'robot_teach_button_replay' or meta.get('action_provenance') != 'measured_trajectory':
            errors.append('native replay provenance must identify button playback and measured trajectory')
        if groups.get('command'):
            errors.append('native replay capture also contains external commands; execution source is ambiguous')
        warnings.append('native replay: verify initial pause, clear scene and actual contact in both camera views')
    if any(outside.values()):
        warnings.append('raw callbacks outside episode bounds excluded from episode quality statistics')
    events = {e['event']: e['monotonic_ns'] for e in meta['events']}
    protocol_times = [e['monotonic_ns'] for e in meta['events'] if e['event'] in expected]
    if any(b <= a for a, b in zip(protocol_times, protocol_times[1:])):
        errors.append('protocol event time must increase')
    for stop, begin, threshold in timing_rules(cfg):
        if stop in events and begin in events and (events[stop]-events[begin])/1e9 < cfg['quality'][threshold]:
            errors.append(f'{stop}: minimum duration not met')
    if task_key(cfg) == 'rc3':
        from types import SimpleNamespace
        try:
            annotation = episode_annotations(cfg, SimpleNamespace(target=meta.get('target'),
                layout_colors=meta.get('layout_colors_left_to_right')))
            if any(meta.get(k) != annotation[k] for k in ('target_color', 'target_position')):
                errors.append('RC3 target color/position annotation mismatch')
            if meta.get('task') != profile(cfg)['name'] or meta.get('schema') != 'piperx.rc3.episode.v1':
                errors.append('RC3 task/schema mismatch')
            if meta.get('instruction') != profile(cfg)['instruction']:
                errors.append('RC3 instruction mismatch')
            if meta['outcome'] == 'success' and (meta.get('touched_target') != meta['target'] or meta.get('non_target_contacts') != 0):
                errors.append('RC3 success annotation contradicts target/contact record')
        except (ValueError, TypeError):
            errors.append('invalid RC3 layout/target annotation')
    for key, spec in cfg['streams'].items():
        rows = groups[key]
        stamps = [r['source_timestamp_ns'] for r in rows if r['source_timestamp_ns'] is not None]
        recv = np.array([r['receive_monotonic_ns'] for r in rows], dtype=np.int64)
        unique = len(set(stamps))
        hz = max(0, unique - 1) / max((recv[-1] - recv[0]) / 1e9, 1e-9) if len(recv) > 1 else 0
        gap = float(np.max(np.diff(np.r_[start, recv, end])) / 1e9) if len(recv) else None
        info = {'messages': len(rows), 'messages_outside_episode': outside[key],
                'unique_source_stamps': unique, 'effective_hz': hz,
                'max_receive_gap_s': gap, 'duplicate_stamps': len(stamps) - unique,
                'source_regressions': sum(b < a for a, b in zip(stamps, stamps[1:])),
                'invalid_messages': sum(bool(r.get('error')) for r in rows)}
        encoded=[r for r in rows if r.get('storage_codec')=='jpeg']
        if encoded:
            info.update(jpeg_quality=meta.get('image_storage',{}).get('jpeg_quality'),
                        jpeg_encode_ms_p95=float(np.percentile([r['jpeg_encode_ms'] for r in encoded],95)),
                        stored_image_bytes=sum(r['payload_bytes'] for r in encoded),
                        uncompressed_image_bytes=sum(r['uncompressed_payload_bytes'] for r in encoded))
        summaries[key] = info
        if not spec['required']:
            continue
        if not rows:
            errors.append(f'{key}: no messages')
            continue
        if info['invalid_messages'] or info['source_regressions'] or not stamps or min(stamps) <= 0:
            errors.append(f'{key}: invalid message/timestamp')
        if hz < spec['min_hz']:
            errors.append(f'{key}: effective rate {hz:.1f} below {spec["min_hz"]}')
        if gap > cfg['quality']['max_gap_seconds']:
            errors.append(f'{key}: gap {gap:.3f} s')
        if len(stamps) and info['duplicate_stamps'] / len(stamps) > 0.2:
            errors.append(f'{key}: excessive repeated source timestamps')
        # All decision stages must actually be covered, not just the overall recording.
        for a, b in [('cue_start', 'cue_end'), ('execute_start', 'task_complete')]:
            if a in events and b in events and not any(events[a] <= r['receive_monotonic_ns'] <= events[b] for r in rows):
                errors.append(f'{key}: no data during {a}..{b}')
    if meta.get('prefix_max_joint_drift_rad', float('inf')) > cfg['quality']['prefix_joint_drift_rad']:
        errors.append('prefix robot drift exceeds threshold or was not measured')
    if staged_replay(cfg):
        if meta.get('ready_max_joint_drift_rad', float('inf')) > cfg['quality']['prefix_joint_drift_rad']:
            errors.append('robot drift after execute_ready exceeds threshold or was not measured')
        if meta.get('history_policy') != 'exclude_teaching_and_cleanup':
            errors.append('staged replay must exclude teaching from policy history')
        warnings.append('teaching preparation is present in raw bag; use the filtered export history only')
    # Nearest timestamp comparisons are a diagnostic ONLY, not a training join.
    # Training inputs must use received-before-decision frames (see export).
    skew = {}
    ref = np.array([r['source_timestamp_ns'] for r in groups['fixed_rgb'] if r['source_timestamp_ns']], dtype=np.int64)
    for key in (k for k in camera_keys(cfg) if k != 'fixed_rgb'):
        other = np.array([r['source_timestamp_ns'] for r in groups[key] if r['source_timestamp_ns']], dtype=np.int64)
        if len(ref) and len(other):
            other.sort()
            i = np.searchsorted(other, ref)
            distances = np.minimum(np.abs(ref - other[np.clip(i, 0, len(other)-1)]),
                                   np.abs(ref - other[np.clip(i-1, 0, len(other)-1)])) / 1e9
            skew[key] = {'p95_s': float(np.percentile(distances, 95)), 'max_s': float(distances.max())}
            if skew[key]['p95_s'] > cfg['quality']['max_camera_skew_seconds']:
                errors.append(f'{key}: camera source timestamp skew exceeds threshold')
    report = {'schema': f'piperx.{task_key(cfg)}.quality.v1', 'episode_id': meta['episode_id'],
              'simulated': meta['simulated'], 'errors': errors, 'warnings': warnings,
              'streams': summaries, 'camera_skew': skew, 'data_quality_pass': not errors,
              'task_success': meta['outcome'], 'task_success_source': 'operator annotation, not automatic inference',
              'training_candidate': not errors and meta['outcome'] == 'success' and not meta['simulated'],
              'requires_manual_visual_review': True, 'strict_counterfactual_verified': False}
    report['annotation_pending'] = pending
    report['annotation_revision'] = meta.get('annotation_revision')
    report['quality_checker_sha256'] = sha256(Path(__file__))
    if write:
        atomic_json(directory / 'quality.json', report)
    return report


def seal(directory):
    directory = Path(directory)
    hashes = {str(p.relative_to(directory)): sha256(p) for p in sorted(directory.rglob('*'))
              if p.is_file() and p.name not in ('checksums.json', 'quality.json') and not p.name.endswith('.tmp')}
    atomic_json(directory / 'checksums.json', hashes)
    return hashes
