"""Auditable offline labels. Original episode, timestamps and bags are immutable."""
import copy
import fcntl
import json
from pathlib import Path
import re
import time
import uuid

from .core import atomic_json, camera_keys, sha256
from .tasks import profile


def frame_index(directory, meta=None):
    directory = Path(directory)
    meta = meta or json.loads((directory/'episode.json').read_text())
    frames = {key: [] for key in camera_keys(meta['config'])}
    for line in (directory/'index.jsonl').open():
        row = json.loads(line)
        if row['stream'] in frames:
            key = row['stream']
            frames[key].append(dict(row, frame_index=len(frames[key])))
    return frames


def frame_reference(row):
    return {key: row[key] for key in ('stream', 'frame_index', 'receive_monotonic_ns',
                                    'receive_ros_ns', 'source_timestamp_ns')}


def validate_review(base, review, frames):
    from .tasks import staged_replay
    if (not base.get('deferred_contact_annotation') or not (base.get('mode') == 'drag' or
            (base.get('mode') == 'native_replay' and staged_replay(base['config']))) or
            base.get('status') != 'pending_annotation' or base.get('fatal')):
        raise ValueError('Only a closed, pending deferred drag or staged-replay recording can be annotated')
    expected = list(profile(base['config'])['stages'][:-2])
    events = {e['event']: e['monotonic_ns'] for e in base['events']}
    if [e['event'] for e in base['events'] if e['event'] in expected] != expected or 'episode_end' not in events:
        raise ValueError('Recording must include the complete prefix and execute_start before done')
    outcome = review.get('outcome')
    if outcome not in ('success', 'failure', 'uncertain'):
        raise ValueError('Choose an explicit outcome')
    if not isinstance(review.get('annotator'), str) or not review['annotator'].strip():
        raise ValueError('Annotator is required')
    labels = review.get('frames', {})
    if set(labels) - {'first_contact', 'task_complete'}:
        raise ValueError('Only contact and completion may be annotated offline')
    for label, ref in labels.items():
        if not isinstance(ref.get('frame_index'), int) or ref['frame_index'] < 0:
            raise ValueError('Invalid frame index')
        view = frames.get(ref.get('stream'), [])
        if ref['frame_index'] >= len(view) or frame_reference(view[ref['frame_index']]) != ref:
            raise ValueError('Annotation must refer to an exact recorded camera frame')
        if not events['execute_start'] < ref['receive_monotonic_ns'] < events['episode_end']:
            raise ValueError(f'{label}: choose a frame inside the recorded execution interval')
    if labels and set(labels) != {'first_contact', 'task_complete'}:
        raise ValueError('Select both contact and completion, or neither for failure/uncertain')
    if len(labels) == 2:
        delta = labels['task_complete']['receive_monotonic_ns'] - labels['first_contact']['receive_monotonic_ns']
        if delta < base['config']['quality']['min_hold_seconds'] * 1e9:
            raise ValueError('Completion must follow contact by the configured minimum hold time')
    if outcome == 'success':
        if len(labels) != 2 or review.get('touched_target') != base['target']:
            raise ValueError('Success requires both timestamps and the actual correct target')
        if not all(review.get(k) is True for k in ('both_views_reviewed', 'contact_and_hold_visible', 'no_other_contact')):
            raise ValueError('Success requires visual confirmation of contact, hold and no other contact')


def base_fingerprints(directory):
    return {name: sha256(Path(directory)/name) for name in ('episode.json', 'index.jsonl', 'checksums.json')}


def apply_review(base, review):
    meta = copy.deepcopy(base)
    rows = [e for e in meta['events'] if e['event'] != 'episode_end']
    for label in ('first_contact', 'task_complete'):
        if label in review['frames']:
            ref = review['frames'][label]
            rows.append({'event': label, 'monotonic_ns': ref['receive_monotonic_ns'],
                         'ros_time_ns': ref['receive_ros_ns'], 'frame_reference': ref,
                         'annotation_source': 'offline_operator_visual_review',
                         'annotation_recorded_wall_time_ns': review['created_wall_time_ns']})
    rows.extend(e for e in meta['events'] if e['event'] == 'episode_end')
    meta.update(events=rows, status='complete', outcome=review['outcome'],
                touched_target=review.get('touched_target'),
                non_target_contacts=0 if review.get('no_other_contact') else None,
                annotation_source='offline_operator_visual_review', annotation_revision=review['revision'],
                offline_review=review)
    return meta


def load_episode_metadata(directory):
    directory = Path(directory)
    base = json.loads((directory/'episode.json').read_text())
    pointer = directory/'annotations/active.json'
    if not pointer.exists():
        return base
    active = json.loads(pointer.read_text())
    revision = active.get('revision', '')
    if not re.fullmatch(r'[0-9]+_[a-f0-9]{8}\.json', revision):
        raise ValueError('Invalid annotation revision filename')
    path = directory/'annotations'/revision
    if sha256(path) != active.get('sha256'):
        raise ValueError('Annotation checksum mismatch')
    review = json.loads(path.read_text())
    if (review.get('schema') != 'piperx.rc3.annotation.v1' or review.get('revision') != revision or
            review.get('episode_id') != base['episode_id'] or review.get('base_sha256') != base_fingerprints(directory)):
        raise ValueError('Annotation does not match the immutable source recording')
    validate_review(base, review, frame_index(directory, base))
    return apply_review(base, review)


def save_review(directory, review):
    directory = Path(directory)
    with (directory.parent/'.capture.lock').open('a') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('A recorder or another reviewer is writing this dataset; try after it finishes') from exc
        base = json.loads((directory/'episode.json').read_text())
        validate_review(base, review, frame_index(directory, base))
        # Same guards used when beginning recordings, including duplicate success.
        if review['outcome'] == 'success':
            for path in directory.parent.glob('*/episode.json'):
                if path.parent.resolve() == directory.resolve():
                    continue
                raw = json.loads(path.read_text())
                if (raw.get('group_id'), raw.get('target'), raw.get('repeat')) == (
                        base.get('group_id'), base.get('target'), base.get('repeat')):
                    old = load_episode_metadata(path.parent)
                    if old.get('outcome') == 'success':
                        raise ValueError('A successful group/target/repeat already exists')
        annotation_dir = directory/'annotations'
        annotation_dir.mkdir(exist_ok=True)
        revision = f'{time.time_ns()}_{uuid.uuid4().hex[:8]}.json'
        saved = dict(review, schema='piperx.rc3.annotation.v1', revision=revision,
                     episode_id=base['episode_id'], created_wall_time_ns=time.time_ns(),
                     base_sha256=base_fingerprints(directory))
        path = annotation_dir/revision
        atomic_json(path, saved)
        atomic_json(annotation_dir/'active.json', {'revision': revision, 'sha256': sha256(path)})
        from .quality import inspect_episode
        return inspect_episode(directory)
