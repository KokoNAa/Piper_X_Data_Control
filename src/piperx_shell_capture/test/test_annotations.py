import copy
import json
from pathlib import Path

import pytest

from piperx_shell_capture.annotations import frame_index, frame_reference, load_episode_metadata, save_review
from piperx_shell_capture.core import load_config, replay_plan, sha256
from piperx_shell_capture.export import export_episode
from piperx_shell_capture.quality import inspect_episode, seal
from test_rc3 import make_episode


@pytest.fixture
def pending(tmp_path):
    cfg = load_config(Path(__file__).resolve().parents[1]/'config/rc3_hardware.yaml')
    meta = make_episode(tmp_path, cfg)
    meta.update(status='pending_annotation', outcome='unreviewed', mode='drag',
                deferred_contact_annotation=True, group_id=tmp_path.name, layout_id=tmp_path.name, repeat=1)
    meta['events'] = [e for e in meta['events'] if e['event'] not in ('first_contact', 'task_complete')]
    (tmp_path/'episode.json').write_text(json.dumps(meta)); seal(tmp_path)
    rows = frame_index(tmp_path)['fixed_rgb']
    choose = lambda t: frame_reference(next(r for r in rows if r['receive_monotonic_ns'] >= t))
    review = dict(annotator='tester', outcome='success', touched_target='red',
                  both_views_reviewed=True, contact_and_hold_visible=True, no_other_contact=True,
                  frames={'first_contact': choose(5_500_000_000), 'task_complete': choose(6_500_000_000)})
    return tmp_path, review, cfg


def test_pending_blocked_then_overlay_exports_without_rewriting_sources(pending):
    path, review, cfg = pending
    hashes = {name: sha256(path/name) for name in ('episode.json', 'index.jsonl', 'checksums.json')}
    report = inspect_episode(path)
    assert report['annotation_pending'] and not report['training_candidate']
    with pytest.raises(ValueError, match='quality checks failed'): export_episode(path)
    with pytest.raises(ValueError, match='quality checks failed'): replay_plan(path, cfg)
    report = save_review(path, review)
    assert report['data_quality_pass'] and report['training_candidate'] and not report['annotation_pending']
    effective = load_episode_metadata(path)
    raw = json.loads((path/'episode.json').read_text())
    assert raw['status']=='pending_annotation' and effective['status']=='complete'
    assert effective['events'][:6] == raw['events'][:6]
    assert {name: sha256(path/name) for name in hashes} == hashes
    assert json.loads((export_episode(path)/'metadata.json').read_text())['annotation_revision'] == report['annotation_revision']


@pytest.mark.parametrize('kind', ['early','short_hold','wrong_frame','wrong_target','not_reviewed'])
def test_invalid_labels_are_rejected(pending, kind):
    path, review, _ = pending
    rows = frame_index(path)['fixed_rgb']
    if kind=='early': review['frames']['first_contact']=frame_reference(rows[0])
    if kind=='short_hold': review['frames']['task_complete']=copy.deepcopy(review['frames']['first_contact'])
    if kind=='wrong_frame': review['frames']['first_contact']['receive_ros_ns']+=1
    if kind=='wrong_target': review['touched_target']='blue'
    if kind=='not_reviewed': review['contact_and_hold_visible']=False
    with pytest.raises(ValueError): save_review(path, review)
    assert not (path/'annotations/active.json').exists()


def test_review_is_versioned_and_uncertain_never_training_candidate(pending):
    path, review, _ = pending
    first=save_review(path,review)['annotation_revision']
    review.update(outcome='uncertain', frames={}, touched_target=None)
    second=save_review(path,review)
    assert second['annotation_revision'] != first and (path/'annotations'/first).exists()
    assert not second['training_candidate']
    with pytest.raises(ValueError): export_episode(path)


def test_modified_source_invalidates_annotation(pending):
    path, review, _ = pending
    save_review(path,review)
    with (path/'index.jsonl').open('a') as f: f.write('\n')
    with pytest.raises(ValueError,match='immutable source'): load_episode_metadata(path)


def test_aborted_recording_cannot_be_upgraded_to_success(pending):
    path, review, _ = pending
    meta=json.loads((path/'episode.json').read_text());meta.update(status='aborted',outcome='aborted')
    (path/'episode.json').write_text(json.dumps(meta));seal(path)
    with pytest.raises(ValueError,match='pending deferred'): save_review(path,review)


def staged_pending(pending):
    path, review, cfg = pending
    meta = json.loads((path/'episode.json').read_text())
    from piperx_shell_capture.tasks import profile, capture_mode_metadata
    meta['config']['workflow']='rc3_teach_then_replay'
    meta.update(mode='native_replay', history_policy='exclude_teaching_and_cleanup',
                ready_max_joint_drift_rad=0, **capture_mode_metadata('native_replay'))
    times=[1.,2.6,2.7,3.8,3.9,4.2,5.1,6.0]
    meta['events']=[{'event':name,'monotonic_ns':int(t*1e9)} for name,t in
                    zip(profile(meta['config'])['stages'][:-2],times)]+[{'event':'episode_end','monotonic_ns':7_300_000_000}]
    (path/'episode.json').write_text(json.dumps(meta))
    rows=[]
    for line in (path/'index.jsonl').read_text().splitlines():
        row=json.loads(line)
        if row['stream']=='joints' and 3_900_000_000 <= row['receive_monotonic_ns'] < 4_200_000_000:
            row['q'][0]+=.4
        rows.append(row)
    (path/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows));seal(path)
    frames=frame_index(path)['fixed_rgb']
    select=lambda t:frame_reference(next(r for r in frames if r['receive_monotonic_ns']>=t))
    review['frames']={'first_contact':select(6_100_000_000),'task_complete':select(6_800_000_000)}
    return path,review,meta


def test_staged_export_keeps_cue_and_replay_but_excludes_all_preparation(pending):
    import numpy as np
    path, review, meta = staged_pending(pending)
    assert save_review(path,review)['data_quality_pass']
    out=export_episode(path)
    frames=json.loads((out/'frames.json').read_text())
    for view, rows in frames.items():
        assert any(r['receive_monotonic_ns']<2_600_000_000 for r in rows)
        assert any(r['receive_monotonic_ns']>=6_000_000_000 for r in rows)
        assert not any(3_900_000_000 <= r['receive_monotonic_ns'] < 5_100_000_000 for r in rows)
        assert all(1_000_000_000 <= r['receive_monotonic_ns'] <= review['frames']['task_complete']['receive_monotonic_ns'] for r in rows)
        assert any(r['raw_frame_index']!=r['frame_index'] for r in rows)
    samples=np.load(out/'samples.npz')
    assert np.all(samples['query_monotonic_ns']>=6_000_000_000)
    values=samples['action_joint_position_targets'][:,:,0]
    assert np.allclose(values[samples['action_valid_mask'][:,:,0]],-.5)  # exclude prep and padded targets
    assert len(json.loads((out/'metadata.json').read_text())['allowed_history_ranges_monotonic_ns'])==2


def test_staged_annotations_cannot_label_the_teaching_pass(pending):
    path,review,_=staged_pending(pending)
    frames=frame_index(path)['fixed_rgb']
    review['frames']['first_contact']=frame_reference(next(r for r in frames if r['receive_monotonic_ns']>=4_000_000_000))
    with pytest.raises(ValueError,match='execution interval'):save_review(path,review)


def test_staged_ready_drift_and_history_policy_must_pass(pending):
    path,review,meta=staged_pending(pending)
    meta['ready_max_joint_drift_rad']=.2
    (path/'episode.json').write_text(json.dumps(meta));seal(path)
    report=save_review(path,review)
    assert not report['training_candidate'] and any('execute_ready' in e for e in report['errors'])


def test_prestart_callback_does_not_create_false_episode_gap(pending):
    path, review, _ = pending
    rows=[json.loads(line) for line in (path/'index.jsonl').read_text().splitlines()]
    prior=copy.deepcopy(next(r for r in rows if r['stream']=='joints'))
    prior.update(receive_monotonic_ns=500_000_000,receive_ros_ns=500_000_000,source_timestamp_ns=500_000_000)
    (path/'index.jsonl').write_text(json.dumps(prior)+'\n'+''.join(json.dumps(r)+'\n' for r in rows));seal(path)
    report=save_review(path,review)
    assert report['data_quality_pass']
    assert report['streams']['joints']['messages_outside_episode']==1
    assert report['streams']['joints']['max_receive_gap_s']<.25


def test_real_in_episode_joint_gap_still_rejected(pending):
    path,review,_=pending
    rows=[json.loads(line) for line in (path/'index.jsonl').read_text().splitlines()]
    rows=[r for r in rows if not (r['stream']=='joints' and 5_600_000_000<=r['receive_monotonic_ns']<6_000_000_000)]
    (path/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows));seal(path)
    report=save_review(path,review)
    assert not report['training_candidate'] and any('joints: gap' in e for e in report['errors'])
