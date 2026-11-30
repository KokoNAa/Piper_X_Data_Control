import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from piperx_shell_capture.cli import generate_plan, parser, resolve_plan, rc3_main
from piperx_shell_capture.core import Protocol, load_config, replay_plan
from piperx_shell_capture.export import export_episode
from piperx_shell_capture.quality import inspect_episode
from piperx_shell_capture.tasks import PROFILES, episode_annotations, check_existing_episode, event_topic, capture_mode_metadata
from test_core import fixture_episode

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def rc3():
    return load_config(ROOT/'config/rc3_hardware.yaml')


def args(target='red', colors=('red', 'green', 'blue'), **kwargs):
    return SimpleNamespace(target=target, layout_colors=list(colors), layout='layout01',
                           group='group01', split=kwargs.get('split', 'train'), repeat=1)


def test_rc3_plan_complete_groups_and_split(tmp_path):
    path = tmp_path/'plan.jsonl'
    p = parser('rc3').parse_args(['plan', str(path), '--split', 'train', '--development-layouts', '2'])
    assert generate_plan(p)['trajectories'] == 48
    rows = [json.loads(s) for s in path.read_text().splitlines()]
    assert sum(r['split'] == 'train' for r in rows) == 42
    assert sum(r['split'] == 'development' for r in rows) == 6
    assert [r['trial'] for r in rows] == list(range(1, 49))
    maps = []
    for i in range(0, 48, 3):
        group = rows[i:i+3]
        assert {r['target'] for r in group} == {'red', 'green', 'blue'}
        assert len({r['group_id'] for r in group}) == len({r['split'] for r in group}) == 1
        mapping = group[0]['layout_colors_left_to_right']
        maps.append(mapping)
        for row in group:
            assert row['layout_colors_left_to_right'] == mapping
            assert mapping[['left','center','right'].index(row['target_position'])] == row['target']
    assert len({tuple(m) for m in maps}) == 6
    for position in range(3):
        counts = [sum(m[position] == c for m in maps) for c in ('red','green','blue')]
        assert max(counts)-min(counts) <= 2
    with pytest.raises(FileExistsError):
        generate_plan(p)


def test_plan_resolution_task_and_index(tmp_path, rc3):
    path = tmp_path/'plan.jsonl'
    generate_plan(parser('rc3').parse_args(['plan', str(path)]))
    p = parser('rc3').parse_args(['record-plan', str(path), '--trial', '1'])
    result = resolve_plan(rc3, p)
    assert result.plan_provenance['trial'] == 1
    assert len(result.plan_provenance['sha256']) == 64
    assert episode_annotations(rc3, result)['target_color'] == result.target
    p.trial = 0
    with pytest.raises(ValueError, match='trial'):
        resolve_plan(rc3, p)
    p.trial = 1
    with pytest.raises(ValueError, match='task'):
        resolve_plan(load_config(ROOT/'config/hardware.yaml'), p)


@pytest.mark.parametrize('colors', [('red','red','blue'), ('red','yellow','blue'), None])
def test_invalid_mapping_rejected(rc3, colors):
    a = args(); a.layout_colors = colors
    with pytest.raises(ValueError):
        episode_annotations(rc3, a)


def test_same_layout_mapping_and_split_guard(rc3):
    a = args()
    ann = episode_annotations(rc3, a)
    old = dict(task=PROFILES['rc3']['name'], simulated=False, layout_id=a.layout, group_id=a.group,
               split='train', target='green', repeat=1, outcome='success', **ann)
    check_existing_episode(old, rc3, a, ann)
    b = args(colors=('blue','green','red'))
    with pytest.raises(ValueError, match='mapping'):
        check_existing_episode(old, rc3, b, episode_annotations(rc3, b))
    with pytest.raises(ValueError, match='split'):
        check_existing_episode(old, rc3, args(split='test'), ann)
    old['target'] = 'red'
    with pytest.raises(ValueError, match='already exists'):
        check_existing_episode(old, rc3, a, ann)


def test_blank_interval_and_no_shell_stage(rc3):
    p = Protocol(rc3['quality'], 'rc3')
    p.mark('cue_start', 1_000_000_000)
    p.mark('cue_end', 3_000_000_000)
    p.mark('cue_removed', 3_100_000_000)
    with pytest.raises(ValueError):
        p.mark('occlusion_complete', 4_200_000_000)
    with pytest.raises(ValueError, match='wait'):
        p.mark('choices_ready', 3_200_000_000)
    p.mark('choices_ready', 4_200_000_000)
    assert p.next_stage == 'scene_clear'
    assert event_topic(rc3) == '/rc3_capture/events'


def make_episode(tmp_path, rc3):
    meta, rows = fixture_episode(tmp_path, rc3)
    times = [1., 2.6, 2.7, 3.8, 3.9, 4.8, 6.1, 6.7]
    meta.update(schema='piperx.rc3.episode.v1', task=PROFILES['rc3']['name'], target='red',
                instruction=rc3['instruction'], touched_target='red', non_target_contacts=0,
                events=[{'event': e, 'monotonic_ns': int(t*1e9)}
                        for e,t in zip(PROFILES['rc3']['stages'], times)] +
                       [{'event':'episode_end', 'monotonic_ns':7_300_000_000}],
                **episode_annotations(rc3, args()))
    (tmp_path/'episode.json').write_text(json.dumps(meta))
    return meta


def test_rc3_export_full_prefix_no_label_leakage(tmp_path, rc3):
    make_episode(tmp_path, rc3)
    report = inspect_episode(tmp_path)
    assert report['data_quality_pass'] and report['training_candidate']
    out = export_episode(tmp_path)
    arrays = np.load(out/'samples.npz')
    frames = json.loads((out/'frames.json').read_text())
    exported = json.loads((out/'metadata.json').read_text())
    assert set(frames) == {'fixed_rgb', 'right_rgb'}
    assert exported['camera_streams'] == ['fixed_rgb', 'right_rgb']
    assert 'left_rgb_frame_index' not in arrays
    assert exported['schema'] == 'piperx.rc3.joint-export.v1'
    assert not exported['strict_counterfactual_verified']
    for field in ('target','target_color','target_position','layout_colors_left_to_right'):
        assert field not in arrays and field not in exported
    assert frames['fixed_rgb'][0]['receive_monotonic_ns'] < exported['cue_start_monotonic_ns']
    for name, camera in frames.items():
        assert all(camera[i]['receive_monotonic_ns'] <= t
                   for i,t in zip(arrays[name+'_frame_index'], arrays['query_monotonic_ns']))
    assert replay_plan(tmp_path, rc3)['schema'] == 'piperx.rc3.replay.v1'


def test_native_replay_without_external_commands_exports_measured_actions(tmp_path, rc3):
    meta = make_episode(tmp_path, rc3)
    meta.update(mode='native_replay', **capture_mode_metadata('native_replay'))
    (tmp_path/'episode.json').write_text(json.dumps(meta))
    report = inspect_episode(tmp_path)
    assert report['data_quality_pass'] and report['training_candidate']
    out = export_episode(tmp_path)
    exported = json.loads((out/'metadata.json').read_text())
    assert exported['execution_source'] == 'robot_teach_button_replay'
    assert exported['action_source'] == 'reconstructed from feedback, not original controller commands'
    assert np.load(out/'samples.npz')['action_valid_mask'].any()
    # The native mode must not weaken the existing computer-replay requirement.
    meta.update(mode='replay', **capture_mode_metadata('replay'))
    (tmp_path/'episode.json').write_text(json.dumps(meta))
    assert 'replay capture contains no command messages' in inspect_episode(tmp_path)['errors']


def test_native_replay_rejects_mixed_control_sources(tmp_path, rc3):
    meta = make_episode(tmp_path, rc3)
    meta.update(mode='native_replay', **capture_mode_metadata('native_replay'))
    (tmp_path/'episode.json').write_text(json.dumps(meta))
    index = tmp_path/'index.jsonl'
    joint = next(json.loads(line) for line in index.read_text().splitlines()
                 if json.loads(line)['stream'] == 'joints')
    joint['stream'] = 'command'
    with index.open('a') as f:
        f.write(json.dumps(joint)+'\n')
    assert any('execution source is ambiguous' in e for e in inspect_episode(tmp_path)['errors'])


@pytest.mark.parametrize('missing', ['fixed_rgb', 'right_rgb'])
def test_two_camera_rc3_still_requires_both_views(tmp_path, rc3, missing):
    make_episode(tmp_path, rc3)
    index = tmp_path/'index.jsonl'
    rows = [json.loads(line) for line in index.read_text().splitlines()]
    index.write_text(''.join(json.dumps(row)+'\n' for row in rows if row['stream'] != missing))
    assert not inspect_episode(tmp_path)['data_quality_pass']
    with pytest.raises(ValueError, match='quality checks failed'):
        export_episode(tmp_path)


def test_old_three_camera_rc3_export_remains_supported(tmp_path, rc3):
    rc3['streams']['left_rgb'] = dict(rc3['streams']['right_rgb'], topic='/camera_left/color/image_raw')
    make_episode(tmp_path, rc3)
    assert inspect_episode(tmp_path)['data_quality_pass']
    output = export_episode(tmp_path)
    assert set(json.loads((output/'frames.json').read_text())) == {'fixed_rgb','left_rgb','right_rgb'}


@pytest.mark.parametrize('corruption', ['target', 'timing', 'instruction', 'stages'])
def test_bad_rc3_metadata_refused(tmp_path, rc3, corruption):
    meta = make_episode(tmp_path, rc3)
    if corruption == 'target': meta['target_position'] = 'right'
    if corruption == 'instruction': meta['instruction'] = '触碰红色方块'
    if corruption == 'timing': meta['events'][3]['monotonic_ns'] = 2_800_000_000
    if corruption == 'stages': meta['events'][2]['event'] = 'occlusion_complete'
    (tmp_path/'episode.json').write_text(json.dumps(meta))
    assert not inspect_episode(tmp_path)['data_quality_pass']
    with pytest.raises(ValueError): export_episode(tmp_path)


def test_rc3_config_rejects_target_instruction(tmp_path, rc3):
    import yaml
    rc3['instruction'] = '触碰红色方块'
    path = tmp_path/'bad.yaml'; path.write_text(yaml.safe_dump(rc3))
    with pytest.raises(ValueError): load_config(path)


def test_invalid_image_reliability_rejected(tmp_path, rc3):
    import yaml
    rc3['streams']['right_rgb']['reliability'] = 'misspelled_reliable'
    path = tmp_path/'bad_qos.yaml'; path.write_text(yaml.safe_dump(rc3))
    with pytest.raises(ValueError, match='reliability'):
        load_config(path)


def test_rc3_rejects_shell_config_before_ros():
    assert rc3_main(['--config', str(ROOT/'config/hardware.yaml'), 'doctor']) == 2
