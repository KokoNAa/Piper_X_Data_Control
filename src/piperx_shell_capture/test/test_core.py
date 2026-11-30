import copy
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from piperx_shell_capture.core import Protocol, STAGES, load_config, ordered_joints, replay_plan, safe_id
from piperx_shell_capture.quality import inspect_episode
from piperx_shell_capture.export import export_episode

ROOT = Path(__file__).resolve().parents[1]


def test_pilot_plan_balanced_and_no_overwrite(tmp_path):
    from piperx_shell_capture.cli import generate_plan, parser
    path = tmp_path/'plan.jsonl'
    args = parser().parse_args(['plan',str(path)])
    report = generate_plan(args)
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert report['trajectories'] == 36
    assert {r['split'] for r in rows} == {'pilot'}
    for group in {r['group_id'] for r in rows}:
        assert {r['target'] for r in rows if r['group_id']==group} == {'left','center','right'}
    with pytest.raises(FileExistsError):
        generate_plan(args)


@pytest.fixture
def cfg():
    return load_config(ROOT / 'config/hardware.yaml')


def test_protocol_order_minimum_times(cfg):
    p = Protocol(cfg['quality'])
    with pytest.raises(ValueError):
        p.mark('execute_start', 1)
    p.mark('cue_start', 1_000_000_000)
    with pytest.raises(ValueError):
        p.mark('cue_end', 1_100_000_000)
    p.mark('cue_end', 3_000_000_000)
    p.mark('occlusion_complete', 4_000_000_000)
    p.mark('scene_clear', 5_000_000_000)
    with pytest.raises(ValueError):
        p.mark('execute_start', 5_100_000_000)
    p.mark('execute_start', 6_000_000_000)
    p.mark('first_contact', 8_000_000_000)
    p.mark('task_complete', 9_000_000_000)
    with pytest.raises(ValueError):
        p.mark(None, 10_000_000_000)


def test_ordered_feedback_and_nan(cfg):
    names = cfg['joint_names']
    msg = SimpleNamespace(name=list(reversed(names)), position=list(reversed(range(6))))
    assert ordered_joints(msg, names).tolist() == list(range(6))
    msg.position[0] = float('nan')
    with pytest.raises(ValueError):
        ordered_joints(msg, names)


@pytest.mark.parametrize('value', ['../escape', '/tmp/a', '', 'a/b'])
def test_episode_path_rejected(value):
    with pytest.raises(ValueError):
        safe_id(value)


def fixture_episode(tmp_path, cfg):
    cfg = copy.deepcopy(cfg)
    # All messages use an artificial but strictly increasing clock.
    times = dict(zip(STAGES, [1, 3, 3.3, 3.6, 4.6, 6.6, 7.2]))
    meta = {'episode_id': 'unit', 'config': cfg, 'status': 'complete', 'outcome': 'success',
            'simulated': False, 'mode': 'drag', 'calibration': None,
            'start_monotonic_ns': 900_000_000, 'prefix_max_joint_drift_rad': 0,
            'events': [{'event': e, 'monotonic_ns': int(t*1e9)} for e,t in times.items()] +
                      [{'event': 'episode_end', 'monotonic_ns': 7_300_000_000}]}
    (tmp_path/'episode.json').write_text(json.dumps(meta))
    rows = []
    for t in np.arange(0.91, 7.3, 0.01):
        stamp = int(t*1e9)
        # Constant q allows replay checks independent of interpolation artefacts.
        rows.append({'stream': 'joints', 'receive_monotonic_ns': stamp, 'receive_ros_ns': stamp,
                     'source_timestamp_ns': stamp, 'q': [-.5, 1, -1.2, 0, 0, 0], 'gripper_width_m': .04})
    for t in np.arange(.92, 7.3, 1/30):
        stamp = int(t*1e9)
        for key in [k for k in ('fixed_rgb', 'left_rgb', 'right_rgb') if k in cfg['streams']]:
            rows.append({'stream': key, 'receive_monotonic_ns': stamp, 'receive_ros_ns': stamp,
                         'source_timestamp_ns': stamp})
    rows.sort(key=lambda r:r['receive_monotonic_ns'])
    (tmp_path/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    return meta, rows


def test_quality_and_causal_export(tmp_path, cfg):
    fixture_episode(tmp_path, cfg)
    assert inspect_episode(tmp_path)['data_quality_pass']
    out = export_episode(tmp_path)
    arrays = np.load(out/'samples.npz')
    frames = json.loads((out/'frames.json').read_text())
    for key in ['fixed_rgb', 'left_rgb', 'right_rgb']:
        for t,i in zip(arrays['query_monotonic_ns'], arrays[key+'_frame_index']):
            assert frames[key][i]['receive_monotonic_ns'] <= t
    assert arrays['action_joint_position_targets'].shape[1:] == (4,7)
    assert not arrays['action_valid_mask'][-1].all()
    assert not json.loads((out/'metadata.json').read_text())['compatible_with_mikasa_ee_delta_pose']


def test_missing_camera_rejected(tmp_path, cfg):
    _, rows = fixture_episode(tmp_path, cfg)
    (tmp_path/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows if r['stream']!='left_rgb'))
    assert not inspect_episode(tmp_path)['data_quality_pass']
    with pytest.raises(ValueError):
        export_episode(tmp_path)
    with pytest.raises(ValueError):
        replay_plan(tmp_path, cfg)


def test_replay_unit_and_simulation_boundary(tmp_path, cfg):
    fixture_episode(tmp_path, cfg)
    plan = replay_plan(tmp_path,cfg)
    assert plan['max_speed_rad_s'] == 0
    assert plan['source'] == 'measured_joint_positions_retimed'
    bad = copy.deepcopy(cfg); bad['simulated'] = True
    with pytest.raises(ValueError):
        replay_plan(tmp_path,bad)


def test_repeated_firmware_timestamps_rejected(tmp_path,cfg):
    _, rows = fixture_episode(tmp_path,cfg)
    for r in rows:
        if r['stream']=='joints':r['source_timestamp_ns']=1
    (tmp_path/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    assert not inspect_episode(tmp_path)['data_quality_pass']


def test_joint_limit_replay_refusal(tmp_path,cfg):
    _, rows = fixture_episode(tmp_path,cfg)
    for r in rows:
        if r['stream']=='joints':r['q'][0]=10.0
    (tmp_path/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
    with pytest.raises(ValueError,match='limits'):
        replay_plan(tmp_path,cfg)
