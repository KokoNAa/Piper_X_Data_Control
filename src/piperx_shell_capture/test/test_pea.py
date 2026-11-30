import copy
import json
from pathlib import Path

import numpy as np
import pytest

from piperx_shell_capture.core import sha256
from piperx_shell_capture.pea import (CartesianActionPipeline, PeaSession, balanced_plan, calibrate, correct_action,
    identify, load_pea_config, pose_delta, preview, probe_actions, simulate_probe, validate_config)
from piperx_shell_capture.pea_export import export_demonstration
from piperx_shell_capture.pea_robot import execute_chunk, require_commissioning, run_probe


@pytest.fixture
def cfg(tmp_path):
    cfg = load_pea_config(Path(__file__).resolve().parents[1] / 'config/pea_hardware.yaml')
    for key in ('output_root', 'simulation_root', 'rc3_output_root'):
        cfg[key] = str(tmp_path / key)
    return cfg


def fields(**changes):
    return dict(dict(purpose='evaluation', condition='nominal', method='baseline',
                     layout='layout_001', pair='pair_001', repeat=1, operator='test'), **changes)


def reference(cfg):
    return calibrate([simulate_probe(cfg, [g] * 6, seed=i) for g in (.6, 1., 1.6) for i in range(5)], cfg)


def test_probe_budget_and_physical_units(cfg):
    a = probe_actions(cfg)
    assert a.shape == (30, 6)
    np.testing.assert_allclose(a.sum(0), 0)
    assert np.count_nonzero(a) == 24
    report = preview(cfg)
    assert report['robot_commands_sent'] == 0 and report['gripper_commands'] == 0
    assert report['nominal_seconds'] == 3
    cfg['probe']['hz'] = 20
    assert preview(cfg)['nominal_seconds'] == 1.5


@pytest.mark.parametrize('delay', [0, 1, 2, 3])
def test_heldout_gain_and_delay_recovery(cfg, delay):
    ref = reference(cfg)
    gain = [1.5, .7, 1.3, 1.2, .8, 1.1]
    trace = simulate_probe(cfg, gain, delay=delay, seed=200)
    est = identify(trace, ref)
    assert est['correction_used'] and est['delay_steps'] == delay
    np.testing.assert_allclose(est['gain'], gain, rtol=.01)
    assert est['bias'] == [0] * 6 and not est['drift_correction_enabled']


def test_bad_fit_falls_back_and_action_saturation_is_reported(cfg):
    ref = reference(cfg); trace = simulate_probe(cfg)
    trace['response'] = np.asarray(trace['response'])[:, [1, 0, 2, 3, 4, 5]].tolist()
    assert not identify(trace, ref)['correction_used']
    action, saturated = correct_action([1] * 6, dict(gain=[.5] * 6, bias=[0] * 6))
    assert saturated.all() and np.all(action == 1)


def test_calibration_provenance_and_shape_guards(cfg):
    ref = reference(cfg); trace = simulate_probe(cfg)
    trace['simulated'] = False
    with pytest.raises(ValueError, match='cannot be mixed'):
        identify(trace, ref)
    with pytest.raises(ValueError, match='gain levels'):
        calibrate([simulate_probe(cfg, seed=i) for i in range(5)], cfg)
    trace = simulate_probe(cfg); trace['signature']['hz'] = 20
    with pytest.raises(ValueError, match='differs'):
        identify(trace, ref)
    trace = simulate_probe(cfg); trace['response'][0][0] = float('nan')
    with pytest.raises(ValueError, match='finite'):
        identify(trace, ref)


def test_roots_and_commissioning_fail_closed(cfg):
    require_commissioning_cfg = copy.deepcopy(cfg)
    with pytest.raises(ValueError, match='未验收'):
        require_commissioning(require_commissioning_cfg)
    cfg['output_root'] = str(Path(cfg['rc3_output_root']) / 'nested')
    with pytest.raises(ValueError, match='non-nested'):
        validate_config(cfg)


def test_plan_pairs_and_balances_order():
    rows = balanced_plan(10, seed=2)
    assert len(rows) == 60
    for condition in ('nominal', 'gain', 'payload'):
        subset = [r for r in rows if r['condition'] == condition]
        assert sum(subset[i]['method'] == 'pea' for i in range(0, 20, 2)) == 5
        for i in range(0, 20, 2):
            a, b = subset[i:i + 2]
            assert a['pair'] == b['pair'] and a['layout'] == b['layout']
            assert {a['method'], b['method']} == {'baseline', 'pea'}


def test_session_probe_hold_timeout_and_failure_retention(cfg):
    s = PeaSession(cfg, fields(method='pea'))
    s.event('scene_ready', int(1e9))
    with pytest.raises(ValueError, match='requires an identified probe'):
        s.event('execute_start', int(2e9))
    s.meta['probe'] = dict(returned=True, estimate=dict(gain=[1] * 6))
    s.event('execute_start', int(2e9)); s.event('release', int(3e9))
    with pytest.raises(ValueError, match='too short'):
        s.event('task_complete', int(4e9))
    s.event('task_complete', int(6e9)); assert s.finish('success', int(7e9))['outcome'] == 'success'
    with pytest.raises(ValueError, match='already finalized'):
        s.finish('failure', int(8e9))
    s = PeaSession(cfg, fields()); s.event('scene_ready', 1)
    s.event('execute_start', int(2e9)); s.event('release', int(3e9))
    with pytest.raises(ValueError, match='timeout'):
        s.event('task_complete', int(63e9))
    assert s.finish('failure', int(64e9))['events'][-1]['event'] == 'release'
    with pytest.raises(ValueError, match='nominal'):
        PeaSession(cfg, fields(purpose='demonstration', condition='gain'))


class MeasuredTransport:
    """Deterministic test double; no ROS import, device or command publisher."""
    def __init__(self, fail_at=None):
        self.pose = [.3, 0, .3, 0, 0, 0, 1.]; self.target = self.pose
        self.n = 0; self.log = []; self.fail_at = fail_at

    def sample(self):
        return dict(pose=list(self.pose), receive_monotonic_ns=int((self.n + 1) * 1e8),
                    source_timestamp_ns=self.n + 1, frame_id='right/base_link')

    def command(self, target, provenance):
        self.target = list(target); self.log.append(provenance)

    def wait_sample(self, previous, deadline, cancelled):
        self.n += 1
        if self.n == self.fail_at:
            raise ValueError('feedback lost')
        self.pose = self.target
        return self.sample()


def commissioned(cfg):
    cfg = copy.deepcopy(cfg)
    cfg['hardware'].update(commissioned=True, commissioning_note='UNIT TEST TRANSPORT ONLY',
                           workspace_min_m=[.2, -.1, .2], workspace_max_m=[.4, .1, .4])
    return cfg


def test_physical_algorithm_explicitly_returns_and_preserves_fault(cfg):
    transport = MeasuredTransport()
    trace = run_probe(transport, commissioned(cfg), condition='gain')
    assert trace['returned'] and trace['robot_commands_sent'] == 33
    assert len(trace['response']) == 30
    assert all(row['phase'] == 'return' for row in transport.log[-3:])
    fault = MeasuredTransport(fail_at=4)
    with pytest.raises(ValueError, match='feedback lost'):
        run_probe(fault, commissioned(cfg))
    assert len(fault.log) == 4 and not fault.partial_trace['returned']
    assert all(row['phase'] == 'probe' for row in fault.log)
    untouched = MeasuredTransport()
    with pytest.raises(ValueError, match='未验收'):
        run_probe(untouched, cfg)
    assert not untouched.log


def test_policy_pipeline_correction_precedes_shift_and_chunk_preflight(cfg):
    cfg = commissioned(cfg)
    cfg['gain_condition'] = [1.6, .6, 1.4, 1, 1, 1]
    start = [.3, 0, .3, 0, 0, 0, 1.]
    est = dict(gain=cfg['gain_condition'], bias=[0] * 6, delay_steps=2)
    pipeline = CartesianActionPipeline(cfg, start, 'gain', 'pea', est)
    a = [.2, .2, .2, 0, 0, 0, .03]
    pose, info = pipeline.step(a)
    np.testing.assert_allclose(pose_delta(start, pose)[:3], np.asarray(a[:3]) * cfg['probe']['step_scale'][:3])
    np.testing.assert_allclose(info['corrected_action'][:3], np.asarray(a[:3]) / np.asarray(cfg['gain_condition'][:3]))
    bad = MeasuredTransport()
    with pytest.raises(ValueError, match='limits'):
        execute_chunk(bad, pipeline, [a, [2, 0, 0, 0, 0, 0, .03]])
    assert not bad.log
    transport = MeasuredTransport()
    assert execute_chunk(transport, pipeline, [a]) == 1
    assert [r['phase'] for r in transport.log] == ['policy', 'delay_hold', 'delay_hold']


def test_export_preserves_data_checksums_and_excludes_prepare(cfg, tmp_path):
    p = tmp_path / 'demo'; p.mkdir()
    s = PeaSession(cfg, fields(purpose='demonstration'))
    for event, seconds in [('scene_ready', 1), ('execute_start', 2), ('release', 3), ('task_complete', 6)]:
        s.event(event, int(seconds * 1e9))
    meta = s.finish('success', int(7e9)); meta['episode_id'] = 'demo'
    (p / 'episode.json').write_text(json.dumps(meta))
    rows = []
    for i in range(700):
        t = i * 10_000_000
        rows.append(dict(stream='joints', receive_monotonic_ns=t, source_timestamp_ns=t,
                         q=[.1] * 6, gripper_width_m=.03))
        for key in ('fixed_rgb', 'right_rgb'):
            rows.append(dict(stream=key, receive_monotonic_ns=t, source_timestamp_ns=t, storage_topic='/' + key))
    (p / 'index.jsonl').write_text('\n'.join(json.dumps(r) for r in rows))
    sums = {name: sha256(p / name) for name in ('episode.json', 'index.jsonl')}
    (p / 'checksums.json').write_text(json.dumps(sums))
    out = export_demonstration(p)
    with np.load(out / 'samples.npz') as a:
        assert a['action_joint_position_targets'].shape[2] == 7
        assert a['query_monotonic_ns'].min() == 2_000_000_000
    assert all(sha256(p / name) == value for name, value in sums.items())
    with pytest.raises(FileExistsError):
        export_demonstration(p)
    (p / 'index.jsonl').write_text('tampered')
    with pytest.raises(ValueError, match='checksum'):
        export_demonstration(p)
