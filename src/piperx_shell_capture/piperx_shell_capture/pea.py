"""PEA protocol and identification. This module never imports ROS or controls a robot."""
import copy
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .core import safe_id
from .pea_tasks import (STACK, LEFT, task_id, profile as task_profile, validate_task_config,
                        LEFT_MANUAL_PROTOCOL, check_success_evidence)

SCHEMA = 'piperx.pea.config.v1'
CONDITIONS = ('nominal', 'gain', 'payload')
METHODS = ('baseline', 'pea')
PURPOSES = ('demonstration', 'evaluation', 'calibration')


def exclusive_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as f:
        f.write(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def fingerprint(cfg):
    return hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest()


def finite_vector(value, n, label):
    a = np.asarray(value, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f'{label}: expected {n} finite values')
    return a


def load_pea_config(path):
    import yaml
    cfg = yaml.safe_load(Path(path).expanduser().read_text())
    validate_config(cfg)
    return cfg


def validate_config(cfg):
    if cfg.get('schema') != SCHEMA:
        raise ValueError('PEA configuration schema mismatch')
    if type(cfg.get('simulated')) is not bool:
        raise ValueError('PEA simulated flag must be an explicit boolean')
    roots = []
    for key in ('output_root', 'simulation_root', 'rc3_output_root'):
        root = Path(cfg[key]).expanduser().resolve()
        cfg[key] = str(root)
        roots.append(root)
    for i, a in enumerate(roots):
        for b in roots[i + 1:]:
            if a == b or a in b.parents or b in a.parents:
                raise ValueError('PEA hardware, simulation and RC3 roots must be separate, non-nested directories')
    if cfg.get('arm') != 'right' or len(set(cfg['joint_names'])) != 6:
        raise ValueError('PEA requires the configured six-joint right arm')
    p = cfg['probe']
    scales = finite_vector(p['step_scale'], 6, 'step_scale')
    if np.any(scales <= 0) or np.any(scales[:3] > .005) or np.any(scales[3:] > .05):
        raise ValueError('probe step scales exceed commissioning envelope')
    if not math.isfinite(p['hz']) or not 1 <= p['hz'] <= 30:
        raise ValueError('probe hz must be in 1..30')
    if not 0 < p['amplitude'] <= .5 or type(p['max_delay_steps']) is not int or not 0 <= p['max_delay_steps'] <= 3:
        raise ValueError('invalid probe amplitude/delay range')
    for key in ('feedback_timeout_s', 'return_timeout_s', 'return_position_tolerance_m',
                'return_rotation_tolerance_rad', 'max_excursion_m', 'max_rotation_rad'):
        if not math.isfinite(p[key]) or p[key] <= 0:
            raise ValueError(f'invalid probe threshold: {key}')
    if type(cfg['hardware']['commissioned']) is not bool:
        raise ValueError('hardware.commissioned must be an explicit boolean')
    gain = finite_vector(cfg['gain_condition'], 6, 'gain_condition')
    if np.any(gain < .25) or np.any(gain > 2):
        raise ValueError('gain condition is outside 0.25..2')
    required = ('fixed_rgb', 'right_rgb', 'joints', 'tcp')
    if any(k not in cfg['streams'] or not cfg['streams'][k].get('required') for k in required):
        raise ValueError('PEA requires both cameras, measured joints and measured TCP')
    topics = [s['topic'] for s in cfg['streams'].values()]
    if len(set(topics)) != len(topics) or any(not t.startswith('/') for t in topics):
        raise ValueError('PEA stream topics must be unique absolute names')
    if cfg['simulated'] and any(not t.startswith('/pea_mock/') for t in topics):
        raise ValueError('synthetic ROS recordings require /pea_mock/ topics only')
    if cfg['hardware']['command_topic'] != '/right/control/move_p':
        raise ValueError('unverified Cartesian command topic')
    if not 0 < cfg['task']['stable_seconds'] < cfg['task']['timeout_seconds']:
        raise ValueError('invalid task timing')
    if not 0 < cfg['hardware']['gripper_max_m'] <= .1:
        raise ValueError('invalid commissioned gripper opening limit')
    validate_task_config(cfg)
    return cfg


def probe_actions(cfg):
    """30 arm-only steps: 2 settle, 6 axes x [+,+,-,-], 4 settle. Gripper is held."""
    a = np.zeros((30, 6))
    for axis in range(6):
        a[2 + 4 * axis:6 + 4 * axis, axis] = np.array([1, 1, -1, -1]) * cfg['probe']['amplitude']
    return a


def signature(cfg):
    return dict(hz=cfg['probe']['hz'], step_scale=cfg['probe']['step_scale'],
                actions=probe_actions(cfg).tolist(), frame='base', gripper='held_unchanged')


def pose_delta(before, after):
    p0, p1 = np.asarray(before, float), np.asarray(after, float)
    return np.r_[p1[:3] - p0[:3],
                 (Rotation.from_quat(p1[3:]) * Rotation.from_quat(p0[3:]).inv()).as_rotvec()]


def advance_pose(pose, delta):
    return np.r_[np.asarray(pose)[:3] + delta[:3],
                 (Rotation.from_rotvec(delta[3:]) * Rotation.from_quat(pose[3:])).as_quat()]


def preview(cfg):
    actions = probe_actions(cfg)
    return dict(schema='piperx.pea.probe-plan.v1', signature=signature(cfg), steps=len(actions),
                nominal_seconds=len(actions) / cfg['probe']['hz'],
                commands=actions.tolist(), delta_m_rad=(actions * cfg['probe']['step_scale']).tolist(),
                gripper_commands=0, robot_commands_sent=0, hardware_validated=False)


def simulate_probe(cfg, gains=None, delay=0, drift=None, seed=0):
    """Synthetic algorithm fixture, never robot evidence or a hardware calibration."""
    gains = finite_vector(np.ones(6) if gains is None else gains, 6, 'gains')
    drift = finite_vector(np.zeros(6) if drift is None else drift, 6, 'drift')
    if np.any(gains <= 0) or type(delay) is not int or not 0 <= delay <= 3:
        raise ValueError('invalid synthetic gain/delay')
    a = probe_actions(cfg)
    rng = np.random.default_rng(seed)
    y = np.zeros_like(a)
    for t in range(len(a)):
        if t >= delay:
            y[t] = a[t - delay] * gains
    y += drift + rng.normal(0, .0001, y.shape)
    scale = np.asarray(cfg['probe']['step_scale'])
    pose = np.array([.3, 0, .3, 0, 0, 0, 1.])
    poses = [pose.tolist()]
    for delta in y * scale:
        pose = advance_pose(pose, delta)
        poses.append(pose.tolist())
    return dict(schema='piperx.pea.probe.v1', simulated=True, hardware_validated=False,
                signature=signature(cfg), commands=a.tolist(), response=y.tolist(), poses=poses,
                known_gain=gains.tolist(), known_delay=delay, condition='synthetic',
                returned=True, robot_commands_sent=0, seed=seed)


def checked_trace(trace, sig=None):
    if trace.get('schema') != 'piperx.pea.probe.v1' or type(trace.get('simulated')) is not bool:
        raise ValueError('invalid probe trace')
    if sig is not None and trace['signature'] != sig:
        raise ValueError('probe frequency, scales or sequence differs from reference')
    y = np.asarray(trace['response'], dtype=float)
    u = np.asarray(trace['commands'], dtype=float)
    if y.shape != (30, 6) or u.shape != y.shape or not np.isfinite(y).all() or not np.isfinite(u).all():
        raise ValueError('probe response must be finite 30 x 6')
    if not trace.get('returned'):
        raise ValueError('probe did not return successfully')
    return y


def _windows(y, dmax):
    out = np.zeros((6, 4 + dmax))
    for i in range(6):
        seg = y[2 + 4 * i:6 + 4 * i + dmax, i]
        out[i, :len(seg)] = seg
    return out


def _shift(y, d):
    return np.concatenate([np.zeros_like(y[:d]), y[:-d]]) if d else y


def _raw(y, ref):
    x = _windows(y, ref['max_delay_steps'])
    template = np.asarray(ref['T'])
    amplitudes, energies = [], []
    for d in range(ref['max_delay_steps'] + 1):
        td = np.array([_shift(t, d) for t in template])
        denom = (td * td).sum(1)
        if np.any(denom < 1e-10):
            raise ValueError('reference has an unexcited axis')
        amp = (x * td).sum(1) / denom
        amplitudes.append(amp)
        energies.append(float(((x * td).sum(1) ** 2 / denom).sum()))
    d = int(np.argmax(energies))
    return amplitudes[d], d


def identify(trace, ref):
    if ref.get('schema') != 'piperx.pea.reference.v1':
        raise ValueError('invalid PEA reference')
    if trace['simulated'] != ref['simulated']:
        raise ValueError('synthetic and hardware references cannot be mixed')
    y = checked_trace(trace, ref['signature'])
    amp, d = _raw(y, ref)
    gain = np.array([np.polyval(c, a) for c, a in zip(ref['coef'], amp)])
    pred = _shift(np.asarray(ref['Y0']), d) * amp
    residual = y - pred
    residual -= residual.mean(0)
    q = 1 - float((residual ** 2).sum()) / max(float(((y - y.mean(0)) ** 2).sum()), 1e-12)
    used = bool(np.isfinite(gain).all() and np.all(gain >= .25) and np.all(gain <= 4) and q >= ref['q_threshold'])
    bias = np.zeros(6)
    # Drift correction is opt-in and requires independently measured displacement per unit command.
    k = ref.get('drift_response_scale')
    if used and k is not None:
        dev = y.sum(0) - np.asarray(ref['drift_mean'])
        mask = np.abs(dev[:3]) > 3 * np.asarray(ref['drift_std'])[:3]
        bias[:3] = np.where(mask, -dev[:3] / len(y) / np.asarray(k)[:3] / gain[:3], 0)
        bias = np.clip(bias, -.5, .5)
    return dict(gain=gain.tolist() if used else [1.] * 6, delay_steps=d if used else 0,
                bias=bias.tolist(), fit_quality=q, correction_used=used,
                raw_gain=gain.tolist(), drift_correction_enabled=k is not None)


def calibrate(traces, cfg, drift_response_scale=None):
    if len(traces) < 3:
        raise ValueError('at least three nominal repeats and varied known gains are required')
    sig = signature(cfg)
    ys = np.array([checked_trace(t, sig) for t in traces])
    if len({t['simulated'] for t in traces}) != 1:
        raise ValueError('cannot mix synthetic and hardware calibration')
    gains = np.array([finite_vector(t['known_gain'], 6, 'known_gain') for t in traces])
    if np.any(gains <= 0) or any(t.get('known_delay', 0) != 0 for t in traces):
        raise ValueError('calibration requires positive known gains and no injected delay')
    nom = np.all(np.isclose(gains, 1), axis=1)
    if nom.sum() < 3 or any(len(np.unique(gains[:, j])) < 3 for j in range(6)):
        raise ValueError('need >=3 nominal repeats and >=3 gain levels per axis')
    dmax = cfg['probe']['max_delay_steps']
    ref = dict(schema='piperx.pea.reference.v1', simulated=traces[0]['simulated'], signature=sig,
               max_delay_steps=dmax, T=np.mean([_windows(y, dmax) for y in ys[nom]], axis=0).tolist(),
               Y0=ys[nom].mean(0).tolist(), n=len(traces), n_nominal=int(nom.sum()),
               drift_mean=ys[nom].sum(1).mean(0).tolist(),
               drift_std=np.maximum(ys[nom].sum(1).std(0), 1e-6).tolist(), drift_response_scale=None,
               q_threshold=-1., coef=[[1., 0.]] * 6, hardware_validated=False)
    raw = np.array([_raw(y, ref)[0] for y in ys])
    if any(np.ptp(raw[:, j]) < .05 for j in range(6)):
        raise ValueError('calibration axis response has insufficient variation')
    ref['coef'] = [np.polyfit(raw[:, j], gains[:, j], 2).tolist() for j in range(6)]
    qualities = [identify(t, ref)['fit_quality'] for t in traces]
    ref['q_threshold'] = float(np.quantile(qualities, .01)) - .01
    ref['training_fit_quality'] = qualities
    if drift_response_scale is not None:
        k = finite_vector(drift_response_scale, 6, 'normalized displacement per unit command')
        if np.any(k <= 0):
            raise ValueError('drift scales must be positive')
        ref['drift_response_scale'] = k.tolist()
    return ref


def correct_action(action, estimate, limit=1.):
    a = finite_vector(action, 6, 'action')
    g = finite_vector(estimate['gain'], 6, 'gain')
    if np.any(g <= 0):
        raise ValueError('nonpositive gain')
    raw = a / g + finite_vector(estimate['bias'], 6, 'bias')
    out = np.clip(raw, -limit, limit)
    return out, np.abs(raw - out) > 1e-10


class CartesianActionPipeline:
    """Policy integration point: normalized base-frame deltas -> correction -> shift -> pose.

    The seventh action value is absolute gripper opening in metres. No joint-position
    action array can be passed here without an explicit policy-side conversion.
    """
    def __init__(self, cfg, pose, condition='nominal', method='baseline', estimate=None):
        if condition not in CONDITIONS or method not in METHODS:
            raise ValueError('invalid pipeline condition/method')
        if method == 'pea' and estimate is None:
            raise ValueError('PEA pipeline requires an identified estimate')
        self.cfg = cfg; self.pose = finite_vector(pose, 7, 'initial pose')
        self.gain = np.asarray(cfg['gain_condition'] if condition == 'gain' else [1.] * 6)
        self.estimate = estimate if method == 'pea' else dict(gain=[1.] * 6, bias=[0.] * 6, delay_steps=0)

    def step(self, action):
        a = finite_vector(action, 7, '6 normalized Cartesian deltas + gripper width m')
        if np.any(np.abs(a[:6]) > 1) or not 0 <= a[6] <= self.cfg['hardware']['gripper_max_m']:
            raise ValueError('policy action is outside normalized arm/gripper limits')
        corrected, clipped = correct_action(a[:6], self.estimate)
        target = advance_pose(self.pose, corrected * self.gain * self.cfg['probe']['step_scale'])
        low = finite_vector(self.cfg['hardware']['workspace_min_m'], 3, 'workspace_min_m')
        high = finite_vector(self.cfg['hardware']['workspace_max_m'], 3, 'workspace_max_m')
        if np.any(target[:3] < low) or np.any(target[:3] > high):
            raise ValueError('policy target is outside the commissioned workspace')
        self.pose = target
        return target.copy(), dict(raw_action=a.tolist(), corrected_action=corrected.tolist(),
                                   injected_gain=self.gain.tolist(), saturated_axes=clipped.tolist(),
                                   gripper_width_m=float(a[6]), phase='policy')


def balanced_plan(layouts=10, seed=0, task=STACK):
    from .pea_tasks import PROFILES
    if task not in PROFILES:
        raise ValueError('unknown PEA task')
    if type(layouts) is not int or not 1 <= layouts <= 1000:
        raise ValueError('layouts must be in 1..1000')
    rng = np.random.default_rng(seed)
    rows = []
    for condition in CONDITIONS:
        orders = np.array([i % 2 for i in range(layouts)])
        rng.shuffle(orders)
        for i, reverse in enumerate(orders, 1):
            for method in METHODS[::(-1 if reverse else 1)]:
                rows.append(dict(trial=len(rows) + 1, purpose='evaluation', condition=condition, method=method, task_id=task,
                                 layout=f'layout_{i:03d}', pair=f'{condition}_{i:03d}', repeat=1, seed=seed))
    return rows


class PeaSession:
    """Independent state machine. Nothing in here writes to RC3 records."""
    def __init__(self, cfg, fields, simulated=False, now_ns=0):
        fields=copy.deepcopy(fields)
        fields.setdefault('task_id',task_id(cfg))
        if fields['task_id']!=task_id(cfg):
            raise ValueError('task in trial fields differs from the configured task')
        for key, options in [('purpose', PURPOSES), ('condition', CONDITIONS), ('method', METHODS)]:
            if fields.get(key) not in options:
                raise ValueError(f'invalid {key}')
        for key in ('layout', 'pair', 'operator'):
            safe_id(fields[key])
        if type(fields.get('repeat')) is not int or fields['repeat'] < 1:
            raise ValueError('repeat must be a positive integer')
        if fields['purpose'] != 'evaluation' and fields['method'] != 'baseline':
            raise ValueError('demonstration/calibration uses baseline; PEA is an evaluation method')
        if fields['condition'] != 'nominal' and fields['purpose'] == 'demonstration':
            raise ValueError('training demonstrations must use nominal conditions')
        if task_id(cfg)==LEFT:
            fields.pop('placement_region',None)
        plan=fields.get('plan_row')
        if plan and plan.get('task_id',STACK)!=task_id(cfg):
            raise ValueError('evaluation plan belongs to another task')
        mass = fields.get('payload_kg', 0)
        if not isinstance(mass, (int, float)) or not math.isfinite(mass) or mass < 0 or (fields['condition'] == 'payload' and mass <= 0):
            raise ValueError('payload condition requires the measured positive added mass')
        self.cfg = cfg
        self.meta = dict(schema='piperx.pea.episode.v1', **copy.deepcopy(fields), simulated=bool(simulated),
                         status='recording', outcome=None, events=[], started_monotonic_ns=now_ns,
                         hardware_validated=False, config=copy.deepcopy(cfg), probe=None,
                         action_provenance='measured_feedback; commands stored separately when present')
        p=task_profile(cfg)
        self.meta.update(instruction=p['instruction'],success_definition=p['success_definition'],
                         spatial_reference=p['spatial_reference'],task_success_source='operator_confirmation_with_timing_checks')
        if task_id(cfg)==LEFT:self.meta['success_protocol']=LEFT_MANUAL_PROTOCOL

    def event(self, name, now_ns):
        if self.meta['status'] != 'recording':
            raise ValueError('episode already finalized')
        stages = ('scene_ready', 'execute_start', 'release', 'task_complete')
        events = self.meta['events']
        if len(events) >= len(stages) or name != stages[len(events)]:
            raise ValueError('PEA event is out of order')
        if events and now_ns <= events[-1]['monotonic_ns']:
            raise ValueError('PEA event time must increase')
        if name == 'execute_start' and self.meta['method'] == 'pea':
            probe = self.meta['probe']
            if not probe or not probe.get('returned') or not probe.get('estimate'):
                raise ValueError('PEA evaluation requires an identified probe and verified return')
        if name == 'task_complete':
            times = {e['event']: e['monotonic_ns'] for e in events}
            if (now_ns - times['release']) / 1e9 < self.cfg['task']['stable_seconds']:
                raise ValueError('block stability hold is too short')
            if (now_ns - times['execute_start']) / 1e9 > self.cfg['task']['timeout_seconds']:
                raise ValueError('task timeout; record failure')
        events.append(dict(event=name, monotonic_ns=now_ns))

    def finish(self, outcome, now_ns, note='', success_evidence=None):
        if self.meta['status'] != 'recording':
            raise ValueError('episode already finalized')
        if outcome not in ('success', 'failure', 'aborted', 'uncertain'):
            raise ValueError('invalid PEA outcome')
        calibration_ok = self.meta['purpose'] == 'calibration' and bool((self.meta.get('probe') or {}).get('returned'))
        if outcome == 'success' and not calibration_ok and (not self.meta['events'] or self.meta['events'][-1]['event'] != 'task_complete'):
            raise ValueError('success requires release, stable hold and task_complete')
        if outcome=='success':
            self.meta['success_evidence']=check_success_evidence(self.meta,success_evidence)
        elif success_evidence is not None:
            self.meta['success_evidence']=copy.deepcopy(success_evidence)
        self.meta.update(status='aborted' if outcome == 'aborted' else 'complete', outcome=outcome,
                         ended_monotonic_ns=now_ns, note=note)
        return self.meta
