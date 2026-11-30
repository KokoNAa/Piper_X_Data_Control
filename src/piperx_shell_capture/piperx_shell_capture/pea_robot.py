"""Cartesian probe execution; no motor enabling, driver launch or mode changes."""
import contextlib
import fcntl
import os
from pathlib import Path
import time

import numpy as np

from .pea import (advance_pose, finite_vector, identify, pose_delta, probe_actions,
                  signature)


def require_commissioning(cfg):
    h = cfg['hardware']
    if cfg.get('simulated') or h['commissioned'] is not True or not h.get('commissioning_note', '').strip():
        raise ValueError('实机探针未验收：hardware.commissioned=false；安装和离线测试不允许发送命令')
    low = finite_vector(h.get('workspace_min_m'), 3, 'workspace_min_m')
    high = finite_vector(h.get('workspace_max_m'), 3, 'workspace_max_m')
    if np.any(low >= high):
        raise ValueError('invalid commissioned workspace')
    return low, high


@contextlib.contextmanager
def motion_lock(cfg, own_capture=False):
    """Coordinate PEA motion and refuse an active legacy dataset recorder."""
    handles = []
    try:
        for root in (() if own_capture else (cfg['rc3_output_root'], cfg['output_root'])):
            p = Path(root) / '.capture.lock'
            p.parent.mkdir(parents=True, exist_ok=True)
            f = p.open('a'); handles.append(f)
            try:
                fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('another RC3/PEA capture is active; probe refused') from exc
        p = Path('/tmp') / f'piperx_pea_motion_{os.getuid()}.lock'
        f = p.open('a'); handles.append(f)
        try:
            fcntl.flock(f.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('another PEA motion process is active') from exc
        yield
    finally:
        for f in reversed(handles):
            f.close()


def check_target(cfg, start, target):
    low, high = require_commissioning(cfg)
    pose = finite_vector(target, 7, 'target pose')
    delta = pose_delta(start, pose)
    if (np.any(pose[:3] < low) or np.any(pose[:3] > high) or
            np.linalg.norm(delta[:3]) > cfg['probe']['max_excursion_m'] or
            np.linalg.norm(delta[3:]) > cfg['probe']['max_rotation_rad']):
        raise ValueError('probe target exceeds commissioned workspace/excursion')


def run_probe(transport, cfg, condition='nominal', reference=None, cancelled=lambda: False):
    """Transport must sample measured poses, publish absolute poses and wait for a fresh sample.

    On a fault/cancel, stop issuing targets; do not attempt a blind return. Caller preserves partial logs.
    """
    require_commissioning(cfg)
    if condition not in ('nominal', 'gain', 'payload'):
        raise ValueError('unknown condition')
    if reference is not None and reference.get('simulated') is not False:
        raise ValueError('hardware probe cannot use a synthetic reference')
    start = transport.sample()
    target = np.asarray(start['pose'], float)
    check_target(cfg, start['pose'], target)
    actions = probe_actions(cfg)
    gains = np.asarray(cfg['gain_condition'] if condition == 'gain' else np.ones(6))
    # Validate the entire planned envelope before publishing the first command.
    targets = []
    for a in actions:
        target = advance_pose(target, a * cfg['probe']['step_scale'] * gains)
        check_target(cfg, start['pose'], target)
        targets.append(target.copy())
    trace = dict(schema='piperx.pea.probe.v1', simulated=False, hardware_validated=False,
                 signature=signature(cfg), commands=actions.tolist(), response=[], poses=[start['pose']],
                 samples=[start], condition=condition, returned=False,
                 known_gain=gains.tolist() if condition != 'payload' else None, known_delay=0,
                 robot_commands_sent=0)
    previous = start
    deadline = time.monotonic()
    try:
        for i, (a, target) in enumerate(zip(actions, targets)):
            if cancelled():
                raise InterruptedError('probe cancelled; use on-site stop if needed')
            deadline += 1 / cfg['probe']['hz']
            transport.command(target, dict(step=i, phase='probe', raw_action=a.tolist(),
                                          corrected_action=a.tolist(), injected_gain=gains.tolist()))
            trace['robot_commands_sent'] += 1
            sample = transport.wait_sample(previous, deadline, cancelled)
            check_target(cfg, start['pose'], sample['pose'])
            trace['response'].append((pose_delta(previous['pose'], sample['pose']) /
                                      cfg['probe']['step_scale']).tolist())
            trace['poses'].append(sample['pose']); trace['samples'].append(sample)
            previous = sample
        # Explicit physical return; zero sum of requested commands is not evidence of a return.
        end = time.monotonic() + cfg['probe']['return_timeout_s']
        stable = 0
        while time.monotonic() < end:
            if cancelled():
                raise InterruptedError('probe cancelled during return')
            check_target(cfg, start['pose'], start['pose'])
            transport.command(start['pose'], dict(phase='return', step=trace['robot_commands_sent']))
            trace['robot_commands_sent'] += 1
            sample = transport.wait_sample(previous, time.monotonic() + 1 / cfg['probe']['hz'], cancelled)
            check_target(cfg, start['pose'], sample['pose'])
            error = pose_delta(start['pose'], sample['pose'])
            stable = stable + 1 if (np.linalg.norm(error[:3]) <= cfg['probe']['return_position_tolerance_m'] and
                                    np.linalg.norm(error[3:]) <= cfg['probe']['return_rotation_tolerance_rad']) else 0
            previous = sample
            if stable >= 3:
                trace.update(returned=True, return_position_error_m=float(np.linalg.norm(error[:3])),
                             return_rotation_error_rad=float(np.linalg.norm(error[3:])))
                break
        if not trace['returned']:
            raise ValueError('physical return did not converge; task execution is blocked')
        intervals = np.diff([s['receive_monotonic_ns'] for s in trace['samples']]) / 1e9
        if np.any(intervals <= 0) or np.any(np.abs(intervals - 1 / cfg['probe']['hz']) > .5 / cfg['probe']['hz']):
            raise ValueError('probe timing jitter exceeds the template tolerance; recalibration required')
        if reference is not None:
            trace['estimate'] = identify(trace, reference)
        return trace
    except BaseException as exc:
        trace['error'] = f'{type(exc).__name__}: {exc}'
        transport.partial_trace = trace
        raise


class RosPoseTransport:
    def __init__(self, node, cfg, sample_fn, command_log):
        require_commissioning(cfg)
        from .robot_control import StopLatch
        self.stop_latch = StopLatch(); self.stop_generation = self.stop_latch.check(); self.gate_opened = False
        from geometry_msgs.msg import PoseStamped
        self.node, self.cfg, self.sample_fn, self.log = node, cfg, sample_fn, command_log
        self.message_type = PoseStamped
        topic = cfg['hardware']['command_topic']
        for t in ('joint_states', 'move_j', 'move_js', 'move_p', 'move_l', 'move_c', 'move_mit', 'move_cpv'):
            if node.count_publishers('/right/control/' + t):
                raise ValueError('another robot command publisher is active')
        if node.count_subscribers(topic) != 1:
            raise ValueError('need exactly one independently commissioned Cartesian driver subscriber')
        self.publisher = node.create_publisher(PoseStamped, topic, 1)
        try:
            self._gate(True); self.gate_opened = True
        except BaseException:
            node.destroy_publisher(self.publisher); raise

    def _gate(self, value):
        from std_srvs.srv import SetBool
        client = self.node.create_client(SetBool, '/right/control_enable')
        try:
            if not client.wait_for_service(timeout_sec=.5):
                raise ValueError('control gate service is unavailable')
            request = SetBool.Request(); request.data = value
            future = client.call_async(request); deadline = time.monotonic() + 2
            while not future.done() and time.monotonic() < deadline:
                time.sleep(.01)
            if not future.done() or not future.result().success:
                raise ValueError('control gate did not confirm state change')
        finally:
            self.node.destroy_client(client)

    def sample(self):
        sample = self.sample_fn()
        if sample.get('frame_id') != self.cfg['tcp_frame']:
            if sample.get('frame_id') or not self.cfg['hardware']['allow_empty_feedback_frame']:
                raise ValueError('TCP feedback frame is not the commissioned base frame')
        finite_vector(sample['pose'], 7, 'measured pose')
        return sample

    def command(self, target, provenance):
        # Recheck freshness immediately before every publication.
        self.stop_latch.check(self.stop_generation)
        self.sample()
        msg = self.message_type()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = self.cfg['tcp_frame']
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, target[:3])
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = map(float, target[3:])
        self.log(dict(provenance, target_xyz_xyzw=list(map(float, target)),
                      command_topic=self.cfg['hardware']['command_topic'], monotonic_ns=time.monotonic_ns()))
        self.publisher.publish(msg)

    def wait_sample(self, previous, deadline, cancelled):
        while time.monotonic() < deadline:
            if cancelled():
                raise InterruptedError('probe cancelled')
            time.sleep(min(.01, max(0, deadline - time.monotonic())))
        limit = time.monotonic() + self.cfg['probe']['feedback_timeout_s']
        while time.monotonic() < limit:
            if cancelled():
                raise InterruptedError('probe cancelled')
            current = self.sample()
            if current['source_timestamp_ns'] > previous['source_timestamp_ns']:
                return current
            time.sleep(.005)
        raise ValueError('no new measured TCP response')

    def close(self):
        try:
            if self.gate_opened:
                self._gate(False)
        finally:
            self.node.destroy_publisher(self.publisher)


def execute_chunk(transport, pipeline, actions, cancelled=lambda: False):
    """Validate a whole policy chunk before any publication; preserve correction/shift order."""
    import copy
    actions = np.asarray(actions, dtype=float)
    if actions.ndim != 2 or actions.shape[1] != 7 or not 1 <= len(actions) <= 32:
        raise ValueError('policy chunk must be 1..32 x 7 Cartesian/gripper actions')
    planned = copy.deepcopy(pipeline)
    steps = [planned.step(a) for a in actions]
    previous = transport.sample()
    deadline = time.monotonic()
    for target, info in steps:
        if cancelled():
            raise InterruptedError('policy execution cancelled')
        deadline += 1 / pipeline.cfg['probe']['hz']
        transport.command(target, info)
        previous = transport.wait_sample(previous, deadline, cancelled)
    for _ in range(int(pipeline.estimate.get('delay_steps', 0))):
        if cancelled():
            raise InterruptedError('policy delay hold cancelled')
        deadline += 1 / pipeline.cfg['probe']['hz']
        transport.command(steps[-1][0], dict(phase='delay_hold', gripper_width_m=float(actions[-1, 6])))
        previous = transport.wait_sample(previous, deadline, cancelled)
    pipeline.pose = planned.pose
    return len(steps)
