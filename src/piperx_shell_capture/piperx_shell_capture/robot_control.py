"""Robot control policy, stop latch, pose records and trajectories; no ROS imports."""
import contextlib
import copy
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import time
import uuid

import numpy as np

from .core import atomic_json, safe_id
from .pea import finite_vector, pose_delta

DEFAULT_GRIPPER_MAX_WIDTH_M = .08
PIPER_X_FACTORY_LIMITS = [[-2.617994,2.617994],[0.,3.141593],[-2.967060,0.],
                        [-1.553344,1.553344],[-1.553344,1.553344],[-2.967060,2.967060]]
SCOPE_KEYS = ('test_center_rad','joint_limits_rad','workspace_min_m','workspace_max_m',
              'test_scope_generation','test_hold_target_rad')


class StopLatch:
    def __init__(self, root=None):
        self.root = Path(root) if root else Path('/tmp') / f'piperx_control_{os.getuid()}'

    def read(self):
        try:
            obj = json.loads((self.root / 'stop.json').read_text())
            if type(obj['latched']) is not bool or type(obj['generation']) is not int:
                raise ValueError('invalid stop record')
            return obj
        except FileNotFoundError:
            return dict(latched=False, generation=0)
        except (ValueError, KeyError, TypeError):
            return dict(latched=True, generation=-1, reason='stop record unreadable; inspect before reset')

    def write(self, latched, reason):
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        with (self.root / 'stop.lock').open('a') as lock:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
            old = self.read()
            obj = dict(schema='piperx.software-stop.v1', latched=bool(latched),
                       generation=max(time.time_ns(), old['generation'] + 1), reason=reason, wall_time_ns=time.time_ns())
            atomic_json(self.root / 'stop.json', obj)
            return obj

    def stop(self, reason='operator emergency stop'):
        return self.write(True, reason)

    def clear(self):
        return self.write(False, 'operator reset; motors and command gate remain unchanged')

    def check(self, generation=None):
        state = self.read()
        if state['latched'] or (generation is not None and state['generation'] != generation):
            raise InterruptedError('software stop is latched or stop generation changed; motion cancelled')
        return state['generation']


def arm_stop_latch(cfg):
    if cfg.get('namespace') == '/left':
        return StopLatch(Path('/tmp') / f'piperx_left_control_{os.getuid()}')
    return StopLatch()


def default_control_config():
    integrated = Path.home() / 'agx_arm_ws/robot_control_config/integrated_right.yaml'
    if integrated.is_file():
        return integrated
    p = Path.home() / 'agx_arm_ws/robot_control_config/hardware.yaml'
    return p if p.exists() else Path(__file__).resolve().parents[1] / 'config/robot_control.yaml'


def load_control_config(path=None):
    import yaml
    cfg = yaml.safe_load(Path(path or default_control_config()).expanduser().read_text())
    if cfg.get('schema') != 'piperx.robot-control.config.v1' or type(cfg.get('commissioned')) is not bool:
        raise ValueError('invalid robot control configuration')
    binding = {'/right': ('piperx_right_can0', 'can0'), '/left': ('piperx_left_can1', 'can1')}
    expected = binding.get(cfg.get('namespace'))
    if expected is None or (cfg.get('robot_id'), cfg.get('can_port', expected[1])) != expected:
        raise ValueError('unverified robot mapping')
    if cfg['namespace'] == '/left' and (cfg.get('tcp_frame') != 'left/base_link' or not cfg.get('expected_usb_can_serial')):
        raise ValueError('left-arm CAN identity and feedback frame are required')
    gripper_limit = cfg.setdefault('gripper_max_width_m', DEFAULT_GRIPPER_MAX_WIDTH_M)
    if type(gripper_limit) not in (int, float) or not 0. < gripper_limit <= .1:
        raise ValueError('invalid gripper maximum width')
    if cfg.get('control_profile', 'manual') not in ('manual', 'joint_test'):
        raise ValueError('unknown control profile')
    if len(set(cfg['joint_names'])) != 6:
        raise ValueError('six joint names required')
    lim = np.asarray(cfg['joint_limits_rad'], float)
    if lim.shape != (6, 2) or not np.isfinite(lim).all() or np.any(lim[:, 0] >= lim[:, 1]):
        raise ValueError('invalid joint limits')
    for key in ('feedback_timeout_s', 'max_joint_speed_rad_s', 'max_joint_accel_rad_s2', 'max_duration_s',
                'hz', 'joint_tracking_tolerance_rad', 'return_tolerance_rad', 'cartesian_step_m', 'rotation_step_rad'):
        if not isinstance(cfg[key], (int, float)) or not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError('invalid control limit: ' + key)
    if not 1 <= cfg['speed_percent'] <= 10 or cfg['max_joint_speed_rad_s'] > .15 or cfg['max_joint_accel_rad_s2'] > .5:
        raise ValueError('manual control speed exceeds commissioning envelope')
    if cfg['cartesian_step_m'] > .005 or cfg['rotation_step_rad'] > math.radians(2):
        raise ValueError('Cartesian jog increment too large')
    if cfg.get('control_profile') == 'joint_test':
        validate_joint_test(cfg)
    cfg['pose_root'] = str(Path(cfg['pose_root']).expanduser().resolve())
    for key in ('rc3_output_root', 'pea_output_root'):
        cfg[key] = str(Path(cfg[key]).expanduser().resolve())
        a, b = Path(cfg['pose_root']), Path(cfg[key])
        if a == b or a in b.parents or b in a.parents:
            raise ValueError('pose records must be separate from capture datasets')
    return cfg


def validate_joint_test(cfg):
    center = finite_vector(cfg.get('test_center_rad'), 6, 'test_center_rad')
    limits = np.asarray(cfg['joint_limits_rad'], float)
    if (limits.shape != (6, 2) or np.any(center < limits[:, 0]) or np.any(center > limits[:, 1]) or
            np.any(limits[:, 0] < center - math.radians(.25) - 1e-9) or
            np.any(limits[:, 1] > center + math.radians(.25) + 1e-9)):
        raise ValueError('joint test must stay within 0.25 degrees of its measured center')
    if (cfg['speed_percent'] != 1 or cfg['max_joint_speed_rad_s'] > .005 or
            cfg['max_joint_accel_rad_s2'] > .02 or not cfg.get('expected_usb_can_serial') or
            cfg.get('tcp_offset_m_rad') != [0., 0., 0., 0., 0., 0.] or
            cfg.get('tool_configuration_id') != 'original_gripper_FLANGE_reference_joint_test'):
        raise ValueError('invalid limited joint test configuration')
    low = finite_vector(cfg.get('workspace_min_m'), 3, 'workspace_min_m')
    high = finite_vector(cfg.get('workspace_max_m'), 3, 'workspace_max_m')
    if np.any(high <= low) or np.any(high - low > .020001):
        raise ValueError('joint test flange envelope must not exceed 20 mm per axis')
    expires = cfg.get('test_expires_unix')
    if not isinstance(expires, (int, float)) or not math.isfinite(expires):
        raise ValueError('joint test needs an expiry time')
    if cfg.get('dynamic_test_scope'):
        factory=np.asarray(cfg.get('manufacturer_joint_limits_rad'),float)
        if (not cfg.get('joint_test_session') or factory.shape!=(6,2) or
                not np.allclose(factory,PIPER_X_FACTORY_LIMITS,atol=1e-6,rtol=0) or
                np.any(limits[:,0]<factory[:,0]-1e-9) or np.any(limits[:,1]>factory[:,1]+1e-9)):
            raise ValueError('guided test must retain the verified PiPER-X manufacturer limits')


class JointLimitError(ValueError):
    """A measured or requested joint position exceeds its configured bounds."""


def check_joint_position(q, limits, *, measured=False):
    q = finite_vector(q, 6, 'joint position')
    limits = np.asarray(limits, dtype=float)
    if limits.shape != (6, 2):
        raise ValueError('关节限位配置无效')
    outside = np.flatnonzero((q < limits[:, 0]) | (q > limits[:, 1]))
    if outside.size:
        source = '实测' if measured else '目标'
        angles = ', '.join(f'J{i+1} {source} {math.degrees(q[i]):+.3f}° '
                           f'超限（{math.degrees(limits[i, 0]):.2f}° 至 {math.degrees(limits[i, 1]):.2f}°）'
                           for i in outside)
        raise JointLimitError(angles)
    return q


def check_manufacturer_position(cfg, q):
    try:
        return check_joint_position(q, cfg['manufacturer_joint_limits_rad'], measured=True)
    except JointLimitError as exc:
        raise JointLimitError(f'{exc} · 厂家关节限位') from exc


def guided_test_scope(cfg,q,xyz,generation):
    require_manual_commissioning(cfg)
    q=check_manufacturer_position(cfg,q);xyz=finite_vector(xyz,3,'current flange position')
    factory=np.asarray(cfg['manufacturer_joint_limits_rad']);width=math.radians(.25)
    result=dict(test_center_rad=q.tolist(),joint_limits_rad=np.column_stack((np.maximum(q-width,factory[:,0]),np.minimum(q+width,factory[:,1]))).tolist(),
                workspace_min_m=(xyz-.01).tolist(),workspace_max_m=(xyz+.01).tolist(),
                test_scope_generation=int(generation),test_hold_target_rad=q.tolist())
    trial=copy.deepcopy(cfg);trial.update(result);validate_joint_test(trial)
    return result


def sync_guided_scope(cfg,scope):
    if not isinstance(scope,dict) or any(k not in scope for k in SCOPE_KEYS):
        raise ValueError('缺少当前受限测试窗口')
    if type(scope['test_scope_generation']) is not int or scope['test_scope_generation']<0:
        raise ValueError('invalid scope generation')
    update={k:copy.deepcopy(scope[k]) for k in SCOPE_KEYS};trial=copy.deepcopy(cfg);trial.update(update)
    validate_joint_test(trial);check_joint_test_target(trial,trial['test_hold_target_rad'])
    cfg.update(update)


def check_joint_test_target(cfg, q):
    if cfg.get('control_profile') != 'joint_test':
        return
    validate_joint_test(cfg)
    if time.time() >= cfg['test_expires_unix']:
        raise ValueError('临时关节测试配置已过期')
    q = finite_vector(q, 6, 'joint test target')
    center = np.asarray(cfg['test_center_rad'])
    limits = np.asarray(cfg['joint_limits_rad'])
    if np.any(q < limits[:, 0]) or np.any(q > limits[:, 1]) or np.max(np.abs(q[1:] - center[1:])) > math.radians(.05):
        raise ValueError('临时模式只允许 J1 小幅点动，其它关节保持测试起始位置')


def check_joint_test_feedback(cfg, q):
    if cfg.get('control_profile') != 'joint_test':return
    require_manual_commissioning(cfg)
    q=finite_vector(q,6,'joint test feedback');limits=np.asarray(cfg['joint_limits_rad'])
    if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):
        raise ValueError('实测姿态超出临时测试范围')


def disabled_enable_snapshot(device, cfg, allow_rebase=False):
    """Validate actual motor states and the current hold target before an enable request."""
    require_manual_commissioning(cfg)
    states = [device.get_driver_states(i) for i in range(1, 7)]
    # Motor enable bits arrive on lower-rate frames than joint-position feedback.
    if any(s is None or time.time()-s.timestamp > 1.0 for s in states):
        raise ValueError('需要六个关节的新鲜使能状态')
    flags = [bool(s.msg.foc_status.driver_enable_status) for s in states]
    joint = device.get_joint_angles()
    if joint is None or time.time()-joint.timestamp > cfg['feedback_timeout_s']:
        raise ValueError('需要新鲜的实测关节角度')
    q = finite_vector(joint.msg, 6, 'enable hold target')
    if allow_rebase and cfg.get('dynamic_test_scope') and not any(flags):
        check_manufacturer_position(cfg,q)
    else:
        limits = np.asarray(cfg['joint_limits_rad'])
        if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):
            raise ValueError('实测姿态超限，未发送使能或保持目标')
        if all(flags):check_joint_test_feedback(cfg,q)
        else:check_joint_test_target(cfg, q)
    if any(flags) and not all(flags):
        raise ValueError('部分关节已使能，未自动接管')
    return q.tolist(), flags


def require_manual_commissioning(cfg):
    if not cfg['commissioned'] or not cfg.get('commissioning_note', '').strip() or cfg.get('tool_configuration_id') == 'UNVERIFIED':
        raise ValueError('手动运动尚未验收；实机运动保持关闭')
    low = finite_vector(cfg.get('workspace_min_m'), 3, 'workspace_min_m')
    high = finite_vector(cfg.get('workspace_max_m'), 3, 'workspace_max_m')
    if np.any(low >= high):
        raise ValueError('invalid commissioned workspace')
    if cfg.get('control_profile') == 'joint_test':
        validate_joint_test(cfg)
        if time.time() >= cfg['test_expires_unix']:
            raise ValueError('临时关节测试配置已过期')


def rig_fingerprint(cfg):
    keys = ('robot_id', 'tool_configuration_id', 'joint_names', 'tcp_frame', 'tcp_offset_m_rad')
    fields = {k: cfg[k] for k in keys}
    if cfg.get('control_profile') == 'joint_test':
        if cfg.get('dynamic_test_scope'):
            fields.update({k:cfg[k] for k in ('control_profile','expected_usb_can_serial','test_expires_unix',
                'speed_percent','dynamic_test_scope','joint_test_session','manufacturer_joint_limits_rad')})
        else:
            fields.update({k: cfg[k] for k in ('control_profile','expected_usb_can_serial','test_center_rad',
                'test_expires_unix','joint_limits_rad','workspace_min_m','workspace_max_m','speed_percent')})
            fields['test_entry_reset_generation'] = cfg.get('test_entry_reset_generation')
            fields['test_entry_hold_generation'] = cfg.get('test_entry_hold_generation')
            fields['test_hold_target_rad'] = cfg.get('test_hold_target_rad')
    return hashlib.sha256(json.dumps(fields, sort_keys=True).encode()).hexdigest()


def measured_snapshot(store, cfg, require_stationary=False, allow_unverified_frame=False):
    live = store.snapshot()
    for key in ('joints', 'tcp'):
        item = live.get(key, {})
        if not item.get('fresh') or item.get('age', math.inf) > cfg['feedback_timeout_s']:
            raise ValueError('需要新鲜的实测关节和末端反馈：' + key)
    joint = live['joints']['msg']; mapping = dict(zip(joint.name, joint.position))
    q = finite_vector([mapping[n] for n in cfg['joint_names']], 6, 'measured joints')
    tcp = live['tcp']['msg']; p, r = tcp.pose.position, tcp.pose.orientation
    pose = finite_vector([p.x, p.y, p.z, r.x, r.y, r.z, r.w], 7, 'measured TCP')
    if abs(np.linalg.norm(pose[3:]) - 1) > .01:
        raise ValueError('invalid measured quaternion')
    frame = tcp.header.frame_id
    frame_verified=frame==cfg['tcp_frame'] or (not frame and cfg['allow_empty_feedback_frame'])
    if not frame_verified and not allow_unverified_frame:
        raise ValueError('末端反馈坐标系尚未确认')
    velocity = dict(zip(joint.name, joint.velocity))
    if require_stationary and (not all(n in velocity for n in cfg['joint_names']) or
                               max(abs(velocity[n]) for n in cfg['joint_names']) > .02):
        raise ValueError('请等待机械臂停稳且速度反馈有效')
    stamp = lambda msg: msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
    return dict(joints_rad=q.tolist(), tcp_xyz_xyzw=pose.tolist(), frame_id=frame, frame_verified=frame_verified,
                gripper_width_m=mapping.get(cfg['gripper_joint']), joint_source_timestamp_ns=stamp(joint),
                tcp_source_timestamp_ns=stamp(tcp), saved_wall_time_ns=time.time_ns(),
                receive_monotonic_ns=time.monotonic_ns())


def save_pose(cfg, name, snapshot):
    if not name.strip() or len(name)>64 or name in ('.','..') or any(c in '/\\' or ord(c)<32 for c in name):
        raise ValueError('位姿名称不能为空、超过64字或包含路径分隔符')
    finite_vector(snapshot['joints_rad'], 6, 'measured joints')
    finite_vector(snapshot['tcp_xyz_xyzw'], 7, 'measured TCP')
    record = dict(schema='piperx.saved-pose.v1', name=name, robot_id=cfg['robot_id'],
                  rig_fingerprint=rig_fingerprint(cfg), joint_names=cfg['joint_names'],
                  snapshot=snapshot, source='measured_feedback', hardware_validated=False,
                  units=dict(joints='rad', position='m', quaternion='xyzw'),
                  restore_gripper=False)
    if cfg.get('dynamic_test_scope'):record['test_scope_generation']=cfg.get('test_scope_generation',0)
    root = Path(cfg['pose_root']); root.mkdir(parents=True, exist_ok=True)
    path = root / ('pose_' + time.strftime('%Y%m%dT%H%M%S') + '_' + uuid.uuid4().hex[:8] + '.json')
    with path.open('x') as f:
        f.write(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False))
    return path


def read_pose(path, cfg):
    path = Path(path).expanduser().resolve(); root = Path(cfg['pose_root']).resolve()
    if path.parent != root:
        raise ValueError('saved pose must be in the configured pose directory')
    record = json.loads(path.read_text())
    if (record.get('schema') != 'piperx.saved-pose.v1' or record.get('source') != 'measured_feedback' or
            record.get('rig_fingerprint') != rig_fingerprint(cfg) or record.get('joint_names') != cfg['joint_names']):
        raise ValueError('保存位姿的机器人或工具配置不匹配')
    if cfg['commissioned'] and not record['snapshot'].get('frame_verified',False):
        raise ValueError('保存时坐标系尚未验收，请重新记录位置')
    if cfg.get('dynamic_test_scope') and record.get('test_scope_generation')!=cfg.get('test_scope_generation',0):
        raise ValueError('测试支撑起点已更新，请重新记录当前位置再预览返回')
    return finite_vector(record['snapshot']['joints_rad'], 6, 'saved joints')


def joint_plan(cfg, current, target):
    current = finite_vector(current, 6, 'current joints'); target = finite_vector(target, 6, 'target joints')
    limits = np.asarray(cfg['joint_limits_rad'])
    if np.any(current < limits[:, 0]) or np.any(current > limits[:, 1]) or np.any(target < limits[:, 0]) or np.any(target > limits[:, 1]):
        raise ValueError('joint position exceeds configured limits')
    check_joint_test_target(cfg, current)
    check_joint_test_target(cfg, target)
    distance = float(np.max(np.abs(target - current)))
    duration = max(.5, 1.5 * distance / cfg['max_joint_speed_rad_s'],
                   math.sqrt(6 * distance / cfg['max_joint_accel_rad_s2']))
    if duration > cfg['max_duration_s']:
        raise ValueError('return duration exceeds limit; move closer before previewing')
    plan = dict(schema='piperx.manual-joint-plan.v1', current_rad=current.tolist(), target_rad=target.tolist(),
                duration_seconds=duration, max_speed_rad_s=1.5 * distance / duration,
                max_accel_rad_s2=(6 * distance / duration) / duration,
                gripper='unchanged', collision_checked=False, hardware_validated=False)
    if cfg.get('stream_joint_plan'):
        plan['stream_hz'] = cfg['hz']
    else:
        n = max(2, int(math.ceil(duration * cfg['hz'])) + 1)
        t = np.linspace(0, duration, n)
        s = t / duration
        q = current + (3 * s ** 2 - 2 * s ** 3)[:, None] * (target - current)
        plan.update(time_seconds=t.tolist(), positions_rad=q.tolist())
    if cfg.get('dynamic_test_scope'):plan['test_scope_generation']=cfg['test_scope_generation']
    return plan


@contextlib.contextmanager
def manual_motion_lock(cfg):
    """Same motion lock as PEA plus both dataset locks, preventing mixed control."""
    from .pea_robot import motion_lock
    mapping = dict(rc3_output_root=cfg['rc3_output_root'], output_root=cfg['pea_output_root'])
    with motion_lock(mapping):
        yield


def _wait_jog_tracking(transport, cfg, expected, moving_axes, cancelled):
    """Pause point advancement while the selected joint catches up."""
    tolerance = cfg['joint_tracking_tolerance_rad']
    deadline = time.monotonic() + 1.25
    while True:
        actual = np.asarray(transport.sample()['joints_rad'])
        error = np.abs(actual - expected)
        outside = np.flatnonzero(error > tolerance)
        if not len(outside):
            return
        other = [i for i in outside if i not in moving_axes]
        if other or time.monotonic() >= deadline:
            joint = max(other or outside.tolist(), key=lambda i: error[i])
            label = '未选关节偏离保持角度' if other else '点动关节持续跟踪超差'
            raise ValueError(
                f'J{joint+1} {label}：目标 {math.degrees(expected[joint]):.3f}°，'
                f'实测 {math.degrees(actual[joint]):.3f}°，误差 {math.degrees(error[joint]):.3f}°'
            )
        transport.wait_until(min(deadline, time.monotonic() + .025), cancelled)


def _joint_plan_points(plan):
    if 'stream_hz' not in plan:
        yield from zip(plan['time_seconds'][1:], plan['positions_rad'][1:])
        return
    current = np.asarray(plan['current_rad'])
    target = np.asarray(plan['target_rad'])
    duration = plan['duration_seconds']
    index = 1
    while True:
        elapsed = min(index / plan['stream_hz'], duration)
        fraction = elapsed / duration
        blend = fraction * fraction * (3 - 2 * fraction)
        yield elapsed, current + blend * (target - current)
        if elapsed >= duration:
            return
        index += 1


def execute_joint_plan(transport, cfg, plan, latch, cancelled=lambda: False):
    require_manual_commissioning(cfg)
    generation = latch.check()
    start = transport.sample()
    if cfg.get('dynamic_test_scope') and plan.get('test_scope_generation')!=cfg['test_scope_generation']:
        raise ValueError('测试支撑起点已更新，请重新生成返回预览')
    is_return = cfg.get('integrated_control') is True and plan.get('operator_return') is True
    start_tolerance = math.radians(.03) if is_return else .015
    if np.max(np.abs(np.asarray(start['joints_rad']) - plan['current_rad'])) > start_tolerance:
        raise ValueError('起点已变化，请重新生成返回预览')
    deadline = time.monotonic()
    previous_t = 0
    moving_axes = None
    if cfg.get('operator_joint_jog') is True:
        moving_axes = set(np.flatnonzero(np.abs(np.asarray(plan['target_rad']) - plan['current_rad']) > 1e-9))
        if not moving_axes and is_return:
            return dict(reached=True, gripper_commanded=False)
        if len(moving_axes) != 1 and not is_return:
            raise ValueError('六轴面板每次只调一个关节')
    previous_q = np.asarray(plan['current_rad'])
    for t, q in _joint_plan_points(plan):
        if cancelled():
            raise InterruptedError('operator released motion control')
        latch.check(generation)
        if moving_axes is not None:
            _wait_jog_tracking(transport, cfg, previous_q, moving_axes, cancelled)
            # Keep the planned interval after a pause; do not rush skipped time.
            deadline = max(deadline, time.monotonic())
        else:
            sample = transport.sample()
            if np.max(np.abs(np.asarray(sample['joints_rad']) - previous_q)) > cfg['joint_tracking_tolerance_rad']:
                raise ValueError('joint tracking error exceeds limit')
        if cancelled():
            raise InterruptedError('operator released motion control')
        transport.command_joints(q)
        previous_q = np.asarray(q)
        deadline += t - previous_t; previous_t = t
        transport.wait_until(deadline, cancelled)
    end = time.monotonic() + 3
    consecutive = 0
    previous_stamp = None
    while time.monotonic() < end:
        if cancelled():
            raise InterruptedError('operator released before return verification')
        latch.check(generation)
        sample = transport.sample()
        error=np.abs(np.asarray(sample['joints_rad']) - plan['target_rad'])
        if moving_axes is not None:
            reached = all(value <= (cfg['return_tolerance_rad'] if axis in moving_axes else cfg['joint_tracking_tolerance_rad'])
                          for axis, value in enumerate(error))
        elif cfg.get('control_profile')=='joint_test':
            reached=error[0]<=cfg['return_tolerance_rad'] and np.max(error[1:])<=cfg['joint_tracking_tolerance_rad']
        else:
            reached = np.max(error) <= cfg['return_tolerance_rad']
        if sample['joint_source_timestamp_ns'] != previous_stamp:
            consecutive = consecutive + 1 if reached else 0
            previous_stamp = sample['joint_source_timestamp_ns']
        if consecutive >= 3:
            return dict(reached=True, gripper_commanded=False)
        transport.wait_until(time.monotonic() + 1 / cfg['hz'], cancelled)
    if moving_axes is not None:
        limits = [cfg['return_tolerance_rad'] if axis in moving_axes else cfg['joint_tracking_tolerance_rad']
                  for axis in range(len(error))]
        joint = int(np.argmax(error / limits))
        expected = math.degrees(plan['target_rad'][joint])
        actual = math.degrees(sample['joints_rad'][joint])
        raise ValueError(f'J{joint+1} 未确认到位：目标 {expected:.3f}°，实测 {actual:.3f}°')
    raise ValueError('返回未通过连续实测反馈确认')


class DriverSafety:
    """Driver operations kept separate from ROS so stop/reset semantics are testable."""
    def __init__(self, device, latch):
        self.device = device; self.latch = latch; self.gate = False

    def emergency_stop(self):
        self.latch.stop('platform electronic emergency stop')
        self.gate = False
        self.device.electronic_emergency_stop()
        return '电子急停已发送；该固件可能卸力并受重力下落，请支撑机械臂并现场确认。使能位不代表保持力矩。'

    def reset(self):
        self.device.reset()
        self.gate = False
        self.latch.clear()
        return '急停已解除，控制入口仍关闭；复位可能恢复保持力矩，请先维持支撑并观察。未额外发送电机使能。'
