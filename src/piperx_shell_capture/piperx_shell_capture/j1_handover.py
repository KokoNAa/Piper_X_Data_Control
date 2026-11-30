#!/usr/bin/env python3
"""Read the right PiPER-X pose and prepare a read-only handover preview."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time
import uuid

import yaml

from piperx_shell_capture import robot_control as control


ROOT = Path(__file__).resolve().parent
WS = Path.home() / 'agx_arm_ws'
PENDING = ROOT / 'pending.yaml'


def registered_serial():
    path = WS / 'rc3_capture_config/robot_mapping.json'
    identity = json.loads(path.read_text())['task_arm']
    if (identity.get('namespace'), identity.get('can_name')) != ('/right', 'can0'):
        raise ValueError('请登记右臂 USB-CAN。')
    return identity['usb_serial']


def check_host():
    if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('右臂交接需要本机 ROS 域 0')
    serial = Path('/sys/class/net/can0/device/../serial').read_text().strip()
    if serial != registered_serial():
        raise ValueError('can0 对应的适配器不是已核验的右臂')
    link = json.loads(subprocess.check_output(['ip', '-j', '-details', 'link', 'show', 'can0'], text=True))[0]
    info = link['linkinfo']['info_data']
    if 'UP' not in link['flags'] or info['state'] != 'ERROR-ACTIVE' or info['bittiming']['bitrate'] != 1000000:
        raise ValueError('右臂 can0 尚未处于正常通信状态')


def sample(accepted_modes=('0', '2'), *, allow_brief_speed_spikes=False):
    """Subscribe to feedback only. Retain a stationary window and reject stale source stamps."""
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState

    rclpy.init()
    node = rclpy.create_node('j1_handover_preflight', start_parameter_services=False)
    names = [f'joint{i}' for i in range(1, 7)]
    latest, rows = {}, []

    def stamp(msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def joints(msg):
        q = dict(zip(msg.name, msg.position))
        v = dict(zip(msg.name, msg.velocity))
        if all(n in q and n in v for n in names):
            row = (stamp(msg), [q[n] for n in names], [v[n] for n in names])
            rows.append(row)
            latest['joint'] = row

    def flange(msg):
        p = msg.pose.position
        latest['flange'] = (stamp(msg), [p.x, p.y, p.z])

    def diagnostic(key, msg):
        latest[key] = (stamp(msg), {s.name: {v.key: v.value for v in s.values} for s in msg.status})

    try:
        node.create_subscription(JointState, '/right/feedback/joint_states', joints, 10)
        node.create_subscription(PoseStamped, '/right/feedback/tcp_pose', flange, 10)
        for key in ('arm', 'motor', 'gripper'):
            node.create_subscription(DiagnosticArray, f'/right/feedback/{key}_status',
                                     lambda msg, key=key: diagnostic(key, msg), 10)
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.025)
        now = node.get_clock().now().nanoseconds
        for key, max_age in [('joint', .3), ('flange', .3), ('arm', 1.), ('motor', 1.), ('gripper', 1.)]:
            if key not in latest or not 0 <= (now - latest[key][0]) / 1e9 <= max_age:
                raise ValueError(f'右臂 {key} 实测反馈缺失或过期')
        if len({row[0] for row in rows}) < 100:
            raise ValueError('实测关节时间戳更新不足')
        if any(not math.isfinite(v) for row in rows for v in row[2]):
            raise ValueError('机械臂尚未停稳')
        differences = [max(a) - min(a) for a in zip(*(row[1] for row in rows))]
        if any(not math.isfinite(d) or d > math.radians(.03) for d in differences):
            raise ValueError('关节角在采样窗口内有变化')
        speed_spikes = [sum(abs(v) > .02 for v in axis) for axis in zip(*(row[2] for row in rows))]
        if max(speed_spikes) and (not allow_brief_speed_spikes or
                                  max(differences) > math.radians(.005) or
                                  max(speed_spikes) > len(rows) * .05):
            raise ValueError('机械臂尚未停稳')
        arm = latest['arm'][1]['arm']
        if (arm['arm_status'] != '0' or arm['err_status'] != '0' or arm['motion_status'] != '0'
                or arm['teach_status'] not in ('0', '2') or arm['ctrl_mode'] not in accepted_modes):
            raise ValueError(f'当前模式不适于开始受限交接：{arm}')
        motors = [latest['motor'][1][name]['enabled'] for name in names]
        if motors not in [['true'] * 6, ['false'] * 6]:
            raise ValueError('检测到部分关节使能')
        gripper = latest['gripper'][1]['gripper']
        if any(gripper.get(k) != 'false' for k in ('voltage_too_low','motor_overheating','driver_overcurrent',
                                                   'driver_overheating','sensor_status','driver_error_status')):
            raise ValueError('夹爪反馈报告异常')
        commands = ('joint_states','move_j','move_p','move_l','move_c','move_js','move_mit','move_cpv')
        if any(node.count_publishers('/right/control/' + name) for name in commands):
            raise ValueError('检测到其它右臂命令发布进程')
        return {'joints_rad': latest['joint'][1], 'flange_xyz_m': latest['flange'][1],
                'mode': arm['ctrl_mode'], 'motion_mode': arm['mode_feedback'], 'teach_status': arm['teach_status'],
                'motors_enabled': motors[0] == 'true', 'joint_samples': len(rows)}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def make_preview_config(readback):
    cfg = control.load_control_config(WS / 'robot_control_config/hardware.yaml')
    q, xyz = readback['joints_rad'], readback['flange_xyz_m']
    factory = [list(bounds) for bounds in control.PIPER_X_FACTORY_LIMITS]
    width = math.radians(.25)
    session = uuid.uuid4().hex
    cfg.update(commissioned=False, control_profile='joint_test', dynamic_test_scope=True,
               joint_test_session=session, handover_hold_only=True,
               commissioning_note='Read-only preview. Normal handover has not been validated.',
               tool_configuration_id='original_gripper_FLANGE_reference_joint_test',
               expected_usb_can_serial=registered_serial(), tcp_offset_m_rad=[0.] * 6, allow_empty_feedback_frame=False,
               manufacturer_joint_limits_rad=factory, test_center_rad=list(q), test_hold_target_rad=list(q),
               joint_limits_rad=[[max(lo, x - width), min(hi, x + width)] for (lo, hi), x in zip(factory, q)],
               workspace_min_m=[p - .01 for p in xyz], workspace_max_m=[p + .01 for p in xyz],
               test_scope_generation=0, test_expires_unix=0.,
               speed_percent=1, max_joint_speed_rad_s=.005, max_joint_accel_rad_s2=.02,
               joint_tracking_tolerance_rad=math.radians(.12), return_tolerance_rad=math.radians(.03),
               pose_root=str(Path.home() / 'piperx_robot_control' / ('right_j1_' + session) / 'poses'))
    control.check_manufacturer_position(cfg, q)
    control.validate_joint_test(cfg)
    return cfg


def save_config(cfg, path):
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    with temporary.open('x', encoding='utf-8') as target:
        yaml.safe_dump(cfg, target, allow_unicode=True, sort_keys=False)
    try:
        control.load_control_config(temporary)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command')
    commands.add_parser('preview', help='只读检查并保存禁止使能的预案')

    # Keep the previous command syntax so old invocations fail before opening CAN.
    confirmed = commands.add_parser('prepare-confirmed')
    confirmed.add_argument('--onsite-confirmed', action='store_true')
    driver = commands.add_parser('hold-driver')
    driver.add_argument('config', type=Path)
    driver.add_argument('--owner', help=argparse.SUPPRESS)
    commands.add_parser('panel').add_argument('config', type=Path)
    args = parser.parse_args(argv)
    if args.command not in (None, 'preview'):
        parser.error('依赖电子急停的旧交接入口已停用。当前仅支持 preview，只读六轴反馈。')

    check_host()
    readback = sample()
    save_config(make_preview_config(readback), PENDING)
    print(json.dumps({'configuration': str(PENDING), 'onsite_confirmed': False,
                      'hold_only': True, 'readback': readback}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
