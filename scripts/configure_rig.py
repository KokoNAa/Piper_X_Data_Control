#!/usr/bin/env python3
"""Create local settings and register explicitly identified PiPER-X devices."""
import argparse
import json
import math
from pathlib import Path
import re
import shutil
import tempfile

import yaml

from piperx_shell_capture.cli import generate_plan, parser as capture_parser
from piperx_shell_capture.robot_control import PIPER_X_FACTORY_LIMITS, load_control_config


ROOT = Path(__file__).resolve().parents[1]
TEMPLATES = ROOT / 'src/piperx_shell_capture/config'
RC3 = ROOT / 'rc3_capture_config'
CONTROL = ROOT / 'robot_control_config'
PEA = ROOT / 'pea_capture_config'


def write(path, contents):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile('w', dir=path.parent, delete=False) as tmp:
        tmp.write(contents)
    Path(tmp.name).replace(path)


def local_defaults():
    for source, dest in (
        ('rc3_hardware.yaml', RC3 / 'hardware.yaml'),
        ('robot_control.yaml', CONTROL / 'hardware.yaml'),
        ('pea_hardware.yaml', PEA / 'hardware.yaml'),
        ('pea_left_hardware.yaml', PEA / 'left_hardware.yaml'),
    ):
        if not dest.exists():
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(TEMPLATES / source, dest)
    plan = RC3 / 'collection_plan_48.jsonl'
    if not plan.exists():
        generate_plan(capture_parser('rc3').parse_args([
            'plan', str(plan), '--split', 'train', '--development-layouts', '2']))
    target = ROOT / 'quest_collection/strategies/fastwam_towel_fold.json'
    if not target.exists():
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / 'strategies/fastwam_towel_fold.json', target)


def adapters():
    items = {}
    for path in sorted(Path('/sys/class/net').iterdir()):
        try:
            if path.joinpath('type').read_text().strip() != '280':
                continue
            serial = path.joinpath('device/../serial').read_text().strip()
        except OSError:
            continue
        if serial and serial in items:
            raise ValueError('检测到重复的 USB-CAN 序列号。')
        if serial:
            items[serial] = path.name
    return items


def configure(args):
    local_defaults()
    found = adapters()
    mapping = RC3 / 'robot_mapping.json'
    if args.right_can:
        if args.right_can not in found or (args.left_can and args.left_can not in found):
            raise ValueError('请使用 devices 命令显示的 USB-CAN 序列号。')
        if args.right_can == args.left_can:
            raise ValueError('左右臂需要两个不同的 USB-CAN 适配器。')
        if mapping.exists():
            old = json.loads(mapping.read_text())
            old_left = [item['usb_serial'] for item in old.get('standby_arms', [])]
            if args.right_can != old['task_arm']['usb_serial'] or (args.left_can and old_left and old_left != [args.left_can]):
                raise ValueError('已有左右臂登记。更换适配器时先确认现场身份，并归档原映射和控制配置。')
            if not args.left_can and old_left:
                args.left_can = old_left[0]
        if args.left_can and not (CONTROL / 'left_control.yaml').exists():
            cfg = base_control('left', args.left_can)
            write(CONTROL / 'left_control.yaml', yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))
        rig = {'schema': 'piperx.capture-rig.v1',
               'task_arm': {'namespace': '/right', 'can_name': 'can0', 'usb_serial': args.right_can},
               'standby_arms': [{'usb_serial': args.left_can}] if args.left_can else [],
               'verified_by': 'operator physical USB-CAN identification', 'motion_commissioned': False}
        write(mapping, json.dumps(rig, indent=2) + '\n')
    elif args.left_can:
        raise ValueError('登记左臂时请同时指定右臂序列号。')
    if args.camera:
        path = RC3 / 'realsense.yaml'
        profile = yaml.safe_load(path.read_text()) if path.is_file() else {
            'schema': 'piperx.realsense.v1', 'color_profile': '640x480x30', 'cameras': {}}
        for role, model, serial in args.camera:
            if (role not in ('fixed', 'left', 'right') or model not in ('D405', 'D435', 'D435I', 'D435IF')
                    or not re.fullmatch(r'[0-9]+', serial)):
                raise ValueError('相机参数格式为 --camera fixed|left|right D405|D435|D435I|D435IF 序列号')
            profile.setdefault('cameras', {})[role] = {'model': model, 'serial': serial}
        serials = [c['serial'] for c in profile['cameras'].values()]
        if len(set(serials)) != len(serials):
            raise ValueError('不同视角需要不同相机序列号。')
        write(path, yaml.safe_dump(profile, sort_keys=False))


def base_control(side, serial):
    cfg = yaml.safe_load((TEMPLATES / 'robot_control.yaml').read_text())
    port = 'can0' if side == 'right' else 'can1'
    cfg.update(namespace='/' + side, robot_id=f'piperx_{side}_{port}', can_port=port,
               expected_usb_can_serial=serial, tcp_frame=f'{side}/base_link',
               pose_root=f'~/piperx_robot_control/{side}_poses', control_profile='manual',
               integrated_control=False, operator_joint_jog=False)
    return cfg


def commission(args):
    mapping = RC3 / 'robot_mapping.json'
    if not mapping.is_file():
        raise ValueError('请先登记左右臂 USB-CAN。')
    rig = json.loads(mapping.read_text())
    arms = [('right', rig['task_arm']['usb_serial'])]
    if rig['standby_arms']:
        arms.append(('left', rig['standby_arms'][0]['usb_serial']))
    serial = dict(arms).get(args.arm)
    if not serial or serial not in adapters():
        raise ValueError('所选机械臂尚未登记或 USB-CAN 未连接。')
    box = args.workspace_mm
    if (not all(math.isfinite(x) for x in box) or any(box[i] >= box[i+3] for i in range(3))
            or (args.quest and any(not 10 < box[i+3]-box[i] <= 550 for i in range(3)))):
        raise ValueError('请输入有效的实测工作区。Quest 每个方向需要大于 10 mm 且不超过 550 mm。')
    cfg = base_control(args.arm, serial)
    limits = [row[:] for row in PIPER_X_FACTORY_LIMITS]
    cfg.update(commissioned=True, commissioning_note=args.note, tool_configuration_id=args.tool_id,
               workspace_min_m=[x/1000 for x in box[:3]], workspace_max_m=[x/1000 for x in box[3:]],
               joint_limits_rad=limits, manufacturer_joint_limits_rad=limits,
               integrated_control=True, operator_joint_jog=True, dynamic_test_scope=False,
               max_joint_speed_rad_s=.005, max_joint_accel_rad_s2=.02, speed_percent=1,
               joint_tracking_tolerance_rad=math.radians(.12), return_tolerance_rad=math.radians(.03),
               jog_motor_velocity_limits_rad_s=[3.] * 6, jog_motor_acceleration_limits_rad_s2=[5.] * 6,
               quest_enabled=args.quest, quest_left_enabled=args.quest and args.arm == 'left')
    target = CONTROL / ('integrated_right.yaml' if args.arm == 'right' else 'left_control.yaml')
    with tempfile.TemporaryDirectory() as temp:
        data = yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False)
        check = Path(temp) / 'control.yaml'
        check.write_text(data)
        from piperx_shell_capture.robot_control import require_manual_commissioning
        require_manual_commissioning(load_control_config(check))
        write(target, data)
    print(f'已生成 {target}。请在工作台重新连接并核对关节与末端反馈。')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='action', required=True)
    sub.add_parser('init')
    sub.add_parser('devices')
    bind = sub.add_parser('configure')
    bind.add_argument('--right-can')
    bind.add_argument('--left-can')
    bind.add_argument('--camera', nargs=3, action='append', metavar=('ROLE', 'MODEL', 'SERIAL'))
    ctl = sub.add_parser('commission')
    ctl.add_argument('--arm', choices=('right', 'left'), required=True)
    ctl.add_argument('--workspace-mm', nargs=6, type=float, required=True)
    ctl.add_argument('--tool-id', required=True)
    ctl.add_argument('--note', required=True, help='现场核对记录')
    ctl.add_argument('--quest', action='store_true')
    args = p.parse_args()
    if args.action == 'init':
        local_defaults()
    elif args.action == 'devices':
        print(json.dumps(adapters(), indent=2))
    elif args.action == 'configure':
        configure(args)
    else:
        commission(args)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc))
