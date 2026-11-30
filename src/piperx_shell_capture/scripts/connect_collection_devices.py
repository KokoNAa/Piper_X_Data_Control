#!/usr/bin/env python3
"""Connect the verified capture rig; never enables or moves motors."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


class ConnectionError(RuntimeError):
    pass


CAN_BITRATE = 1000000
CAN_SWAP_NAME = 'piper_can_swap'
IP = '/usr/sbin/ip'
SUDO = '/usr/bin/sudo'


def processes():
    result = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            args = (entry / 'cmdline').read_bytes().decode().strip('\0').split('\0')
            result.append((int(entry.name), args))
        except (OSError, UnicodeError):
            continue
    return result


def alive(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().split()[2] != 'Z'
    except FileNotFoundError:
        return False


def usb_serial(interface):
    try:
        return (Path('/sys/class/net') / interface / 'device' / '..' / 'serial').read_text().strip()
    except OSError as exc:
        raise ConnectionError('无法读取 USB-CAN 序列号：' + interface) from exc


def can_interfaces():
    return json.loads(subprocess.check_output(
        [IP, '-j', '-d', 'link', 'show', 'type', 'can'], text=True))


def can_link(identity_path=None, links=None, *, allow_renamed=False):
    if links is None:
        links = can_interfaces()
    if identity_path is not None and Path(identity_path).exists():
        try:
            identity = json.loads(Path(identity_path).read_text())
            active = identity['task_arm']
            standby = identity.get('standby_arms', [])
            if (identity['schema'] != 'piperx.capture-rig.v1' or active['namespace'] != '/right'
                    or active['can_name'] != 'can0' or not isinstance(active['usb_serial'], str)
                    or not active['usb_serial'] or not isinstance(standby, list)):
                raise ValueError('invalid identity')
            allowed = [active['usb_serial']] + [x['usb_serial'] for x in standby]
            if any(not isinstance(x, str) or not x for x in allowed) or len(set(allowed)) != len(allowed):
                raise ValueError('duplicate or invalid serial')
        except (ValueError, KeyError, TypeError) as exc:
            raise ConnectionError('机械臂身份配置无效，请核对 robot_mapping.json') from exc
        attached = [(link, usb_serial(link['ifname'])) for link in links]
        if any(serial not in allowed for _, serial in attached):
            raise ConnectionError('检测到未登记的 USB-CAN，连接未接管任何机械臂')
        matches = [link for link, serial in attached if serial == active['usb_serial']]
        if len(matches) != 1:
            raise ConnectionError('未找到唯一的已确认任务臂 USB-CAN，请核对接线')
        if not allow_renamed and matches[0]['ifname'] != active['can_name']:
            raise ConnectionError('任务臂接口编号已变化，不能沿用 can0；请按序列号重新核对接口后再连接')
        return matches[0]
    if len(links) != 1 or links[0]['ifname'] != 'can0':
        raise ConnectionError('请连接此前配置的右臂 USB-CAN。此入口仅支持一个已确认的 can0；多臂接入需先核对接口。')
    return links[0]


def can_ready(link):
    data = link.get('linkinfo', {}).get('info_data', {})
    return ('UP' in link.get('flags', [])
            and data.get('bittiming', {}).get('bitrate') == CAN_BITRATE
            and data.get('state') not in ('BUS-OFF', 'STOPPED'))


def collection_can_links(identity_path, *, allow_renamed=False):
    links = can_interfaces()
    right = can_link(identity_path, links, allow_renamed=allow_renamed)
    result = {'can0': right}
    left_path = Path.home() / 'agx_arm_ws/robot_control_config/left_control.yaml'
    if left_path.is_file():
        from piperx_shell_capture.robot_control import load_control_config
        cfg = load_control_config(left_path)
        left = [link for link in links if usb_serial(link['ifname']) == cfg['expected_usb_can_serial']]
        if (cfg['namespace'] != '/left' or len(left) > 1 or
                (not allow_renamed and left and left[0]['ifname'] != 'can1')):
            raise ConnectionError('左臂 USB-CAN 与 can1 的绑定不一致，请核对适配器接线。')
        if left:
            if left[0]['ifindex'] == right['ifindex']:
                raise ConnectionError('左右臂登记为同一个 USB-CAN，已停止连接。')
            result['can1'] = left[0]
    return result


def graphical_session():
    return bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')) and Path('/usr/bin/zenity').is_file()


def authenticate_can(script_dir):
    if subprocess.run([SUDO, '-n', '-v'], capture_output=True).returncode == 0:
        return
    if graphical_session():
        env = dict(os.environ, SUDO_ASKPASS=str(script_dir / 'can_password_prompt.sh'))
        result = subprocess.run([SUDO, '-A', '-v'], env=env)
    elif sys.stdin.isatty():
        result = subprocess.run([SUDO, '-v'])
    else:
        raise ConnectionError('需要管理员授权。请在 Ubuntu 桌面打开数据采集工作台。')
    if result.returncode:
        raise ConnectionError('管理员授权未完成，CAN 配置已取消。')


def can_rename_steps(links):
    if all(link['ifname'] == name for name, link in links.items()):
        return []
    if links.keys() != {'can0', 'can1'} or any('UP' in link.get('flags', []) for link in links.values()):
        raise ConnectionError('CAN 编号与已登记序列号不符。仅在两个已登记接口均关闭时恢复编号。')
    right, left = links['can0']['ifname'], links['can1']['ifname']
    if (right, left) == ('can1', 'can0'):
        if (Path('/sys/class/net') / CAN_SWAP_NAME).exists():
            raise ConnectionError('CAN 临时接口名已被占用，已停止恢复。')
        return [('can0', CAN_SWAP_NAME), ('can1', 'can0'), (CAN_SWAP_NAME, 'can1')]
    if (right, left) == ('can1', CAN_SWAP_NAME):
        return [('can1', 'can0'), (CAN_SWAP_NAME, 'can1')]
    if (right, left) == ('can0', CAN_SWAP_NAME):
        return [(CAN_SWAP_NAME, 'can1')]
    raise ConnectionError('CAN 接口名称异常，请核对适配器。')


def can_pending(links):
    return {name for name, link in links.items() if link['ifname'] != name or not can_ready(link)}


def read_only_can_running(script_dir):
    entry = str(script_dir / 'read_only_feedback.py')
    return any(entry in args for _, args in processes())


def activate_can_links(identity_path, script_dir, owned):
    previous = collection_can_links(identity_path, allow_renamed=True)
    renames = can_rename_steps(previous)
    pending = can_pending(previous)
    if not pending:
        return previous, []
    if recording_active():
        raise ConnectionError('正在录制，已跳过 CAN 配置。')
    if pending & owned() or (renames and read_only_can_running(script_dir)):
        raise ConnectionError('需要恢复的 CAN 接口已有控制驱动，请先检查接线和供电。')
    if renames:
        print('正在按 USB 序列号恢复左右臂 CAN 编号。', flush=True)
    print('正在启用 CAN 通信：' + '、'.join(sorted(pending)), flush=True)
    authenticate_can(script_dir)
    current = collection_can_links(identity_path, allow_renamed=True)
    if (current.keys() != previous.keys() or
            any((current[name]['ifindex'], current[name]['ifname']) !=
                (previous[name]['ifindex'], previous[name]['ifname']) for name in previous)):
        raise ConnectionError('授权期间 USB-CAN 接口变化，请检查接线后重新打开工作台。')
    renames = can_rename_steps(current)
    pending = sorted(can_pending(current))
    if not pending:
        return current, []
    if recording_active() or set(pending) & owned() or (renames and read_only_can_running(script_dir)):
        raise ConnectionError('授权后检测到录制或控制驱动，已取消 CAN 配置。')
    commands = [f'link set dev {old} name {new}' for old, new in renames]
    for name in pending:
        if 'UP' in current[name].get('flags', []):
            commands.append(f'link set dev {name} down')
        commands.append(f'link set dev {name} up type can bitrate {CAN_BITRATE}')
    result = subprocess.run([SUDO, '-n', IP, '-batch', '-'], text=True,
                            input='\n'.join(commands) + '\n', capture_output=True)
    if result.returncode:
        message = result.stderr.strip() or '请检查 USB-CAN 接线及管理员权限。'
        raise ConnectionError('CAN 启动失败：' + message)
    current = collection_can_links(identity_path)
    if any(name not in current or not can_ready(current[name]) for name in pending):
        raise ConnectionError('CAN 未能启用，请检查 USB-CAN 接线与供电。')
    actions = [dict(action='rename_can', previous=old, interface=new) for old, new in renames]
    actions.extend(dict(action='activate_can', interface=name, ifindex=current[name]['ifindex']) for name in pending)
    return current, actions


def recording_active():
    found = processes()
    if any(('piperx_shell_capture.rc3' in args or 'piperx_shell_capture.pea_cli' in args or
                any(Path(arg).name in ('rc3_capture', 'shell_capture', 'pea_capture') for arg in args if arg)) and
               any(mode in args for mode in ('record', 'record-plan'))
               for _, args in found):
        return True
    if not any(Path(arg).name in ('quest_right_follow_trial.py', 'quest_dual_follow.py')
               for _, args in found for arg in args if arg):
        return False
    for path in (Path.home() / 'agx_arm_ws/quest_collection/episodes').glob('*/episode.json'):
        try:
            if json.loads(path.read_text()).get('status') == 'recording':
                return True
        except FileNotFoundError:
            continue
    return False


def stop_owned(pids):
    for pid in pids:
        if alive(pid):
            os.kill(pid, signal.SIGTERM)
    deadline = time.monotonic() + 12
    while any(alive(pid) for pid in pids) and time.monotonic() < deadline:
        time.sleep(.1)
    if any(alive(pid) for pid in pids):
        raise ConnectionError('原有设备进程尚未退出，已停止重连以免重复占用。请查看设备日志。')


class LiveCheck:
    def __init__(self, config):
        from piperx_shell_capture.platform_live import LiveStore, ROSReader
        self.config = config
        self.store = LiveStore()
        self.reader = ROSReader(config, self.store, include_left=not config['simulated'])

    def sample(self, seconds, early=False):
        end = time.monotonic() + seconds
        snapshot = {}
        while time.monotonic() < end:
            time.sleep(.1)
            snapshot = self.store.snapshot()
            if early and not self.missing(snapshot):
                break
        return snapshot

    def missing(self, snapshot):
        return [key for key, spec in self.config['streams'].items()
                if spec['required'] and
                (not snapshot.get(key, {}).get('fresh') or
                 snapshot.get(key, {}).get('hz', 0) < spec.get('min_hz', 0))]

    def close(self):
        self.reader.close()


def integrated_drivers(found, arm='right'):
    entry = str(Path.home() / 'agx_arm_ws/right_j1_handover/operator_panel.py')
    result = []
    for pid, args in found:
        if not (entry in args and '--integrated' in args and 'driver' in args
                and 'piperx_shell_capture.robot_control_driver' in args):
            continue
        if '--arm' in args:
            index = args.index('--arm')
            if args.count('--arm') != 1 or index+1 == len(args):
                continue
            actual = args[index+1]
        else:
            actual = 'right'
        if actual == arm:
            result.append(pid)
    return result


def safe_processes(script_dir):
    found = processes()
    integrated = integrated_drivers(found)
    known = set(integrated) | set(integrated_drivers(found, 'left'))
    unsafe = [pid for pid, args in found
              if pid not in known and ('piperx_shell_capture.robot_control_driver' in args
                  or any(Path(arg).name in ('agx_arm_ctrl_single_node', 'agx_arm_ctrl_single_node.py', 'robot_control_driver.py')
                         for arg in args if arg))]
    if unsafe:
        raise ConnectionError('检测到其他机械臂控制驱动。为避免改变已有控制状态，本入口不接管它，请先核对驱动。')
    feedback = [pid for pid, args in found
                if str(script_dir / 'read_only_feedback.py') in args
                and 'can_port:=can0' in args and '__ns:=/right' in args]
    cameras = [pid for pid, args in found if str(script_dir / 'start_cameras.py') in args]
    if len(feedback) + len(integrated) > 1 or len(cameras) > 1:
        raise ConnectionError('检测到重复设备进程，请先处理重复进程后再连接。')
    return feedback, cameras


def integrated_can_ports(script_dir):
    safe_processes(script_dir)
    found = processes()
    return {port for side, port in (('right', 'can0'), ('left', 'can1')) if integrated_drivers(found, side)}


def start_left_feedback(links, script_dir, log_dir):
    if 'can1' not in links:
        print('左臂 CAN 未连接。已识别的右臂可继续使用。', flush=True)
        return None
    found = processes()
    integrated = integrated_drivers(found, 'left')
    feedback = [pid for pid, args in found if str(script_dir / 'read_only_feedback.py') in args
                and 'can_port:=can1' in args and '__ns:=/left' in args]
    if len(integrated) + len(feedback) > 1:
        raise ConnectionError('检测到重复的左臂反馈驱动，请先关闭重复进程。')
    if integrated:
        return None
    from piperx_shell_capture.robot_control import load_control_config
    cfg = load_control_config(Path.home() / 'agx_arm_ws/robot_control_config/left_control.yaml')
    wants_integrated = cfg['commissioned'] and cfg.get('integrated_control') and cfg.get('operator_joint_jog')
    if feedback and not wants_integrated:
        return None
    if recording_active():
        raise ConnectionError('正在录制，已跳过左臂反馈驱动启动。')
    if wants_integrated:
        stop_owned(feedback)
        service = launch_service(script_dir, 'start_integrated_control_driver.sh', log_dir,
                                 'left_control_feedback', ['--arm', 'left'])
        return dict(action='start_left_integrated_feedback', **service)
    service = launch_service(script_dir, 'read_only_driver.sh', log_dir, 'left_feedback', ['can1', 'left'])
    return dict(action='start_left_read_only_feedback', **service)


def launch_service(script_dir, script, log_dir, label, arguments):
    path = log_dir / f'{label}_{time.time_ns()}.log'
    env = os.environ.copy()
    env['ROS_LOCALHOST_ONLY'] = '1'
    with path.open('ab') as stream:
        child = subprocess.Popen(['bash', str(script_dir / script), *arguments],
                                 env=env, stdin=subprocess.DEVNULL,
                                 stdout=stream, stderr=subprocess.STDOUT,
                                 close_fds=True, start_new_session=True)
    return dict(pid=child.pid, log=str(path))


def verify_cameras(config_path, script_dir):
    import yaml
    if not config_path.is_file():
        return []
    config = yaml.safe_load(config_path.read_text())
    if config.get('schema') != 'piperx.realsense.v1':
        raise ConnectionError('相机配置格式不正确。')
    roles = config.get('cameras', {})
    if not roles or set(roles) - {'fixed', 'left', 'right'}:
        raise ConnectionError('相机角色须为 fixed、left 或 right。')
    devices = json.loads(subprocess.check_output(
        [sys.executable, str(script_dir / 'start_cameras.py'), '--list'],
        text=True, timeout=15))
    serials = {device['serial'] for device in devices}
    return [role for role, cfg in roles.items() if cfg.get('serial') in serials]


def connect(config, config_path, script_dir, log_dir, check_only, can_only=False):
    if config['schema'] != 'piperx.rc3.config.v1':
        raise ConnectionError('此入口仅支持 RC3 采集配置。')
    if config['simulated']:
        print('模拟采集配置：跳过全部真机连接。', flush=True)
        return dict(simulated=True, actions=[], robot_commands_sent=0)
    if config.get('arm') != 'right':
        raise ConnectionError('此入口仅用于此前确认的右臂，请勿直接用于其他机械臂。')
    identity_path = config_path.with_name('robot_mapping.json')
    feedback, cameras = safe_processes(script_dir)
    if check_only:
        links, actions = collection_can_links(identity_path), []
    else:
        links, actions = activate_can_links(identity_path, script_dir, lambda: integrated_can_ports(script_dir))
    link = links['can0']
    states = {name: can_ready(interface) for name, interface in links.items()}
    if can_only:
        return dict(can_ready=states['can0'], can_interfaces=states, missing=[], actions=actions,
                    robot_commands_sent=0)
    if not check_only:
        left = start_left_feedback(links, script_dir, log_dir)
        if left:
            actions.append(left)
    integrated = integrated_drivers(processes())
    wants_integrated = (Path.home() / 'agx_arm_ws/robot_control_config/integrated_right.yaml').is_file()
    start_integrated = wants_integrated and not integrated
    check = LiveCheck(config)
    try:
        snapshot = check.sample(2.5)
        missing = check.missing(snapshot)
        if check_only:
            if 'can1' in links and not snapshot.get('left_joints', {}).get('fresh'):
                missing.append('left_joints')
            return dict(can_ready=can_ready(link), can_interfaces=states, missing=missing, actions=[],
                        live={key: {k: v for k, v in item.items() if k != 'msg'}
                              for key, item in snapshot.items()}, robot_commands_sent=0)
        if integrated and (not can_ready(link) or 'joints' in missing):
            raise ConnectionError('已接入整合的右臂控制驱动，但当前反馈异常。请检查接线和供电。')
        if missing or start_integrated:
            if recording_active():
                raise ConnectionError('正在录制数据，连接服务未做任何重启。请先结束并保存本条，再重新打开入口。')
            restart_feedback = 'joints' in missing or start_integrated
            if restart_feedback:
                stop_owned(feedback)
                if start_integrated:
                    service = launch_service(script_dir, 'start_integrated_control_driver.sh', log_dir, 'control_feedback', [])
                    actions.append(dict(action='start_integrated_control_feedback', **service))
                else:
                    service = launch_service(script_dir, 'read_only_driver.sh', log_dir, 'feedback', ['can0', 'right'])
                    actions.append(dict(action='start_read_only_feedback', **service))
        camera_roles = ['fixed', 'right']
        camera_config = config_path.with_name('realsense.yaml')
        if camera_config.is_file():
            import yaml
            if 'left' in yaml.safe_load(camera_config.read_text()).get('cameras', {}):
                camera_roles.append('left')
        if any(not snapshot.get(f'{role}_rgb', {}).get('fresh') for role in camera_roles):
            if recording_active():
                raise ConnectionError('正在录制，已跳过相机重连。')
            roles = verify_cameras(camera_config, script_dir)
            if roles and any(not snapshot.get(f'{role}_rgb', {}).get('fresh') for role in roles):
                # Only stop the known supervisor; it shuts down its own children.
                if not cameras:
                    unmanaged = [pid for pid, args in processes()
                                 if any(Path(arg).name == 'realsense2_camera_node'
                                        for arg in args if arg)]
                    if unmanaged:
                        raise ConnectionError('相机被其他驱动使用，本入口不会关闭它。请先核对相机程序。')
                print('正在连接相机 ' + '、'.join(roles), flush=True)
                stop_owned(cameras)
                service = launch_service(script_dir, 'start_cameras.sh', log_dir,
                                         'cameras', ['--config', str(camera_config), '--roles', *roles])
                actions.append(dict(action='start_cameras', **service))
        if actions:
            snapshot = check.sample(12, early=True)
            missing = check.missing(snapshot)
        if 'can1' in links and not snapshot.get('left_joints', {}).get('fresh'):
            missing.append('left_joints')
        report = dict(can_ready=can_ready(link), can_interfaces=states, missing=missing, actions=actions,
                      live={key: {k: v for k, v in item.items() if k != 'msg'}
                            for key, item in snapshot.items()}, robot_commands_sent=0)
        if missing:
            (log_dir / 'latest_connection.json').write_text(json.dumps(report, indent=2) + '\n')
            raise ConnectionError('以下数据仍未在线：' + '、'.join(missing) + '。详细日志：' + str(log_dir))
        print('连接成功：右臂 %.0f Hz，固定相机 %.1f FPS，腕部相机 %.1f FPS。' % (
            snapshot['joints']['hz'], snapshot['fixed_rgb']['hz'], snapshot['right_rgb']['hz']), flush=True)
        return report
    finally:
        check.close()


def open_platform(config_path, unknown, log_dir):
    existing = [pid for pid, args in processes() if 'piperx_shell_capture.platform_gui' in args]
    if existing:
        print('采集平台已在运行，请切回原窗口；连接恢复后画面与关节会自动更新。', flush=True)
        return
    with (log_dir / 'platform.log').open('ab') as stream:
        subprocess.Popen([sys.executable, '-m', 'piperx_shell_capture.platform_gui',
                          '--config', str(config_path), *unknown],
                         stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                         close_fds=True, start_new_session=True)
    print('已打开 RC3 采集平台。', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path.home() / 'agx_arm_ws/rc3_capture_config/hardware.yaml')
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--can-only', action='store_true')
    parser.add_argument('--desktop', action='store_true')
    parser.add_argument('--launch-platform', action='store_true')
    args, unknown = parser.parse_known_args()
    if unknown and not args.launch_platform:
        parser.error('Unknown arguments: ' + ' '.join(unknown))
    from piperx_shell_capture.core import load_config
    config_path = args.config.expanduser().resolve()
    config = load_config(config_path)
    log_dir = Path.home() / 'agx_arm_ws/logs/collection_platform/devices'
    log_dir.mkdir(parents=True, exist_ok=True)
    lock_dir = Path.home() / '.cache/piperx_collection'
    lock_dir.mkdir(parents=True, exist_ok=True)
    status = 0
    with (lock_dir / 'devices.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('另一窗口正在连接设备，请等待该窗口完成。', flush=True)
            return 0
        try:
            report = connect(config, config_path, Path(__file__).resolve().parent,
                             log_dir, args.check_only, args.can_only)
            if not args.check_only:
                report['status'] = 'simulated' if config['simulated'] else 'connected'
                report['saved_at_unix'] = time.time()
                (log_dir / 'latest_connection.json').write_text(json.dumps(report, indent=2) + '\n')
            else:
                print(json.dumps(report, ensure_ascii=False, indent=2))
                status = 2 if report.get('missing') or report.get('can_ready') is False else 0
            if args.can_only and not args.check_only:
                print(json.dumps(report.get('can_interfaces', {}), ensure_ascii=False))
        except (ConnectionError, OSError, ValueError, subprocess.SubprocessError) as exc:
            print('连接未完成：' + str(exc), file=sys.stderr, flush=True)
            status = 1
            if not args.check_only:
                (log_dir / 'latest_connection.json').write_text(json.dumps(dict(
                    status='failed', error=str(exc), saved_at_unix=time.time(),
                    robot_commands_sent=0), ensure_ascii=False, indent=2) + '\n')
            if args.desktop and graphical_session():
                subprocess.Popen(['/usr/bin/zenity', '--warning', '--title=PiPER-X 数据采集工作台',
                                  '--text=' + str(exc), '--width=460'],
                                 stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                 start_new_session=True)
            elif args.launch_platform and sys.stdin.isatty():
                try:
                    input('按 Enter 打开平台查看已有数据，或关闭此终端后检查设备。')
                except EOFError:
                    pass
        if args.launch_platform and not args.check_only and not args.can_only:
            open_platform(config_path, unknown, log_dir.parent)
    return status


if __name__ == '__main__':
    raise SystemExit(main())
