"""Start the existing Quest teleoperation entry points and supervise their lifetime."""

import argparse
from contextlib import ExitStack, contextmanager
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time
from urllib.request import ProxyHandler, build_opener


HTTP = build_opener(ProxyHandler({}))


def status(phase, message):
    print('@quest ' + json.dumps(dict(phase=phase, message=message), ensure_ascii=False), flush=True)


def verify_headset():
    try:
        probe = subprocess.run(['adb', '-d', 'shell', 'pm', 'path', 'com.oculus.browser'],
                               capture_output=True, text=True, timeout=6)
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError('Quest USB 查询超时，请唤醒头显并检查数据线。') from exc
    detail = (probe.stderr or probe.stdout).strip().lower()
    if 'unauthorized' in detail:
        raise RuntimeError('请在 Quest 头显里允许 USB 调试，然后重试。')
    if 'more than one' in detail:
        raise RuntimeError('检测到多台 USB 调试设备，请只保留 Quest。')
    if 'no device' in detail:
        raise RuntimeError('未检测到 Quest，请连接 USB 数据线并唤醒头显。')
    if probe.returncode or not any(line.startswith('package:') for line in probe.stdout.splitlines()):
        raise RuntimeError('USB 设备上的 Quest 浏览器未就绪，请确认已连接 Quest。')


def bridge_ready():
    try:
        with HTTP.open('http://127.0.0.1:8765/api/status', timeout=.4) as response:
            state = json.loads(response.read(65536))
        return (isinstance(state, dict) and state.get('source') == 'quest_webxr'
                and state.get('ros_domain_id') == 87 and state.get('namespace') == '/quest3_sim')
    except (OSError, ValueError):
        return False


@contextmanager
def owned_process(command, log, *, env=None, stop_timeout=12):
    with log.open('wb') as stream:
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=stream,
                                   stderr=subprocess.STDOUT, env=env)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=stop_timeout)
                except subprocess.TimeoutExpired as exc:
                    process.kill()
                    process.wait()
                    raise RuntimeError('Quest 进程退出超时，连接已结束。请核对机械臂状态。') from exc


def monitor_worker(worker, log, stop, mode):
    ready = browser_requested = reported = False
    pending = b''
    last_error = ''
    deadline = time.monotonic() + 30
    next_check = time.monotonic() + 2
    ready_marker = 'DUAL_READY ' if mode == 'dual' else 'READY '
    with log.open('rb') as stream:
        while not stop.is_set():
            pending += stream.read(65536)
            lines = pending.split(b'\n')
            pending = lines.pop()
            for data in lines:
                line = data.decode(errors='replace').strip()
                ready = ready or line.startswith(ready_marker)
                browser_requested = browser_requested or line.startswith('Starting: Intent')
                match = re.match(r'(?:[\w.]*Error|[\w.]*Exception|Error):\s*(.+)', line)
                if line.startswith(('subprocess.CalledProcessError:', 'subprocess.TimeoutExpired:')):
                    last_error = '头显浏览器启动失败，请检查 USB 连接后重试。'
                elif match:
                    last_error = match.group(1)
                if line.startswith('已有 Quest 实机遥操会话') or line.startswith('右臂 Quest 连续遥操已启动'):
                    last_error = line
            result = worker.poll()
            if result is not None:
                raise RuntimeError(last_error or f'Quest 遥操进程已退出（{result}）。')
            if ready and browser_requested and not reported:
                status('ready', '遥操已待命。请在 Quest 点「进入真实环境透视」。')
                reported = True
            now = time.monotonic()
            if not reported and now >= deadline:
                raise RuntimeError('遥操待命超时。请检查双臂或右臂的 CAN Move J 保持状态。')
            if now >= next_check:
                if not bridge_ready():
                    raise RuntimeError('Quest 页面已断开。')
                try:
                    usb = subprocess.run(['adb', '-d', 'get-state'], capture_output=True, text=True, timeout=2)
                except subprocess.TimeoutExpired as exc:
                    raise RuntimeError('Quest USB 连接无响应。') from exc
                if usb.returncode or usb.stdout.strip() != 'device':
                    raise RuntimeError('Quest USB 连接已断开。')
                next_check = now + 2
            stop.wait(.1)


def run(mode, stop, workspace):
    status('starting', '正在检查 Quest USB 连接…')
    verify_headset()
    if stop.is_set():
        return
    handover = workspace / 'right_j1_handover'
    if mode == 'dual':
        command = ['/usr/bin/bash', str(handover / 'start_quest_dual_follow.sh')]
    else:
        command = ['/usr/bin/bash', str(handover / 'start_quest_right_follow.sh'), '8', 'stairvla']
    log_dir = workspace / 'logs/collection_platform/quest_teleop'
    log_dir.mkdir(parents=True, exist_ok=True)
    prefix = f'{time.strftime("%Y%m%dT%H%M%S")}_{os.getpid()}_{mode}'
    worker_log = log_dir / (prefix + '.log')
    with ExitStack() as children:
        if not bridge_ready():
            status('starting', '正在启动 Quest 页面…')
            bridge_log = log_dir / (prefix + '_bridge.log')
            bridge = children.enter_context(owned_process(
                [sys.executable, '-u', '-c', 'from touchgen_quest3_sim.bridge import main; main()'],
                bridge_log, env=dict(os.environ, ROS_DOMAIN_ID='87', ROS_LOCALHOST_ONLY='1'), stop_timeout=4))
            deadline = time.monotonic() + 8
            while not stop.is_set() and not bridge_ready():
                if bridge.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(f'Quest 页面启动失败。请检查端口 8765 或查看 {bridge_log.name}。')
                stop.wait(.15)
        if stop.is_set():
            return
        status('starting', '正在核对机械臂保持状态并打开头显入口…')
        worker = children.enter_context(owned_process(command, worker_log))
        try:
            monitor_worker(worker, worker_log, stop, mode)
        except RuntimeError as exc:
            raise RuntimeError(f'{exc}（日志 {worker_log.name}）') from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('dual', 'right', 'stairvla_right'))
    parser.add_argument('--managed', action='store_true', help='Stop when the workbench closes its stdin pipe')
    args = parser.parse_args()
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())

    if args.managed:
        def watch_workbench():
            while os.read(sys.stdin.fileno(), 4096):
                pass
            stop.set()

        threading.Thread(target=watch_workbench, daemon=True).start()
    try:
        run(args.mode, stop, Path.home() / 'agx_arm_ws')
    except (OSError, RuntimeError) as exc:
        status('error', str(exc))
        return 1
    status('idle', 'Quest 遥操已关闭。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
