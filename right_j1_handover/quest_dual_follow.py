"""Supervise two independent Quest Move J workers under the same motion lock."""

from concurrent.futures import ThreadPoolExecutor, FIRST_COMPLETED, wait
import os
import secrets
import shlex
import signal
import subprocess
import threading
import time
from urllib.parse import urlencode

import rclpy
from rclpy.signals import SignalHandlerOptions

from operator_panel import INTEGRATED_CONFIG, control, load_config
from quest_right_follow_trial import main as follow_arm


def quest_workspace_mm(cfg):
    control.require_manual_commissioning(cfg)
    if cfg.get('quest_enabled') is not True:
        raise ValueError(f"{cfg['namespace']} 尚未启用 Quest。请先登记本机实测工作区。")
    return [x * 1000. for key in ('workspace_min_m', 'workspace_max_m') for x in cfg[key]]


def open_headset(token):
    query = urlencode(dict(right_j1_trial=token, j1_check='workspace', continuous=1, dual=1,
                           follow_speed=8, follow_hz=30, follow_mode='normal', wrist_crossing=1))
    url = shlex.quote('http://localhost:8765/?' + query)
    subprocess.run(['adb', '-d', 'reverse', 'tcp:8765', 'tcp:8765'], check=True, timeout=6)
    subprocess.run(['adb', '-d', 'shell', '-n',
                    'am start -a android.intent.action.VIEW -d ' + url + ' -p com.oculus.browser'],
                   check=True, timeout=8)


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('双臂遥操需要本机 ROS 域 0')
    right = load_config(integrated=True)
    left = control.load_control_config(INTEGRATED_CONFIG.with_name('left_control.yaml'))
    for key in ('rc3_output_root', 'pea_output_root'):
        if left[key] != right[key]:
            raise ValueError('双臂采集和运动锁目录不一致')
    workspaces = {'left': quest_workspace_mm(left), 'right': quest_workspace_mm(right)}
    token = secrets.token_hex(16)
    stop = threading.Event()
    ready = {side: threading.Event() for side in workspaces}
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    with control.manual_motion_lock(right):
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        try:
            with ThreadPoolExecutor(max_workers=2, thread_name_prefix='quest-follow') as executor:
                futures = {}
                try:
                    for side, box in workspaces.items():
                        args = ['--arm', side, '--token', token, '--continuous', '--stream-30', '--wrist-crossing',
                                '--response-profile', '10', '--speed-deg-s', '8', '--workspace-mm', *map(str, box)]
                        futures[executor.submit(follow_arm, args, shared_stop=stop, on_ready=ready[side].set)] = side
                    deadline = time.monotonic() + 10.
                    while not stop.is_set() and not all(event.is_set() for event in ready.values()):
                        if time.monotonic() >= deadline:
                            raise TimeoutError('双臂待命检查超时')
                        done, _ = wait(futures, timeout=.05, return_when=FIRST_COMPLETED)
                        for future in done:
                            future.result()
                            raise RuntimeError(f'{futures[future]} worker stopped during admission')
                    if stop.is_set():
                        return
                    print('DUAL_READY 左右臂均已保持，等待各侧握键', flush=True)
                    open_headset(token)
                    while not stop.is_set():
                        done, _ = wait(futures, timeout=.2, return_when=FIRST_COMPLETED)
                        if done:
                            for future in done:
                                future.result()
                            break
                finally:
                    stop.set()
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
