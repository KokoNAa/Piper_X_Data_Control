#!/usr/bin/env python3
"""Launch explicitly identified RGB cameras; never opens the robot CAN device."""
import argparse
import json
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import threading

import yaml


def inventory():
    # USB descriptors and RealSense SDK serials can differ. Only SDK serials
    # may be passed as ROS serial_no; retain USB descriptors as diagnostics.
    source=Path(__file__).with_name('camera_inventory.cpp')
    binary=source.with_suffix('.bin')
    if not binary.exists() or binary.stat().st_mtime < source.stat().st_mtime:
        subprocess.run(['bash',str(source.with_name('build_camera_inventory.sh'))],check=True,stdout=sys.stderr)
    sdk_rows=subprocess.check_output([str(binary)],text=True).splitlines()
    usb_devices = []
    for path in Path('/sys/bus/usb/devices').iterdir():
        try:
            product = (path/'product').read_text().strip()
            if 'RealSense' not in product:
                continue
            usb_devices.append(dict(path=path.resolve().as_posix(),
                **{key:(path/key).read_text().strip() for key in ('product','serial','speed')}))
        except (OSError, UnicodeError):
            continue
    devices=[]
    for row in sdk_rows:
        serial,product,port=row.split('\t',2)
        device=dict(serial=serial,product=product,physical_port=port)
        for usb in usb_devices:
            if port.startswith(usb['path']+'/'):
                device.update(usb_serial=usb['serial'],speed=usb['speed'])
                break
        devices.append(device)
    return devices


def commands(cfg, roles, config_dir=None):
    if cfg.get('schema') != 'piperx.realsense.v1':
        raise ValueError('Unsupported camera configuration schema')
    profile = cfg.get('color_profile', '640x480x30')
    if not isinstance(profile,str) or not re.fullmatch(r'[1-9][0-9]*x[1-9][0-9]*x[1-9][0-9]*',profile):
        raise ValueError('color_profile must be WIDTHxHEIGHTxFPS')
    cameras=cfg.get('cameras',{}); selected=[]; seen=set()
    for role in roles:
        camera=cameras.get(role,{})
        serial=camera.get('serial'); model=camera.get('model')
        if not isinstance(serial,str) or not re.fullmatch(r'[0-9]+',serial):
            raise ValueError(f'{role}: fill a verified serial number as a quoted string')
        if serial in seen:
            raise ValueError('Each camera role must have a different serial number')
        seen.add(serial)
        if model not in ('D405','D435','D435I','D435IF'):
            raise ValueError(f'{role}: expected model D405 or D435 family')
        module='depth_module' if model=='D405' else 'rgb_camera'
        command=[
            'ros2','launch','realsense2_camera','rs_launch.py',
            'camera_namespace:=/',f'camera_name:=camera_{role}',f'serial_no:=_{serial}',
            'enable_color:=true','enable_depth:=false',
            'enable_infra:=false','enable_infra1:=false','enable_infra2:=false',
            f'{module}.color_profile:={profile}',f'{module}.color_format:=RGB8',
            'wait_for_device_timeout:=15.0',
        ]
        parameters_file=camera.get('parameters_file')
        if parameters_file is not None:
            if not isinstance(parameters_file,str) or not parameters_file.strip():
                raise ValueError(f'{role}: parameters_file must be a nonempty path')
            path=Path(parameters_file).expanduser()
            if not path.is_absolute():
                path=Path(config_dir or Path.cwd())/path
            path=path.resolve()
            if not path.is_file():
                raise ValueError(f'{role}: camera parameter file does not exist: {path}')
            command.append(f'config_file:={path}')
        selected.append((role,serial,command))
    return selected


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(Path.home()/'agx_arm_ws/rc3_capture_config/realsense.yaml'))
    parser.add_argument('--roles',nargs='+',choices=['fixed','left','right'])
    parser.add_argument('--list',action='store_true',help='list connected RealSense USB devices')
    parser.add_argument('--dry-run',action='store_true')
    args=parser.parse_args()
    if args.list:
        print(json.dumps(inventory(),ensure_ascii=False,indent=2)); return 0
    config_path=Path(args.config).expanduser().resolve()
    cfg=yaml.safe_load(config_path.read_text())
    roles=args.roles or [r for r in ('fixed','left','right') if r in cfg.get('cameras',{})]
    if not roles:
        raise ValueError('No camera roles configured')
    plans=commands(cfg,roles,config_path.parent)
    if args.dry_run:
        for role,serial,command in plans: print(shlex.join(command))
        return 0
    attached={d['serial']:d for d in inventory()}
    for role,serial,command in plans:
        if serial not in attached:
            raise ValueError(f'{role}: configured camera {serial} is not connected')
        if cfg['cameras'][role]['model'][1:].upper() not in attached[serial]['product'].upper():
            raise ValueError(f'{role}: configured model does not match connected USB device')
    subprocess.run(['ros2','pkg','prefix','realsense2_camera'],check=True)
    stopping=threading.Event(); children=[]
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *unused:stopping.set())
    try:
        for role,serial,command in plans:
            print(f'{role}: {serial} -> /camera_{role}/color/image_raw',flush=True)
            children.append(subprocess.Popen(command,start_new_session=True))
        while not stopping.wait(.25):
            if any(child.poll() is not None for child in children):
                raise RuntimeError('A camera process exited; inspect its log before recording')
    finally:
        for child in children:
            if child.poll() is None: os.killpg(child.pid,signal.SIGINT)
        for child in children:
            try: child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=3)
    return 0


if __name__=='__main__':
    try:
        raise SystemExit(main())
    except (OSError,ValueError,RuntimeError,subprocess.CalledProcessError) as exc:
        raise SystemExit(f'Camera startup failed: {exc}')
