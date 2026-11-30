#!/usr/bin/env python3
"""Preview by default; explicitly execute the controller's native return-to-start.

This is NOT a joint interpolator. Firmware chooses the route and speed. The
operator must confirm that the native trajectory starts at the saved reference.
No record, clear, enable, reset, or mode-switch commands are sent.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import time

RETURN_FRAME = bytes([0, 0, 7, 0, 0, 0, 0, 0])
STOP_FRAME = bytes([1, 0, 6, 0, 0, 0, 0, 0])


def validate(reference, current, status):
    names = [f'joint{i}' for i in range(1, 7)]
    if reference.get('arm') != 'right' or reference.get('can_interface') != 'can0':
        raise ValueError('This checked setup is right arm on can0 only')
    if reference.get('joint_names') != names:
        raise ValueError('Unexpected reference joint order')
    target = reference.get('joint_positions_rad', [])
    if len(target) != 6 or len(current) != 6 or not all(math.isfinite(x) for x in target + current):
        raise ValueError('Invalid joint positions')
    if max(abs(a-b) for a, b in zip(current, target)) > math.radians(20):
        raise ValueError('More than 20 degrees from reference; a new motion review is needed')
    if status.get('ctrl_mode') != '2' or status.get('teach_status') != '2':
        raise ValueError('Expected native teaching mode with recording already ended')
    if status.get('arm_status') != '0' or status.get('err_status') != '0' or status.get('motion_status') != '0':
        raise ValueError('Arm must be stationary with no reported error')
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', default=str(Path.home()/'agx_arm_ws/rc3_capture_config/initial_state.json'))
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--approved-plan', help='Previously reviewed preview JSON; required for execution')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if args.execute:
        raise RuntimeError(
            'EXECUTION DISABLED after the 2026-11-10 hardware trial: native return '
            'timed out and physical stopping was required. Firmware-specific '
            'return/stop behavior must be independently verified before any '
            'replacement motion implementation. This tool is preview-only.'
        )
    reference_path = Path(args.reference).expanduser().resolve()
    reference_bytes = reference_path.read_bytes()
    reference = json.loads(reference_bytes)
    reference_hash = hashlib.sha256(reference_bytes).hexdigest()
    output = Path(args.output).expanduser()
    if output.exists():
        raise ValueError('Refusing to overwrite an earlier motion record')
    if args.execute:
        if not args.approved_plan:
            raise ValueError('Execution requires a separately reviewed preview')
        approved = json.loads(Path(args.approved_plan).expanduser().read_text())
        if approved.get('reference_sha256') != reference_hash or approved.get('command_hex') != RETURN_FRAME.hex():
            raise ValueError('Approved reference/command does not match')
        if time.time() - approved['created_unix_seconds'] > 300:
            raise ValueError('Preview is older than five minutes; refresh before reviewing')

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from diagnostic_msgs.msg import DiagnosticArray
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('rc3_native_return_to_start')
    latest = {}
    advance = {'stamp': None, 'when': 0.0}
    rows = []

    def joints(msg):
        lookup = dict(zip(msg.name, msg.position))
        if not all(n in lookup for n in reference['joint_names']):
            return
        now = time.monotonic()
        q = [lookup[n] for n in reference['joint_names']]
        latest['joints'] = (now, q)
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp > 0 and stamp != advance['stamp']:
            advance.update(stamp=stamp, when=now)
        rows.append((now, q))

    def status(msg):
        for entry in msg.status:
            if entry.name == 'arm':
                latest['status'] = (time.monotonic(), {v.key: v.value for v in entry.values})

    node.create_subscription(JointState, '/right/feedback/joint_states', joints, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, '/right/feedback/arm_status', status, qos_profile_sensor_data)

    def fresh():
        now = time.monotonic()
        if 'joints' not in latest or now-min(latest['joints'][0], advance['when']) > .25:
            raise ValueError('Joint feedback is missing/stale')
        if 'status' not in latest or now-latest['status'][0] > 1.5:
            raise ValueError('Arm status is missing/stale')
        return latest['joints'][1], latest['status'][1]

    bus = None
    sent = False
    report = {'created_unix_seconds': time.time(), 'reference_id': reference['reference_id'],
              'reference_sha256': reference_hash, 'command_hex': RETURN_FRAME.hex(),
              'can_id_hex': '150', 'can_interface': 'can0', 'mode': 'execute' if args.execute else 'preview',
              'target_degrees': reference['joint_positions_deg'], 'motion_request_sent': False,
              'operator_must_confirm': ['native trajectory starts at this reference',
                  'workspace and return path clear; operator at local stop'],
              'route_and_speed': 'chosen by native firmware; not adjustable/verified by this tool',
              'arrived': False}
    try:
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        current, state = fresh()
        target = validate(reference, current, state)
        if len(rows) < 50 or any(max(r[1][i] for r in rows)-min(r[1][i] for r in rows) > .005 for i in range(6)):
            raise ValueError('Arm was not stationary during preflight')
        if node.count_publishers('/right/control/joint_states'):
            raise ValueError('An external joint-command publisher is active')
        for episode in (Path.home()/'piperx_rc3_data').glob('*/episode.json'):
            if json.loads(episode.read_text()).get('status') == 'recording':
                raise ValueError(f'Finish active capture before returning: {episode.parent.name}')
        report.update(current_degrees=[math.degrees(x) for x in current],
                      difference_degrees=[math.degrees(b-a) for a,b in zip(current,target)], status=state)
        if args.execute:
            if max(abs(a-b) for a,b in zip(current,target)) <= .01:
                report.update(arrived=True, note='Already within tolerance; no motion requested')
            else:
                approved_q = [math.radians(x) for x in approved['current_degrees']]
                if max(abs(a-b) for a,b in zip(current,approved_q)) > .03:
                    raise ValueError('Current pose changed since preview; review a new preview')
                import can
                bus = can.Bus(channel='can0', interface='socketcan')
                sent = True  # A send failure may still leave delivery uncertain: attempt stop.
                bus.send(can.Message(arbitration_id=0x150, data=RETURN_FRAME, is_extended_id=False), timeout=.2)
                report['motion_request_sent'] = True
                deadline = time.monotonic()+15
                settled = None
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.02)
                    q, state = fresh()
                    if state.get('err_status') != '0' or state.get('teach_status') == '3':
                        raise ValueError('Controller error or full replay observed during return')
                    if any(x < min(a,b)-.10 or x > max(a,b)+.10 for x,a,b in zip(q,current,target)):
                        raise ValueError('Motion left reviewed joint envelope')
                    inside = max(abs(a-b) for a,b in zip(q,target)) <= .01
                    settled = (settled or time.monotonic()) if inside else None
                    if settled and time.monotonic()-settled >= .5 and state.get('motion_status') == '0':
                        report.update(arrived=True, final_degrees=[math.degrees(x) for x in q])
                        break
                if not report['arrived']:
                    raise ValueError('Return did not settle at reference within 15 seconds')
    except BaseException as exc:
        report['error'] = f'{type(exc).__name__}: {exc}'
        if sent and bus is not None:
            try:
                import can
                bus.send(can.Message(arbitration_id=0x150, data=STOP_FRAME, is_extended_id=False), timeout=.2)
                report['stop_request_sent'] = True
            except Exception as stop_exc:
                report['stop_send_error'] = str(stop_exc)
            report['stop_note'] = 'Stop requested; physical stop must be checked locally. No automatic reset.'
        raise
    finally:
        if bus is not None:
            bus.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps(report, ensure_ascii=False, indent=2), flush=True)


if __name__ == '__main__':
    main()
