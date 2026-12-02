"""Run operator-clutched Move J following for one configured arm."""

import argparse
from collections import deque
from contextlib import nullcontext
import json
import math
import os
import re
import secrets
import signal
import threading
import time
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from quest_hand_input import parse_hand, wait_for_idle_pose
from quest_right_follow_preview import (INPUT_TIMEOUT, JOINT_WINDOW, PERIOD, TRANSLATION_WINDOW_M,
                                        WRIST_CROSS_MARGIN, LocalMotionLimit, RightFollowPreview,
                                        WristCrossing, WristZeroRegion)


SPEED_PROFILES = {3.: 6., 5.: 10., 8.: 16.}
RUN_SECONDS = 15.
WORKSPACE_MARGIN_M = .005
MAX_WORKSPACE_SPAN_M = .55
SHORT_TRACKING_GAP = .75
GRIPPER_SPEED_M_S = .04
WRIST_CROSS_SPEED = math.radians(18.)
STATIONARY_FEEDBACK_REQUIRED = '请等待机械臂停稳且速度反馈有效'


class WristCrossingDeferred(LocalMotionLimit):
    """The checked crossing was refused before a position target was sent."""


class RecoverableTrackingError(ValueError):
    """A position tracking stop that may be acknowledged after a confirmed hold."""


def both_grips_released(incoming, now, *, side='right', input_timeout=INPUT_TIMEOUT):
    if incoming is None or now-incoming[0].received > input_timeout or incoming[0].grip >= .25:
        return False
    try:
        other = incoming[1]['hands']['left' if side == 'right' else 'right']
        return (other['valid'] is True and other['mapping'] == 'xr-standard' and
                'meta-quest-touch-plus' in other['profiles'] and
                0. <= float(other['buttons'][1]['value']) < .25)
    except (KeyError, IndexError, TypeError, ValueError):
        return False


def confirm_tracking_recovery(read_feedback, grips_released):
    if not grips_released():
        raise ValueError('请保持两侧握键松开')
    first = read_feedback()
    before = np.asarray(first['joints_rad'])
    deadline = time.monotonic() + .5
    latest = first
    while time.monotonic() < deadline:
        time.sleep(.035)
        if not grips_released():
            raise ValueError('请保持两侧握键松开')
        latest = read_feedback()
        if np.max(np.abs(np.asarray(latest['joints_rad'])-before)) > math.radians(.03):
            raise ValueError('机械臂姿态仍在变化')
    if latest['joint_source_timestamp_ns'] <= first['joint_source_timestamp_ns']:
        raise ValueError('等待新鲜关节回读')
    return latest['joints_rad']


class StreamTracking:
    """Monitor feedback freshness and, for bounded-lead streams, tracking."""

    def __init__(self, tolerance, lead, feedback_timeout):
        self.tolerance = tolerance
        self.lead = lead
        self.feedback_timeout = feedback_timeout
        self.last_stamp = None
        self.last_fresh = None
        self.checkpoint = np.zeros(6)
        self.direction = np.zeros(6)
        self.pending_since = np.full(6, math.inf)

    def observe(self, previous_target, snapshot, now):
        stamp = snapshot['joint_source_timestamp_ns']
        if self.last_stamp is None or stamp > self.last_stamp:
            self.last_stamp = stamp
            self.last_fresh = now
        elif stamp < self.last_stamp or now-self.last_fresh >= self.feedback_timeout:
            raise ValueError('连续跟随关节回读停更')

        if self.lead is None:
            return

        actual = np.asarray(snapshot['joints_rad'])
        lag = np.asarray(previous_target)-actual
        axis = int(np.argmax(np.abs(lag)))
        if abs(lag[axis]) > self.lead + 1e-9:
            raise RecoverableTrackingError(
                f'J{axis+1} 连续跟踪误差 {math.degrees(abs(lag[axis])):.3f}° 超出允许范围')

        # Reaching a prior checkpoint, or withdrawing that movement, clears it.
        # Publishing ever-newer points in the same direction cannot reset the timer.
        resolved = ((self.direction*(self.checkpoint-actual) <= self.tolerance) |
                    (self.direction*lag <= self.tolerance))
        self.pending_since[resolved] = math.inf
        expired = np.flatnonzero(now-self.pending_since >= 1.25)
        if expired.size:
            raise RecoverableTrackingError(f'J{expired[0]+1} 持续跟踪超差，关节未跟上目标')
        pending = np.isinf(self.pending_since) & (np.abs(lag) > self.tolerance)
        self.checkpoint[pending] = np.asarray(previous_target)[pending]
        self.direction[pending] = np.sign(lag[pending])
        self.pending_since[pending] = now


def open_when_stationary(bridge, open_motion, cancelled, deadline):
    retries = 0
    while True:
        if cancelled():
            raise InterruptedError('握键输入已解除')
        try:
            open_motion()
            return retries
        except ValueError as exc:
            # This guard runs before ROS creates the publisher or enables motion.
            if (str(exc) != STATIONARY_FEEDBACK_REQUIRED or bridge.motion_open or
                    time.monotonic() >= deadline):
                raise
            retries += 1
            time.sleep(.025)


def open_follow_when_stationary(bridge, speed, cancelled):
    return open_when_stationary(bridge, lambda: bridge._open('joint_return', speed),
                                cancelled, time.monotonic() + .8)


def wait_for_crossing_feedback(transport, goal, axis, tolerance, start_stamp, cancelled):
    deadline = time.monotonic() + 1.25
    consecutive = 0
    angle = 0.
    side = math.copysign(1., goal[axis])
    while time.monotonic() < deadline:
        if cancelled():
            raise InterruptedError('握键输入已解除')
        snap = transport.sample()
        actual = np.asarray(snap['joints_rad'])
        angle = actual[axis]
        errors = np.abs(actual - goal)
        for other in np.flatnonzero(errors > tolerance):
            if other != axis:
                raise ValueError(f'J{other+1} 偏离过零前的保持角度')
        stamp = snap['joint_source_timestamp_ns']
        if stamp > start_stamp:
            start_stamp = stamp
            confirmed = angle * side > WRIST_CROSS_MARGIN and errors[axis] <= tolerance
            consecutive = consecutive + 1 if confirmed else 0
            if consecutive >= 3:
                return snap
        transport.wait_until(min(deadline, time.monotonic() + .025), cancelled)
    raise ValueError(f'J{axis+1} 过零回读未到位：目标 {math.degrees(goal[axis]):.3f}°，'
                     f'实测 {math.degrees(angle):.3f}°')


class TriggerClutch:
    def __init__(self, width, maximum):
        self.target = self.goal = width
        self.maximum = maximum
        self.trigger = None
        self.commanded = False

    def update(self, trigger, width, dt):
        if self.trigger is None:
            if trigger <= .05:
                self.trigger = trigger
            self.target = self.goal = width
            return None
        if not self.commanded and trigger < .12:
            return None
        self.commanded = True
        change = (self.trigger - trigger) * self.maximum
        if abs(change) >= .0004:
            self.goal = float(np.clip(self.goal + change, 0., self.maximum))
            self.trigger = trigger
        step = GRIPPER_SPEED_M_S * dt
        self.target += float(np.clip(self.goal-self.target, -step, step))
        self.target = float(np.clip(self.target, max(0., width-.004), min(self.maximum, width+.004)))
        return self.target


def main(argv=None, *, shared_stop=None, on_ready=None):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import String
    from touchgen_quest3_sim.kinematics import Arm, CLIENT_BUILD
    from operator_panel import (GRIPPER_FAULTS, QUEST_FOLLOW_HZ, QUEST_GRIPPER_MAX_WIDTH_M,
                                QUEST_RESPONSE_SPEED_OPTIONS, QUEST_RESPONSE_SPEED_PERCENT,
                                QUEST_FULL_SPEED_TRIAL_SECONDS, QUEST_STAIRVLA_TIMEOUT,
                                INTEGRATED_CONFIG, control, j5_crossing_required_speed, load_config,
                                normalize_quest_gripper_width, require_session)
    from piperx_shell_capture.platform_live import LiveStore
    from piperx_shell_capture.robot_control_ros import ROSControlBridge

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--token', required=True)
    parser.add_argument('--arm', choices=('left', 'right'), default='right')
    parser.add_argument('--clutches', choices=(1, 2), default=1, type=int)
    parser.add_argument('--continuous', action='store_true',
                        help='Allow repeated clutches without an elapsed-time limit')
    parser.add_argument('--high-follow', action='store_true',
                        help='Request firmware high-follow while the continuous clutch is held')
    parser.add_argument('--stairvla', action='store_true', help='Use StairVLA mapping and IK')
    parser.add_argument('--response-profile', nargs='?', type=int, const=QUEST_RESPONSE_SPEED_PERCENT,
                        choices=QUEST_RESPONSE_SPEED_OPTIONS,
                        help='Use the firmware response speed reserve in continuous normal Move J')
    parser.add_argument('--replay-latest', action='store_true', help='Open the latest recording for hold-to-run replay')
    parser.add_argument('--firmware-100', action='store_true', help='Run one bounded 100%% firmware trial')
    parser.add_argument('--stream-30', action='store_true',
                        help='Update the bounded normal Move J reference at 30 Hz using fresh feedback')
    parser.add_argument('--wrist-crossing', action='store_true',
                        help='Enable the checked J5/J6 position step in continuous normal Move J')
    parser.add_argument('--joint-window-deg', type=float, default=math.degrees(JOINT_WINDOW))
    parser.add_argument('--tcp-window-mm', type=float, default=TRANSLATION_WINDOW_M*1000.)
    parser.add_argument('--scope-reference', type=float, nargs=9,
                        help='Previous trial reference: six joint angles in degrees, then base XYZ in mm')
    parser.add_argument('--workspace-mm', type=float, nargs=6,
                        help='Confirmed XYZ box in the arm base frame (mm), as xmin ymin zmin xmax ymax zmax')
    parser.add_argument('--translation-only', action='store_true', help='Hold tool rotation at its initial orientation')
    parser.add_argument('--speed-deg-s', type=float, choices=tuple(SPEED_PROFILES), default=3.,
                        help='Maximum planned joint speed')
    args = parser.parse_args(argv)
    dual = shared_stop is not None
    side = args.arm
    name = '左臂' if side == 'left' else '右臂'
    controller = '左手柄' if side == 'left' else '右手柄'
    if side == 'left' and not dual:
        parser.error('左臂须使用双臂遥操入口')
    if args.stairvla:
        if (not args.continuous or args.speed_deg_s != 8.
                or args.translation_only or args.firmware_100 or args.replay_latest
                or args.response_profile is not None):
            parser.error('StairVLA 跟随须使用连续采集入口')
        args.high_follow = args.stream_30 = True
        args.wrist_crossing = False
        args.response_profile = 100
    input_timeout = QUEST_STAIRVLA_TIMEOUT if args.stairvla else INPUT_TIMEOUT
    stay_online = args.continuous and not (args.firmware_100 or args.replay_latest)
    if dual and not args.stairvla:
        parser.error('双臂入口使用 StairVLA 30 Hz 高跟随')
    if args.continuous and (args.workspace_mm is None or args.scope_reference is not None):
        parser.error('continuous following requires a confirmed workspace')
    if args.high_follow and not args.continuous:
        parser.error('high-follow requires continuous mode')
    if args.stream_30 and (not args.continuous or (args.high_follow and not args.stairvla)):
        parser.error('30 Hz streaming requires continuous normal Move J')
    if args.replay_latest and (not args.stream_30 or args.firmware_100):
        parser.error('独立回放入口需要普通 30 Hz Move J')
    if args.response_profile and (not args.continuous or
            (args.high_follow and not args.stairvla) or args.speed_deg_s != 8.):
        parser.error('the response profile requires continuous normal Move J at 8°/s')
    if (not args.stairvla and args.firmware_100 != (args.response_profile == 100)) or (args.firmware_100 and not
            (args.continuous and args.stream_30 and args.wrist_crossing)):
        parser.error('100% 固件档仅可用于独立限幅试动')
    if args.wrist_crossing and (not args.continuous or
            (args.high_follow and not args.stairvla) or args.translation_only):
        parser.error('wrist crossing requires full-pose continuous normal Move J')
    if not re.fullmatch(r'[a-f0-9]{32}', args.token):
        parser.error('invalid Quest trial token')
    if not (0. < args.joint_window_deg <= math.degrees(JOINT_WINDOW) and
            0. < args.tcp_window_mm <= TRANSLATION_WINDOW_M*1000.):
        parser.error('trial windows must stay within 3 degrees and 15 mm')
    joint_window = min(math.radians(args.joint_window_deg), JOINT_WINDOW)
    translation_window = min(args.tcp_window_mm/1000., TRANSLATION_WINDOW_M)
    if args.scope_reference is not None and not np.isfinite(args.scope_reference).all():
        parser.error('invalid previous scope')
    workspace = None
    if args.workspace_mm is not None:
        if args.scope_reference is not None:
            parser.error('choose the confirmed workspace or the previous local scope')
        low, high = np.asarray(args.workspace_mm).reshape(2, 3)/1000.
        if (not np.isfinite([low, high]).all() or np.any(high-low <= 2*WORKSPACE_MARGIN_M) or
                np.any(high-low > MAX_WORKSPACE_SPAN_M + 1e-9)):
            parser.error(f'workspace must be a finite XYZ box at most {MAX_WORKSPACE_SPAN_M*1000:.0f} mm wide per axis')
        workspace = (low, high)
    if os.environ.get('ROS_DOMAIN_ID') != '0' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('the robot requires local ROS domain 0')
    if side == 'left':
        cfg = control.load_control_config(INTEGRATED_CONFIG.with_name('left_control.yaml'))
        if cfg['namespace'] != '/left' or cfg.get('quest_left_enabled') is not True:
            raise ValueError('左臂 Quest 控制未启用')
    else:
        cfg = load_config(integrated=True)
    require_session(cfg)
    namespace = cfg['namespace']
    gripper_max_width = cfg.get('gripper_max_width_m', QUEST_GRIPPER_MAX_WIDTH_M)
    # The dual launcher holds the existing global motion/capture lock until both workers stop.
    motion_lock = nullcontext if dual else lambda: control.manual_motion_lock(cfg)

    def both_released(incoming):
        return both_grips_released(incoming, time.monotonic(), side=side, input_timeout=input_timeout)

    speed = math.radians(args.speed_deg_s)
    acceleration = math.radians(SPEED_PROFILES[args.speed_deg_s])
    # StairVLA requests direct joint targets. The speed preset is for replay only.
    follow_peak = 0. if args.stairvla else speed
    command_hz = QUEST_FOLLOW_HZ if args.continuous else cfg['hz']
    period = 1. / command_hz
    tolerance = cfg['joint_tracking_tolerance_rad']
    stream_lead = tolerance + speed*period if args.stream_30 and not args.stairvla else None
    if not math.isclose(PERIOD, 1. / cfg['hz']):
        raise ValueError('trial sampling period does not match the driver')
    if speed > min(cfg['jog_motor_velocity_limits_rad_s']) or acceleration > min(cfg['jog_motor_acceleration_limits_rad_s2']):
        raise ValueError('trial speed or acceleration exceeds device limits')

    firmware_selectable = (not dual and args.stream_30 and args.response_profile == 10 and
                           not args.firmware_100 and not args.replay_latest)

    def selected_firmware_percent():
        if collection is not None and collection.replay is None:
            return collection.firmware_percent
        if args.stairvla and collection is not None:
            return 10
        return args.response_profile

    def high_follow_requested():
        return args.high_follow and (not args.stairvla or collection is None or collection.replay is None)

    class QuestFollowBridge(ROSControlBridge):
        wrist_position_step = False

        def __init__(self, *bridge_args):
            super().__init__(*bridge_args)
            self.quest_lease = None
            self.last_heartbeat = -math.inf
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.heartbeat_pub = self.node.create_publisher(String, namespace + '/control/quest_heartbeat', qos)
            self.record_pub = (self.node.create_publisher(self.joint_type, '/quest_collection/commands', 10)
                               if not args.firmware_100 and not dual else None)

        def renew_quest_lease(self):
            now = time.monotonic()
            if self.quest_lease is not None and now-self.last_heartbeat >= .05:
                self.last_heartbeat = now
                self.heartbeat_pub.publish(String(data=f'{self.quest_lease}:{int(now*1e9)}'))

        def _close_motion(self):
            self.quest_lease = None
            super()._close_motion()

        def open_wrist_position(self):
            self.wrist_position_step = True
            try:
                self._open('joint', WRIST_CROSS_SPEED)
            finally:
                self.wrist_position_step = False

        def command_joints(self, q, gripper_width=None):
            self.assert_driver()
            msg = self.joint_type()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.name = list(self.cfg['joint_names'])
            msg.position = list(map(float, q))
            if gripper_width is not None:
                msg.name.append(self.cfg['gripper_joint'])
                msg.position.append(float(gripper_width))
            self.publisher.publish(msg)
            if self.record_pub is not None and collection is not None and collection.episode is not None:
                self.record_pub.publish(msg)

        def open_planned_joint(self, peak_speed_rad_s, return_pose):
            from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

            if self.wrist_position_step:
                return super().open_planned_joint(peak_speed_rad_s, return_pose)
            _, kind = self.clients['open_joint_motion']
            lease = secrets.token_hex(16)
            parameters = [
                Parameter(name='peak_speed_rad_s', value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE, double_value=float(peak_speed_rad_s))),
                Parameter(name='return_pose', value=ParameterValue(
                    type=ParameterType.PARAMETER_BOOL, bool_value=return_pose)),
                Parameter(name='quest_high_follow', value=ParameterValue(
                    type=ParameterType.PARAMETER_BOOL, bool_value=high_follow_requested())),
                Parameter(name='quest_lease', value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING, string_value=lease)),
            ]
            response_percent = selected_firmware_percent()
            if response_percent is not None:
                response_value = (ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)
                                  if response_percent == QUEST_RESPONSE_SPEED_PERCENT else
                                  ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=response_percent))
                parameters.append(Parameter(name='quest_response', value=response_value))
                if response_percent == 100 and (firmware_selectable or args.stairvla):
                    parameters.append(Parameter(name='quest_continuous_100', value=ParameterValue(
                        type=ParameterType.PARAMETER_BOOL, bool_value=True)))
            request = kind.Request(parameters=parameters)
            result = self._request('open_joint_motion', request, 2).result
            if not result.successful:
                raise ValueError(result.reason)
            self.quest_lease = lease
            self.last_heartbeat = -math.inf
            print('MOVE_J_ADMISSION', result.reason, flush=True)
            return result.reason

    stop = shared_stop if dual else threading.Event()
    lost = threading.Event()
    if not dual:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, lambda *_: stop.set())
    inbox = (None, None, 0)
    collection = None
    active = None
    firmware_trial_deadline = math.inf
    arm_state = None
    gripper_state = None
    interrupt_reason = None
    input_loss_detail = None

    def receive(msg):
        nonlocal inbox, interrupt_reason, input_loss_detail
        try:
            packet = json.loads(msg.data)
            hand = parse_hand(packet, args.token, CLIENT_BUILD, time.monotonic(), side=side)
        except (KeyError, TypeError, ValueError, IndexError, AttributeError):
            packet, hand = None, None
        if collection is not None and hand is not None:
            collection.receive_controls(packet)
        current = active
        latest, released, epoch = inbox
        previous = latest[0] if latest is not None else None
        discontinuity = (hand is None or previous is None or hand.reference != previous.reference or
                         hand.seq <= previous.seq or hand.received-previous.received > input_timeout)
        if discontinuity:
            released = None
            epoch += 1
        incoming = (hand, packet) if hand is not None else None
        if hand is not None and hand.grip < .25:
            released = incoming
        if current is not None and not lost.is_set():
            if discontinuity or hand.reference != current[0].reference:
                interrupt_reason = 'input_lost'
                if hand is None:
                    input_loss_detail = '手柄位姿或透视输入无效'
                elif previous is None or hand.reference != current[0].reference or hand.reference != previous.reference:
                    input_loss_detail = '手柄参考坐标重置'
                elif hand.seq <= previous.seq:
                    input_loss_detail = '手柄帧重复或乱序'
                else:
                    input_loss_detail = f'手柄帧间隔超过 {input_timeout*1000:.0f} ms'
                lost.set()
            elif hand.grip <= .55:
                interrupt_reason = 'grip_released'
                lost.set()
        inbox = (incoming, released, epoch)

    def receive_arm(msg):
        nonlocal arm_state
        arm_state = (time.monotonic(), {v.key:v.value for s in msg.status for v in s.values})

    def receive_gripper(msg):
        nonlocal gripper_state
        gripper_state = (time.monotonic(), {v.key:v.value for s in msg.status for v in s.values})

    def cancelled():
        current, released, epoch = inbox
        return (stop.is_set() or lost.is_set() or current is None or
                time.monotonic() >= firmware_trial_deadline or
                (active is not None and
                 (active[1] != epoch or current[0].grip <= .55 or
                  (released is not None and released[0].seq > active[0].seq))) or
                time.monotonic()-current[0].received > input_timeout)

    context = Context()
    rclpy.init(context=context, domain_id=87, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(f'quest_{side}_follow_reader', context=context, start_parameter_services=False)
    raw_topic = '/quest3_sim/vr/raw'
    input_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(String, raw_topic, receive, input_qos)
    hud_pub = node.create_publisher(String, f'/quest3_sim/vr/{side}_follow_state', input_qos) if args.continuous else None
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    live = LiveStore()
    bridge = None
    last_hud = -math.inf
    grip_width = grip_goal = None
    sent_hz = 0.
    cycle = 0

    def measured_gripper_width(snapshot):
        diag = gripper_state
        value = snapshot.get('gripper_width_m')
        if (diag is None or time.monotonic() - diag[0] > .7 or
                diag[1].get('driver_enable_status') != 'true' or
                any(diag[1].get(key) != 'false' for key in GRIPPER_FAULTS)):
            return None
        try:
            return normalize_quest_gripper_width(value, gripper_max_width)
        except ValueError:
            return None

    def hud(phase, reason='', *, immediate=False, recovery_ticket=None,
            unreachable=False, protection_stop=False):
        nonlocal last_hud
        now = time.monotonic()
        if hud_pub is None or (not immediate and now - last_hud < .1):
            return
        last_hud = now
        gate, width = None, None
        if bridge is not None:
            try:
                gate = bridge.driver_state()['gate_open']
                width = measured_gripper_width(control.measured_snapshot(live, cfg))
            except ValueError:
                pass
        hud_pub.publish(String(data=json.dumps(dict(
            token=args.token, phase=phase, reason=reason, cycle=cycle, gate_open=gate,
            recovery_ticket=recovery_ticket if gate is False else None,
            unreachable=unreachable, protection_stop=protection_stop or phase in ('recovery', 'joint_limit'),
            collection=collection.state() if collection is not None else None,
            target_hz=command_hz, actual_hz=round(sent_hz, 1), high_follow=high_follow_requested(),
            firmware_percent=selected_firmware_percent(), firmware_selectable=firmware_selectable,
            gripper_mm=round(width*1000., 1) if width is not None else None,
            gripper_target_mm=round(grip_goal*1000., 1) if grip_goal is not None else None),
            ensure_ascii=False, allow_nan=False)))

    try:
        bridge_class = QuestFollowBridge if args.continuous else ROSControlBridge
        bridge = bridge_class(live, cfg)

        def wait_idle(pose, is_cancelled, *, reporting_hold=False):
            if args.stairvla:
                return wait_for_idle_pose(bridge, live, cfg, pose, is_cancelled, wrist_margin_deg=0.)
            if args.wrist_crossing:
                return wait_for_idle_pose(bridge, live, cfg, pose, is_cancelled,
                                          wrist_margin_deg=0. if reporting_hold else math.degrees(WRIST_CROSS_MARGIN))
            return wait_for_idle_pose(bridge, live, cfg, pose, is_cancelled)

        def recovery_feedback(validate_pose):
            state = bridge.driver_state()
            stationary = control.measured_snapshot(live, cfg, require_stationary=True)
            control.check_manufacturer_position(cfg, stationary['joints_rad'])
            if (state['gate_open'] or not state['ready'] or not state['motors_enabled'] or
                    state['stop_latched'] or state['fault'] is not False or
                    arm_state is None or time.monotonic()-arm_state[0] > .6 or
                    tuple(arm_state[1].get(k) for k in ('ctrl_mode','mode_feedback','arm_status','motion_status'))
                    != ('1','1','0','0')):
                raise ValueError(f'{name}尚未在 CAN Move J 中停稳')
            return validate_pose()

        def wait_for_recovery(reason, validate_pose, *, joint_limit=False):
            phase = 'joint_limit' if joint_limit else 'recovery'
            ticket = None if joint_limit else secrets.token_hex(8)
            print('RECOVERY_WAIT', phase, reason, flush=True)
            hud(phase, reason, immediate=True, recovery_ticket=ticket)
            last_collection_frame = None
            while not stop.is_set():
                hud(phase, reason, recovery_ticket=ticket)
                incoming, _, epoch = inbox
                released = both_released(incoming)
                if collection is not None:
                    collection.update(incoming, released, False, new_frame=incoming is not last_collection_frame)
                    last_collection_frame = incoming
                if released and (joint_limit or incoming[1].get('recover_tracking') == ticket):
                    def grips_still_released():
                        current, _, current_epoch = inbox
                        return (not stop.is_set() and current_epoch == epoch and both_released(current))
                    try:
                        angles = confirm_tracking_recovery(lambda: recovery_feedback(validate_pose),
                                                          grips_still_released)
                    except control.JointLimitError as exc:
                        reason = str(exc)
                        phase, joint_limit, ticket = 'joint_limit', True, None
                    except ValueError as exc:
                        reason = f'等待恢复 · {exc}' if joint_limit else f'恢复未通过 · {exc}'
                        if not joint_limit:
                            ticket = secrets.token_hex(8)
                    else:
                        print('RECOVERY_READY', 'gate_closed; waiting for a new grip', flush=True)
                        return angles
                time.sleep(.05)
            return None

        bridge.node.create_subscription(DiagnosticArray, namespace + '/feedback/arm_status', receive_arm,
                                        qos_profile_sensor_data)
        if args.continuous:
            bridge.node.create_subscription(DiagnosticArray, namespace + '/feedback/gripper_status', receive_gripper,
                                            qos_profile_sensor_data)
        hud('startup', immediate=True)
        until = time.monotonic() + 4.
        while not stop.is_set() and time.monotonic() < until:
            try:
                state = bridge.driver_state()
                stationary = control.measured_snapshot(live, cfg, require_stationary=True)
            except ValueError:
                time.sleep(.04)
                continue
            arm = arm_state
            if arm is not None and time.monotonic()-arm[0] < .8 and bridge.available().get('return_can'):
                break
            time.sleep(.04)
        else:
            raise TimeoutError('缺少新鲜实机位置、静止反馈或控制服务')
        try:
            control.check_manufacturer_position(cfg, stationary['joints_rad'])
            mode = arm[1]
            if state['stop_latched'] or state['gate_open'] or not state['motors_enabled'] or state['fault'] is not False:
                raise ValueError(f'{name}不是安全的空闲使能状态')
            if (mode.get('ctrl_mode'), mode.get('mode_feedback'), mode.get('arm_status')) != ('1', '1', '0'):
                raise ValueError('请在面板完成 CAN Move J 交接')
            if not state['ready']:
                if args.continuous:
                    raise ValueError('请先在面板切回 CAN 并保持当前位置')
                print('RECOVERY', bridge.call('return_can', timeout=10), flush=True)
            start = wait_idle(stationary['joints_rad'], stop.is_set)
        except control.JointLimitError as exc:
            if not stay_online:
                raise
            print('READY awaiting joint limit recovery', side, flush=True)
            if on_ready is not None:
                on_ready()
                on_ready = None
            start = wait_for_recovery(str(exc), bridge.sample, joint_limit=True)
            if start is None:
                return
        origin_q = np.radians(args.scope_reference[:6]) if args.scope_reference is not None else start
        initial_tcp_pose = bridge.sample()['tcp_xyz_xyzw']
        current_tcp = np.array(initial_tcp_pose[:3])
        initial_rotation = Rotation.from_quat(initial_tcp_pose[3:])
        start_tcp = (np.asarray(args.scope_reference[6:])/1000.
                     if args.scope_reference is not None else current_tcp)
        arm = Arm()
        if args.continuous and not args.firmware_100 and side == 'right':
            from quest_collection import QuestCollection, strategies

            arm_scope = 'dual' if dual else 'right'
            if not dual or strategies(arm=arm_scope):
                collection = QuestCollection(firmware_percent=args.response_profile, arm=arm_scope)
            if args.replay_latest and collection is not None:
                collection._begin_replay()
        model_start = arm.fk(start)[0][:3, 3]
        model_box = None
        if workspace is not None:
            low, high = workspace
            offset = current_tcp - model_start
            model_box = (low+WORKSPACE_MARGIN_M-offset, high-WORKSPACE_MARGIN_M-offset)
        if args.firmware_100:
            model_box = (np.maximum(model_box[0], model_start - .010),
                         np.minimum(model_box[1], model_start + .010))
        responsive_follow = args.continuous and not args.high_follow
        follow_settings = dict(translation_scale=.8, rotation_scale=1., filter_retention_at_30hz=.45) if responsive_follow else {}
        if args.stairvla:
            from stairvla_follow import StairVLAFollowPreview
            model = StairVLAFollowPreview(origin_q, cfg['joint_limits_rad'], arm=arm,
                                          command_hz=command_hz, input_timeout=input_timeout, side=side)
            print('TELEOP_BACKEND StairVLA · direct IK targets', side, flush=True)
        else:
            model = RightFollowPreview(
                origin_q, cfg['joint_limits_rad'], arm=arm, joint_speed=speed, joint_accel=acceleration,
                joint_window=None if workspace is not None else joint_window,
                translation_window=translation_window, saturate_target=True, cartesian_box=model_box,
                translation_only=args.translation_only, wrist_crossing=args.wrist_crossing,
                side=side, **follow_settings)
        model.validate(np.asarray(start))
        model.q[:] = start
        if (np.linalg.norm(model_start-current_tcp) > .002 or
                np.linalg.norm(model.origin[:3, 3]-start_tcp) > .002):
            raise ValueError(f'{name}模型与当前实测末端位置不符')

        def within_workspace(tcp):
            if workspace is not None:
                return (np.all(tcp >= workspace[0]) and np.all(tcp <= workspace[1]) and
                        (not args.firmware_100 or np.all(np.abs(tcp-start_tcp) <= .011)))
            return np.linalg.norm(tcp-start_tcp) <= translation_window + .0005

        if not args.stairvla and not within_workspace(current_tcp):
            raise ValueError('当前位置已离开确认的工作区')
        if (not args.stairvla and model_box is not None and not model.wrist_crossing and
                (np.any(model_start < model_box[0]) or np.any(model_start > model_box[1]))):
            raise ValueError('当前位置处于工作区边缘的停机余量内')
        if workspace is not None and not args.stairvla:
            print('WORKSPACE_MM', 'lower', (workspace[0]*1000.).round(3).tolist(),
                  'upper', (workspace[1]*1000.).round(3).tolist(),
                  'margin', WORKSPACE_MARGIN_M*1000., flush=True)
        max_tcp = 0.
        max_rotation = 0.
        max_joint = np.zeros(6)

        crossing_axis = None
        crossing_range = None
        latest_joint_feedback = None

        def sample():
            nonlocal max_tcp, max_rotation, max_joint, grip_width, latest_joint_feedback
            snap = bridge.sample()
            grip_width = measured_gripper_width(snap)
            actual = np.asarray(snap['joints_rad'])
            model.validate(actual, crossing_axis=crossing_axis, measured=True)
            if crossing_range is not None and not crossing_range[0] <= actual[crossing_axis] <= crossing_range[1]:
                raise LocalMotionLimit('实测腕轴已超出单次过零区间')
            measured_tcp = np.asarray(snap['tcp_xyz_xyzw'][:3])
            delta = np.linalg.norm(measured_tcp-start_tcp)
            max_tcp = max(max_tcp, delta)
            rotation = Rotation.from_quat(snap['tcp_xyz_xyzw'][3:])
            max_rotation = max(max_rotation, (rotation * initial_rotation.inv()).magnitude())
            max_joint = np.maximum(max_joint, np.abs(actual - model.start))
            replaying = collection is not None and collection.replay is not None
            if (not args.stairvla or replaying) and not within_workspace(measured_tcp):
                raise ValueError('实测末端超出现场确认的工作区')
            if args.continuous and active is not None and not cancelled():
                bridge.renew_quest_lease()
            latest_joint_feedback = actual
            return snap

        def wait_for_tracking_sample(deadline, is_cancelled):
            # Recheck measured feedback sooner after a lagging setpoint.
            nonlocal previous
            incoming = inbox[0]
            if not is_cancelled() and incoming is not None and incoming is not previous:
                previous = incoming
                model.ingest(incoming[1], incoming[0].received)
            hud('tracking')
            sample_period = .005 if responsive_follow else .010
            bridge.wait_until(min(deadline, time.monotonic() + sample_period), is_cancelled)

        observer = SimpleNamespace(sample=sample, wait_until=wait_for_tracking_sample)

        def cross_wrist(request):
            nonlocal crossing_axis, crossing_range
            if cancelled():
                raise InterruptedError('握键输入已解除')
            request_time = time.monotonic()
            bridge._close_motion()
            if selected_firmware_percent() == 100:
                hud('holding', f'100% 已暂停 · J{request.axis+1} 单轴过零', immediate=True)
            current = wait_idle(None, cancelled)
            try:
                goal = model.crossing_target(current, request)
            except LocalMotionLimit as exc:
                angle = math.degrees(current[request.axis])
                raise WristCrossingDeferred(f'J{request.axis+1} 实测 {angle:+.3f}° · {exc}') from exc
            # Normal Move J uses the same lead rule as the validated panel test.
            if j5_crossing_required_speed(cfg, current[request.axis], goal[request.axis]) > WRIST_CROSS_SPEED:
                raise WristCrossingDeferred(f'J{request.axis+1} 实测角度超出过零单目标范围')
            start_stamp = sample()['joint_source_timestamp_ns']
            crossing_axis = request.axis
            low, high = sorted((current[crossing_axis], goal[crossing_axis]))
            tolerance = cfg['joint_tracking_tolerance_rad']
            crossing_range = (low-tolerance, high+tolerance)
            try:
                if cancelled():
                    raise InterruptedError('握键输入已解除')
                hud('holding', f'J{request.axis+1} 过零前等待停稳', immediate=True)
                retries = open_when_stationary(bridge, bridge.open_wrist_position, cancelled,
                                               min(firmware_trial_deadline, request_time + .65))
                if retries:
                    print('WRIST_CROSSING_ADMISSION', request.axis+1,
                          f'stationary_retries={retries}', flush=True)
                if cancelled():
                    raise InterruptedError('握键输入已解除')
                if time.monotonic()-request_time > .65:
                    raise LocalMotionLimit('过零等待期间姿态稳定过慢，请松开握键后再试')
                hud('tracking', f'J{request.axis+1} 正在过零 · 18°/s 档', immediate=True)
                bridge.command_joints(goal)
                actual = wait_for_crossing_feedback(observer, goal, request.axis, tolerance, start_stamp, cancelled)
                if cancelled():
                    raise InterruptedError('握键输入已解除')
                model.finish_crossing(actual['joints_rad'], request)
                print('WRIST_CROSSING', request.axis+1,
                      'measured_deg', round(math.degrees(actual['joints_rad'][request.axis]), 3),
                      flush=True)
            finally:
                crossing_axis = None
                crossing_range = None
                bridge._close_motion()
            q = wait_idle(None, cancelled)
            model.finish_crossing(q, request)
            sample()
            return q

        def run_replay(current):
            nonlocal sent_hz
            from quest_collection_replay import replay_points

            replay_speed = speed
            times, targets, widths = replay_points(collection.frames, command_hz, replay_speed, acceleration,
                                                   tolerance, GRIPPER_SPEED_M_S)
            expected = targets[0]
            if np.max(np.abs(current-expected)) > tolerance:
                axes = np.degrees(expected).round(2).tolist()
                print('REPLAY_START_REQUIRED', axes, flush=True)
                raise ValueError('先对齐录制起点。目标六轴角度已输出到 Ubuntu')
            limits = np.asarray(cfg['joint_limits_rad'])
            if np.any((targets < limits[:, 0]) | (targets > limits[:, 1])):
                raise ValueError('录制轨迹超出关节限位')
            wrists = targets[:, 4:6] * np.sign(current[4:6])
            wrist_margin = WRIST_CROSS_MARGIN if args.stairvla else model.wrist_margin
            if np.any(wrists <= wrist_margin):
                raise ValueError('本条含腕轴过零，真机 Replay 暂不支持该段')
            offset = current_tcp - model_start
            for target in targets[::3]:
                if cancelled():
                    raise InterruptedError('回放握键已松开')
                if not within_workspace(arm.fk(target)[0][:3,3] + offset):
                    raise ValueError('录制轨迹超出现场确认的工作区')
            lead = tolerance + replay_speed*period
            monitor = StreamTracking(tolerance, lead, cfg['feedback_timeout_s'])
            previous_q = np.asarray(current)
            next_tick = time.monotonic()
            sent = 0
            collection.replay['duration'] = float(times[-1])
            collection.message = '原速回放 1× · 松开右握键停止'
            start_width = None if widths is None else measured_gripper_width(sample())
            if widths is not None and start_width is None:
                raise ValueError('回放夹爪开度回读不可用')
            if cancelled():
                raise InterruptedError('回放握键已松开')
            open_follow_when_stationary(bridge, replay_speed, cancelled)
            collection.replay['started'] = True
            sent_hz = 0.
            hud('following', immediate=True)
            if widths is not None and abs(start_width-widths[0]) > .002:
                collection.message = '夹爪正在对齐录制起点 · 松手停止'
                target_width = start_width
                align_until = time.monotonic() + 2. + abs(widths[0]-start_width)/.015
                while True:
                    bridge.wait_until(next_tick, cancelled)
                    if cancelled():
                        raise InterruptedError('回放握键已松开')
                    snapshot = sample()
                    monitor.observe(current, snapshot, time.monotonic())
                    observed = measured_gripper_width(snapshot)
                    if observed is None:
                        raise ValueError('对齐中，夹爪开度回读失效')
                    if abs(observed-widths[0]) <= .0015:
                        break
                    if time.monotonic() >= align_until:
                        raise RecoverableTrackingError('夹爪未对齐录制起点')
                    target_width = float(np.clip(widths[0], target_width-.015*period, target_width+.015*period))
                    target_width = float(np.clip(target_width, max(0., observed-.004),
                                                 min(QUEST_GRIPPER_MAX_WIDTH_M, observed+.004)))
                    if cancelled():
                        raise InterruptedError('回放握键已松开')
                    bridge.command_joints(current, gripper_width=target_width)
                    next_tick = time.monotonic()+period
                    hud('following')
                collection.message = '原速回放 1× · 松开右握键停止'
                print('REPLAY_GRIPPER_ALIGNED_MM', round(observed*1000.,1), flush=True)
            replay_start = time.monotonic()
            last_send = -math.inf
            print('REPLAY_TIMELINE', 'scale', 1.0, 'duration_s', round(float(times[-1]), 3),
                  'points', len(targets), flush=True)
            for index, (elapsed, target) in enumerate(zip(times, targets)):
                model.validate(target)
                if not within_workspace(arm.fk(target)[0][:3,3] + offset):
                    raise ValueError('回放目标超出现场确认的工作区')
                width = None if widths is None else float(widths[index])
                due = replay_start + elapsed
                bridge.wait_until(due, cancelled)
                if cancelled():
                    raise InterruptedError('回放握键已松开')
                snapshot = sample()
                monitor.observe(previous_q, snapshot, time.monotonic())
                if width is not None:
                    measured_width = measured_gripper_width(snapshot)
                    if measured_width is None:
                        raise ValueError('回放夹爪回读失效')
                    if abs(measured_width-width) > .004:
                        raise RecoverableTrackingError('夹爪跟不上原速回放，已停止')
                if np.max(np.abs(target-snapshot['joints_rad'])) > lead:
                    raise RecoverableTrackingError('关节跟不上原速回放，已停止')
                now = time.monotonic()
                if index and (now-due >= period or now-last_send < period*.5):
                    raise RecoverableTrackingError('原速回放发令错过时间点，已停止')
                if cancelled():
                    raise InterruptedError('回放握键已松开')
                bridge.command_joints(target, gripper_width=width)
                previous_q = target
                sent += 1
                last_send = now
                collection.replay['elapsed'] = float(elapsed)
                sent_hz = index / max(period, now-replay_start)
                hud('following')
            control._wait_jog_tracking(observer, cfg, previous_q, set(range(6)), cancelled)
            if widths is not None:
                verify_until = time.monotonic() + .8
                while True:
                    width = measured_gripper_width(sample())
                    if width is not None and abs(width-widths[-1]) <= .002:
                        break
                    if cancelled():
                        raise InterruptedError('回放握键已松开')
                    if time.monotonic() >= verify_until:
                        raise RecoverableTrackingError('回放夹爪终点未确认')
                    bridge.wait_until(time.monotonic()+period, cancelled)
            print('REPLAY_COMPLETE', sent, flush=True)

        session_reference = None
        stroke_start = start
        previous = None
        results = deque(maxlen=2 if args.continuous else args.clutches)
        require_release_after = time.monotonic()
        last_stop = ''
        if on_ready is not None:
            on_ready()
        while not stop.is_set() and (args.continuous or cycle < args.clutches):
            cycle += 1
            firmware_trial_deadline = math.inf
            if collection is not None:
                collection.previous_buttons = None
            model.hold(invalidate=True)
            lost.clear()
            interrupt_reason = None
            input_loss_detail = None
            print('READY', cycle, side, 'angles_deg', np.degrees(stroke_start).round(3).tolist(),
                  'speed_deg_s', None if args.stairvla else args.speed_deg_s, 'target_hz', command_hz,
                  'high_follow_requested', args.high_follow, 'wrist_crossing', args.wrist_crossing,
                  'response_profile', selected_firmware_percent(), 'stream_30', args.stream_30,
                  'tracking_stall_guard', stream_lead is not None, flush=True)
            previous = None
            observed_epoch = inbox[2]
            deadline = time.monotonic() + 150.
            while not stop.is_set() and (args.continuous or time.monotonic() < deadline):
                incoming, released, epoch = inbox
                if args.continuous and epoch != observed_epoch:
                    observed_epoch = epoch
                    model.hold(invalidate=True)
                if collection is not None:
                    fresh = (incoming is not None and time.monotonic()-incoming[0].received <= input_timeout)
                    was_replaying = collection.replay is not None
                    if not args.replay_latest:
                        switch_firmware = collection.update(
                            incoming if fresh else None, both_released(incoming),
                            True, new_frame=fresh and incoming is not previous)
                        if firmware_selectable and switch_firmware:
                            try:
                                state = bridge.driver_state()
                                if state['gate_open'] or state['stop_latched'] or not state['ready'] or state['fault'] is not False:
                                    raise ValueError('右臂尚未确认保持')
                                control.measured_snapshot(live, cfg, require_stationary=True)
                                if not both_released(inbox[0]):
                                    raise ValueError('请松开两侧握键')
                                percent = 10 if collection.firmware_percent == 100 else 100
                                collection.set_firmware_percent(percent)
                            except Exception as exc:
                                last_stop = f'切档未生效 · {exc}'
                            else:
                                require_release_after = time.monotonic()
                                model.hold(invalidate=True)
                                last_stop = f'已选择固件 {percent}% · 重新握住生效'
                                print('QUEST_FIRMWARE_SELECTED', percent, flush=True)
                    if was_replaying != (collection.replay is not None):
                        require_release_after = time.monotonic()
                        model.hold(invalidate=True)
                last_rx = model.sim.last_rx
                if args.continuous and last_rx is not None and time.monotonic() - last_rx > SHORT_TRACKING_GAP:
                    model.sim.calibration['calibrated'] = False
                if incoming is None or time.monotonic()-incoming[0].received > input_timeout:
                    model.hold(invalidate=True)
                    hud('input', last_stop)
                elif incoming is not previous:
                    previous = incoming
                    hand, packet = incoming
                    if not args.continuous and session_reference is not None and hand.reference != session_reference:
                        raise InterruptedError('两段之间 Quest 会话或参考系已改变')
                    released_since_start = released is not None and released[0].received > require_release_after
                    if (released_since_start and released[0].seq < hand.seq and
                            not model.hand['grip'] and model.hand['needs_release']):
                        model.ingest(released[1], released[0].received)
                    model.ingest(packet, hand.received)
                    phase = ('calibrate' if not model.sim.calibration['calibrated'] else
                             'ready' if released_since_start else 'release')
                    hud(phase, last_stop)
                    if released_since_start and model.sim.calibration['calibrated'] and model.hand['grip']:
                        active = (hand, epoch)
                        session_reference = hand.reference
                        require_release_after = hand.received
                        break
                time.sleep(.01)
            else:
                if stop.is_set():
                    break
                raise TimeoutError(f'未收到已校准的{controller}重新握键')
            publishers = node.get_publishers_info_by_topic(raw_topic)
            if [(p.node_namespace, p.node_name) for p in publishers] != [('/quest3_sim', 'quest_bridge')]:
                raise ValueError('Quest 输入来源不是唯一的桥接节点')
            if collection is not None and collection.replay is not None:
                replay_ok = False
                replay_protection = False
                try:
                    with motion_lock():
                        try:
                            current = wait_idle(None, cancelled)
                            sample()
                            run_replay(np.asarray(current))
                            replay_ok = True
                        finally:
                            bridge._close_motion()
                except InterruptedError:
                    replay_protection = interrupt_reason == 'input_lost'
                    collection.message = '回放已停止 · 右臂保持'
                except (ValueError, TimeoutError, LocalMotionLimit) as exc:
                    replay_protection = True
                    collection.message = str(exc)
                    print('REPLAY_STOP', str(exc), flush=True)
                finally:
                    started = collection.replay['started']
                    if started or replay_ok:
                        collection.exit_replay()
                    if replay_ok:
                        collection.message = '回放完成 · 右臂保持'
                    active = None
                    require_release_after = time.monotonic()
                    last_stop = collection.message
                    hud('holding', last_stop, immediate=True, protection_stop=replay_protection)
                    try:
                        replay_gate = bridge.driver_state()['gate_open']
                    except ValueError:
                        replay_gate = None
                    print('REPLAY_RESULT', json.dumps(dict(started=started, completed=replay_ok,
                          reason=last_stop, gate_open=replay_gate),
                          ensure_ascii=False), flush=True)
                try:
                    stroke_start = wait_idle(None, stop.is_set, reporting_hold=True)
                except control.JointLimitError as exc:
                    if not stay_online:
                        raise
                    stroke_start = wait_for_recovery(str(exc), sample, joint_limit=True)
                    if stroke_start is None:
                        break
                    model.sim.release()
                    require_release_after = time.monotonic()
                    last_stop = '关节已回到范围内 · 松开后重新握住'
                except (ValueError, TimeoutError, InterruptedError) as exc:
                    hud('stopped', str(exc), immediate=True, protection_stop=True)
                    break
                if args.replay_latest and started:
                    hud('stopped', last_stop, immediate=True, protection_stop=replay_protection)
                    break
                continue
            current = stroke_start
            commands = 0
            moving_commands = 0
            ik_limited_streak = 0
            lead_limited_frames = 0
            max_command_lead = 0.
            gripper_commands = 0
            joint_limit_frames = {}
            cartesian_limit_frames = {}
            tracking_wait_max = 0.
            tracking_wait_over_20ms = 0
            input_age_total = 0.
            input_age_max = 0.
            first_sent = last_sent = None
            stop_reason = 'cycle_time_limit'
            planned_limit = None
            hold_command_error = None
            joint_limit_stop = None
            wrist_guard_stop = False
            tracking_recovery = False
            stream = StreamTracking(tolerance, stream_lead, cfg['feedback_timeout_s']) if args.stream_30 else None
            with motion_lock():
                try:
                    if cancelled():
                        raise InterruptedError(f'{controller}输入在开始前失效')
                    expected_pose = None if args.continuous else stroke_start
                    current = wait_idle(expected_pose, cancelled)
                    sample()
                    gripper = (TriggerClutch(grip_width, gripper_max_width)
                               if args.continuous and not args.firmware_100 and grip_width is not None else None)
                    grip_goal = None
                    model.anchor_at_measurement(current)
                    previous_target = list(current)
                    if cancelled():
                        raise InterruptedError(f'{controller}输入在开始前失效')
                    # Use the same guarded six-axis admission as saved-pose return.
                    if args.continuous:
                        open_follow_when_stationary(bridge, follow_peak, cancelled)
                    else:
                        bridge._open('joint_return', speed)
                    if args.firmware_100:
                        firmware_trial_deadline = time.monotonic() + QUEST_FULL_SPEED_TRIAL_SECONDS - .8
                    if cancelled():
                        raise InterruptedError('握键输入在开始前失效')
                    if not args.stairvla:
                        control._wait_jog_tracking(observer, cfg, previous_target, set(range(6)), cancelled)
                    if cancelled():
                        raise InterruptedError('握键输入已解除')
                    print('FOLLOWING', cycle, 'first_target_deg', np.degrees(previous_target).round(3).tolist(), flush=True)
                    bridge.command_joints(previous_target)
                    sent_hz = 0.
                    hud('following', immediate=True)
                    first_sent = last_sent = time.monotonic()
                    next_tick = last_sent + period
                    deadline = firmware_trial_deadline if args.firmware_100 else last_sent + RUN_SECONDS
                    while (args.continuous and not args.firmware_100) or time.monotonic() < deadline:
                        bridge.wait_until(next_tick, cancelled)
                        if stream is None:
                            tracking_started = time.monotonic()
                            control._wait_jog_tracking(observer, cfg, previous_target, set(range(6)), cancelled)
                            tracking_wait = time.monotonic() - tracking_started
                            tracking_wait_max = max(tracking_wait_max, tracking_wait)
                            tracking_wait_over_20ms += tracking_wait > .02
                        else:
                            snapshot = sample()
                            stream.observe(previous_target, snapshot, time.monotonic())
                        incoming = inbox[0]
                        if cancelled() or incoming is None or incoming[0].reference != active[0].reference:
                            raise InterruptedError('握键输入已解除')
                        if incoming is not previous:
                            previous = incoming
                            model.ingest(incoming[1], incoming[0].received)
                        try:
                            now = time.monotonic()
                            elapsed = now - last_sent
                            dt = min(period, elapsed)
                            target = model.step(now, dt, elapsed_dt=elapsed if responsive_follow else None,
                                                measured_joints=latest_joint_feedback, lead=stream_lead)
                        except WristCrossing as request:
                            wait_previous_target = stream is not None
                            print('WRIST_CROSSING_REQUEST', request.axis+1,
                                  'wait_previous_target', wait_previous_target, flush=True)
                            if wait_previous_target:
                                control._wait_jog_tracking(observer, cfg, previous_target, set(range(6)), cancelled)
                            held = cross_wrist(request)
                            gripper = (TriggerClutch(grip_width, gripper_max_width)
                                       if not args.firmware_100 and grip_width is not None else None)
                            grip_goal = None
                            if cancelled():
                                raise InterruptedError('握键输入已解除')
                            hud('holding', '过零后等待停稳并恢复跟随', immediate=True)
                            retries = open_follow_when_stationary(bridge, speed, cancelled)
                            previous_target = sample()['joints_rad']
                            if max(abs(a-b) for a,b in zip(previous_target, held)) > cfg['joint_tracking_tolerance_rad']:
                                raise ValueError('过零后姿态变化超过跟踪容差')
                            model.finish_crossing(previous_target, request)
                            if cancelled():
                                raise InterruptedError('握键输入已解除')
                            bridge.command_joints(previous_target)
                            if stream is not None:
                                stream = StreamTracking(tolerance, stream_lead, cfg['feedback_timeout_s'])
                            print('FOLLOW_RESUMED', f'stationary_retries={retries}',
                                  'response_percent_requested', selected_firmware_percent(), flush=True)
                            if selected_firmware_percent() == 100:
                                hud('following', '过零已确认 · 已恢复 100% 跟随', immediate=True)
                            last_sent = time.monotonic()
                            next_tick = last_sent + period
                            continue
                        except LocalMotionLimit as exc:
                            planned_limit = str(exc)
                            stop_reason = 'planned_limit'
                            break
                        if cancelled() or not model.active:
                            raise InterruptedError('握键输入已解除')
                        grip_goal = None
                        if gripper is not None and grip_width is not None:
                            trigger = float(incoming[1]['hands'][side]['buttons'][0]['value'])
                            grip_goal = gripper.update(trigger, grip_width, dt)
                        elif gripper is not None:
                            if gripper.commanded:
                                raise ValueError('夹爪反馈丢失')
                            gripper = None
                        if cancelled():
                            raise InterruptedError('握键输入已解除')
                        if grip_goal is None:
                            bridge.command_joints(target)
                        else:
                            bridge.command_joints(target, gripper_width=grip_goal)
                            gripper_commands += 1
                        last_sent = time.monotonic()
                        input_age = last_sent - incoming[0].received
                        input_age_total += input_age
                        input_age_max = max(input_age_max, input_age)
                        moving_commands += np.max(np.abs(target-previous_target)) > 1e-9
                        if stream is not None:
                            max_command_lead = max(max_command_lead, float(np.max(np.abs(target-latest_joint_feedback))))
                            lead_limited_frames += model.lead_limited
                        previous_target = target
                        commands += 1
                        sent_hz = commands / (last_sent-first_sent)
                        limited = model.limiting_joint
                        if limited is not None:
                            joint_limit_frames[limited] = joint_limit_frames.get(limited, 0) + 1
                        face = model.limiting_face
                        ik_limited_streak = ik_limited_streak+1 if model.ik_limited or face else 0
                        unreachable = ik_limited_streak >= 6
                        note = f'J{limited} 接近边界 · 按可达方向跟随' if limited else ''
                        if model.lead_limited:
                            note = '关节正在跟进 · 已缩小步长'
                        if face:
                            cartesian_limit_frames[face] = cartesian_limit_frames.get(face, 0) + 1
                            note = f'{face} 工作区边界 · 往内移动可继续'
                        if unreachable and not face:
                            note = '目标位姿受限 · 调整手柄位置或朝向'
                        hud('following', note, unreachable=unreachable)
                        next_tick += period
                        if last_sent >= next_tick:
                            next_tick = last_sent if args.stairvla else last_sent + period
                except (InterruptedError, TimeoutError) as exc:
                    if isinstance(exc, TimeoutError) and not cancelled():
                        raise
                    if stop.is_set():
                        stop_reason = 'shutdown'
                    elif interrupt_reason:
                        stop_reason = interrupt_reason
                    elif time.monotonic() >= firmware_trial_deadline:
                        stop_reason = 'cycle_time_limit'
                    else:
                        stop_reason = 'input_lost'
                except WristZeroRegion as exc:
                    stop_reason = str(exc)
                    wrist_guard_stop = args.wrist_crossing
                except WristCrossingDeferred as exc:
                    planned_limit = str(exc)
                    stop_reason = 'planned_limit'
                except RecoverableTrackingError as exc:
                    stop_reason = str(exc)
                    tracking_recovery = args.continuous
                except control.JointLimitError as exc:
                    stop_reason = joint_limit_stop = str(exc)
                except ValueError as exc:
                    stop_reason = str(exc)
                finally:
                    try:
                        bridge._close_motion()
                    except (ValueError, TimeoutError) as exc:
                        hold_command_error = str(exc)
                    finally:
                        active = None
                        grip_goal = None
            detail = (input_loss_detail or f'超过 {input_timeout*1000:.0f} ms 未收到有效手柄帧') if stop_reason == 'input_lost' else None
            last_stop = planned_limit or detail or stop_reason
            hud('holding', last_stop, immediate=True,
                protection_stop=stop_reason not in ('grip_released','shutdown','cycle_time_limit'))
            result = dict(cycle=cycle, commands=commands, moving_commands=int(moving_commands),
                          gripper_commands=gripper_commands, stream_30=args.stream_30,
                          backend='stairvla' if args.stairvla else 'standard',
                          tracking_stall_guard=stream.lead is not None if stream is not None else None,
                          firmware_percent=selected_firmware_percent(),
                          lead_limited_frames=lead_limited_frames, max_command_lead_deg=round(math.degrees(max_command_lead),3),
                          stop_reason=stop_reason,
                          input_loss_detail=detail, joint_limit_frames=joint_limit_frames,
                          cartesian_limit_frames=cartesian_limit_frames,
                          command_hz=round(commands/(last_sent-first_sent), 2) if commands else 0.,
                          input_age_mean_ms=round(1000. * input_age_total / commands, 1) if commands else None,
                          input_age_max_ms=round(1000. * input_age_max, 1) if commands else None,
                          planned_limit=planned_limit,
                          tracking_wait_max_ms=round(1000.*tracking_wait_max, 1),
                          tracking_wait_over_20ms=tracking_wait_over_20ms,
                          start_deg=np.degrees(current).round(3).tolist())
            if hold_command_error is not None:
                result['hold_command_error'] = hold_command_error
                last_stop += ' · 保持请求失败：' + hold_command_error
                try:
                    measured = control.measured_snapshot(live, cfg)
                    control.check_manufacturer_position(cfg, measured['joints_rad'])
                except control.JointLimitError as exc:
                    joint_limit_stop = str(exc)
                except ValueError:
                    pass
            else:
                try:
                    after = wait_idle(None, lambda:False, reporting_hold=True)
                    result['final_angles_deg'] = np.degrees(after).round(3).tolist()
                except (ValueError, TimeoutError) as exc:
                    result['hold_check_error'] = str(exc)
                    last_stop += ' · 保持回读未确认：' + str(exc)
                    if isinstance(exc, control.JointLimitError):
                        joint_limit_stop = str(exc)
            if joint_limit_stop:
                result['joint_limit'] = joint_limit_stop
            try:
                result['gate_open'] = bridge.driver_state()['gate_open']
            except ValueError:
                result['gate_open'] = None
            results.append(result)
            print('CYCLE_RESULT', json.dumps(result, ensure_ascii=False), flush=True)
            if 'hold_command_error' in result or 'hold_check_error' in result:
                if not stay_online or stop.is_set():
                    hud('stopped', last_stop, immediate=True, protection_stop=True)
                    break
                tracking_recovery = True
            if args.firmware_100:
                hud('stopped', '100% 固件试动结束 · 右臂保持', immediate=True)
                break
            rearm_reasons = ('grip_released', 'planned_limit', 'input_lost')
            if args.continuous:
                rearm_reasons += (STATIONARY_FEEDBACK_REQUIRED,)
            if not (tracking_recovery or (stay_online and joint_limit_stop) or wrist_guard_stop
                    or stop_reason in rearm_reasons) or stop.is_set():
                hud('stopped', stop_reason, immediate=True)
                break
            if not (tracking_recovery or joint_limit_stop):
                try:
                    sample()
                except control.JointLimitError as exc:
                    if not stay_online:
                        raise
                    joint_limit_stop = str(exc)
                except ValueError as exc:
                    print('REARM_BLOCKED', str(exc), flush=True)
                    hud('stopped', str(exc), immediate=True)
                    break
            if tracking_recovery or joint_limit_stop:
                recovered = wait_for_recovery(joint_limit_stop or last_stop, sample,
                                              joint_limit=bool(stay_online and joint_limit_stop))
                if recovered is None:
                    break
                stroke_start = recovered
                require_release_after = time.monotonic()
                model.sim.release()
                last_stop = ('关节已回到范围内 · 松开后重新握住' if joint_limit_stop else
                             '已确认停稳 · 重新握住继续')
                continue
            if stop_reason == 'input_lost':
                model.sim.release()
                require_release_after = time.monotonic()
                if args.continuous:
                    print('REARM', 'release the grip before retrying; press left X if the reference reset or tracking stayed lost',
                          flush=True)
                else:
                    model.sim.calibration['calibrated'] = False
                    print('RECALIBRATE', 'restore both controllers, release grips, press left X', flush=True)
            stroke_start = after
        try:
            gate_open = bridge.driver_state()['gate_open']
        except ValueError:
            gate_open = None
        print('RESULT', json.dumps(dict(cycle_count=cycle, cycles=list(results),
              maximum_measured_tcp_mm=round(max_tcp*1000., 2),
              maximum_measured_tcp_rotation_deg=round(math.degrees(max_rotation), 2),
              measured_joint_maximum_delta_deg=np.degrees(max_joint).round(3).tolist(),
              gate_open=gate_open), ensure_ascii=False), flush=True)
    except Exception as exc:
        hud('stopped', str(exc), immediate=True)
        raise
    finally:
        if bridge is not None and bridge.motion_open:
            try:
                bridge.call('hold')
            except (ValueError, TimeoutError) as exc:
                print('QUEST_HOLD_CLOSE', str(exc), flush=True)
        if collection is not None:
            try:
                collection.close()
            except Exception as exc:
                print('QUEST_COLLECTION_CLOSE', str(exc), flush=True)
        if bridge is not None:
            bridge.close()
        executor.shutdown(timeout_sec=2)
        thread.join(timeout=3)
        node.destroy_node()
        context.try_shutdown()


if __name__ == '__main__':
    main()
