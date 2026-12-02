"""Continue a verified right-arm hold in the local joint control panel."""
import argparse
import fcntl
import math
from pathlib import Path
import re
import time

if __package__:
    from .j1_handover import check_host, make_preview_config, sample, save_config
else:
    from j1_handover import check_host, make_preview_config, sample, save_config
from piperx_shell_capture import robot_control as control
from piperx_shell_capture.core import atomic_json


ROOT = Path.home() / 'agx_arm_ws/right_j1_handover'
CONFIG = ROOT / 'operator_panel.yaml'
ALL_AXES_CONFIG = ROOT / 'operator_axes.yaml'
INTEGRATED_CONFIG = ROOT.parent / 'robot_control_config/integrated_right.yaml'
OWNER = 'piperx_shell_capture.robot_control_driver'
DEFAULT_JOG_SPEED_RAD_S = .005
MAX_JOG_SPEED_RAD_S = .025
ANGLE_TOLERANCE = math.radians(.03)
J5_AXIS = 4
J5_ZERO_BAND = math.radians(.32)
J5_CROSSING_ANGLE = math.radians(.42)
QUEST_FOLLOW_HZ = 30
QUEST_FOLLOW_MAX_SPEED = math.radians(8.)
QUEST_RESPONSE_SPEED_PERCENT = 6
QUEST_RESPONSE_SPEED_OPTIONS = (QUEST_RESPONSE_SPEED_PERCENT, 7, 10, 100)
QUEST_FULL_SPEED_TRIAL_SECONDS = 6.
QUEST_FOLLOW_COMMAND_TIMEOUT = .35
QUEST_STAIRVLA_TIMEOUT = .5
QUEST_STAIRVLA_MODE_REFRESH = 1.
QUEST_FOLLOW_MAX_TRACKING_PAUSE = 1.5
QUEST_HIGH_FOLLOW_FIRMWARE = frozenset({'S-V1.9-1'})
QUEST_GRIPPER_MAX_WIDTH_M = control.DEFAULT_GRIPPER_MAX_WIDTH_M
QUEST_GRIPPER_MAX_LEAD_M = .006
QUEST_GRIPPER_ZERO_UNDERRUN_M = .002
GRIPPER_FAULTS = ('voltage_too_low', 'motor_overheating', 'driver_overcurrent',
                  'driver_overheating', 'sensor_status', 'driver_error_status')


def normalize_quest_gripper_width(width, max_width=QUEST_GRIPPER_MAX_WIDTH_M):
    if (not isinstance(width, (int, float)) or
            not -QUEST_GRIPPER_ZERO_UNDERRUN_M <= width <= max_width):
        raise ValueError('夹爪回读开度超限')
    return max(0., float(width))


def motor_speed_limit(cfg):
    motor_limits = cfg.get('jog_motor_velocity_limits_rad_s')
    if motor_limits is None:
        return None
    limit = float(min(control.finite_vector(motor_limits, 6, 'joint velocity limits')))
    if limit <= 0:
        raise ValueError('缺少有效的设备速度参数')
    return limit


def configured_jog_speed(cfg):
    if cfg.get('left_initial_handover'):
        return cfg['max_joint_speed_rad_s']
    limit = motor_speed_limit(cfg)
    if limit is None:
        return MAX_JOG_SPEED_RAD_S
    if cfg.get('integrated_control'):
        return limit
    return limit * cfg['speed_percent'] / 100


def motion_speed_settings(cfg, planned_peak=None):
    if cfg.get('left_initial_handover'):
        peak = cfg['max_joint_speed_rad_s'] if planned_peak is None else planned_peak
        if not math.isfinite(peak) or not 0. < peak <= cfg['max_joint_speed_rad_s'] + 1e-9:
            raise ValueError('左臂首次交接的速度上限已生效')
        return cfg['speed_percent'], peak
    limit = motor_speed_limit(cfg)
    default_pct = cfg['speed_percent']
    if planned_peak is None:
        return default_pct, MAX_JOG_SPEED_RAD_S if limit is None else limit * default_pct / 100
    if limit is None:
        raise ValueError('缺少设备实测速度限位，无法选择固件速度')
    if not math.isfinite(planned_peak) or not 0 <= planned_peak <= limit + 1e-9:
        raise ValueError('规划峰值超出设备速度限位')
    return max(1, min(100, math.ceil(100 * planned_peak / limit - 1e-12))), planned_peak


def plan_control_motion(cfg, current, target, speed_rad_s, *, acceleration_rad_s2=None):
    if not math.isfinite(speed_rad_s) or speed_rad_s <= 0:
        raise ValueError('请输入大于零的有效速度，单位 °/s')
    if acceleration_rad_s2 is None:
        acceleration_rad_s2 = cfg['max_joint_accel_rad_s2']
    if not math.isfinite(acceleration_rad_s2) or acceleration_rad_s2 <= 0:
        raise ValueError('请输入大于零的有效加速度，单位 °/s²')
    motor_limits = cfg.get('jog_motor_acceleration_limits_rad_s2')
    accel_limit = (cfg['max_joint_accel_rad_s2'] if motor_limits is None else
                   float(min(control.finite_vector(motor_limits, 6, 'joint acceleration limits'))))
    if accel_limit <= 0:
        raise ValueError('缺少有效的设备加速度参数')
    speed = min(speed_rad_s, configured_jog_speed(cfg))
    acceleration = min(acceleration_rad_s2, accel_limit)
    span = max(hi - lo for lo, hi in cfg['joint_limits_rad'])
    duration = max(1., 1.5 * span / speed, math.sqrt(6 * span / acceleration))
    if not math.isfinite(duration):
        raise ValueError('速度或加速度太接近零，无法表示规划时长')
    planning_cfg = dict(cfg, max_joint_speed_rad_s=speed, max_joint_accel_rad_s2=acceleration,
                        max_duration_s=duration, stream_joint_plan=True)
    return control.joint_plan(planning_cfg, current, target)


def plan_jog(cfg, current, axis, step_deg, speed_rad_s, *, acceleration_rad_s2=None):
    lo, hi = cfg['joint_limits_rad'][axis]
    target = list(current)
    target[axis] = max(lo, min(hi, current[axis] + math.radians(step_deg)))
    if abs(target[axis] - current[axis]) < 1e-9:
        raise ValueError(f'J{axis+1} 已到设备关节限位')
    plan = plan_control_motion(cfg, current, target, speed_rad_s, acceleration_rad_s2=acceleration_rad_s2)
    if not cfg.get('integrated_control') or axis != J5_AXIS:
        return plan
    start, goal = current[axis], target[axis]
    if abs(goal) <= J5_ZERO_BAND:
        raise ValueError('J5 目标落在零位回读死区，无法确认到位。请调整点动步长。')
    if abs(start) > J5_ZERO_BAND and start * goal > 0:
        return plan
    exit_angle = math.copysign(min(abs(goal), J5_CROSSING_ANGLE), goal)
    speed = min(speed_rad_s, configured_jog_speed(cfg))
    entry = start
    if start * goal < 0 and speed < j5_crossing_required_speed(cfg, start, exit_angle):
        entry = math.copysign(min(abs(start), J5_CROSSING_ANGLE), start)
    check_j5_crossing_lead(cfg, entry, exit_angle, speed)
    plan['j5_crossing'] = dict(entry=entry, exit=exit_angle, speed=speed, acceleration=acceleration_rad_s2)
    return plan


def j5_crossing_required_speed(cfg, start, target):
    # Match the driver's lead check for a single-axis Move J command.
    slack = cfg['joint_tracking_tolerance_rad'] + ANGLE_TOLERANCE
    return max(0., (abs(target - start) - slack) * cfg['hz'])


def check_j5_crossing_lead(cfg, start, target, speed):
    required = j5_crossing_required_speed(cfg, start, target)
    if speed + 1e-12 < required:
        minimum = math.ceil(math.degrees(required) * 10 - 1e-9) / 10
        raise ValueError(f'J5 过零需要设置至少 {minimum:.1f}°/s；当前速度不足，未下发过零目标。')


def run_j5_crossing(bridge, cfg, plan, cancelled):
    crossing = plan['j5_crossing']
    original = plan['current_rad']
    goal = plan['target_rad']
    speed = crossing['speed']
    generation = bridge.latch.check()

    def check_active():
        if cancelled():
            raise InterruptedError('已松开 J5 点动按钮')
        bridge.latch.check(generation)

    def at_angle(value):
        target = list(original)
        target[J5_AXIS] = value
        return target

    def run_segment(start, target, *, crossing_entry=False):
        if abs(start[J5_AXIS] - target[J5_AXIS]) > 1e-9:
            segment = plan_control_motion(cfg, start, target, speed, acceleration_rad_s2=crossing['acceleration'])
            segment_cfg = cfg
            if crossing_entry:
                segment_cfg = dict(cfg, return_tolerance_rad=cfg['joint_tracking_tolerance_rad'])
            control.execute_joint_plan(bridge, segment_cfg, segment, bridge.latch, cancelled)
        control._wait_jog_tracking(bridge, cfg, target, {J5_AXIS}, cancelled)

    with control.manual_motion_lock(cfg):
        check_active()
        measured = bridge.sample()['joints_rad']
        if max(abs(a-b) for a, b in zip(measured, original)) > ANGLE_TOLERANCE:
            raise ValueError('J5 点动起点已变化，请松手后重新点动')
        entry = at_angle(crossing['entry'])
        exit_target = at_angle(crossing['exit'])
        try:
            bridge._open('joint', speed)
            run_segment(original, entry, crossing_entry=True)
            before = bridge.sample()
            measured = before['joints_rad'][J5_AXIS]
            check_j5_crossing_lead(cfg, measured, exit_target[J5_AXIS], speed)
            check_active()
            bridge.command_joints(exit_target)
            bridge.wait_until(time.monotonic() + 1 / cfg['hz'], cancelled)
            control._wait_jog_tracking(bridge, cfg, exit_target, {J5_AXIS}, cancelled)
            check_active()
            after = bridge.sample()
            angle = after['joints_rad'][J5_AXIS]
            if (after['joint_source_timestamp_ns'] <= before['joint_source_timestamp_ns'] or
                    max(abs(a-b) for a, b in zip(after['joints_rad'], exit_target)) > cfg['joint_tracking_tolerance_rad'] or
                    angle * exit_target[J5_AXIS] <= 0 or abs(angle) <= J5_ZERO_BAND):
                raise ValueError('J5 未确认离开零位回读死区，已请求保持')
            if exit_target[J5_AXIS] != goal[J5_AXIS]:
                run_segment(at_angle(angle), goal)
            return dict(reached=True, gripper_commanded=False)
        finally:
            bridge._close_motion()


def configuration_path(all_axes=False, integrated=False):
    if integrated:
        return INTEGRATED_CONFIG
    return ALL_AXES_CONFIG if all_axes else CONFIG


def prepare(expected_generation, *, all_axes=False, integrated=False):
    check_host()
    latch = control.StopLatch()
    latch.check(expected_generation)
    path = configuration_path(all_axes, integrated)
    if path.exists() and (integrated or control.load_control_config(path).get('test_entry_hold_generation') == expected_generation):
        raise ValueError('本次保持已建立试验范围，请使用现有配置')
    readback = sample(('1',), allow_brief_speed_spikes=all_axes or integrated)
    if readback['motion_mode'] != '1' or not readback['motors_enabled']:
        raise ValueError('需要已确认的 Move J 和六轴使能状态')
    latch.check(expected_generation)
    cfg = make_preview_config(readback)
    cfg.pop('handover_hold_only')
    cfg.update(commissioned=True, dynamic_test_scope=False,
               test_entry_hold_generation=expected_generation, test_expires_unix=time.time() + 1800,
               commissioning_note='Held right-arm continuation. J1 only. Local clearance confirmation required.')
    if all_axes or integrated:
        cfg.update(control_profile='manual', operator_joint_jog=True,
                   joint_limits_rad=cfg['manufacturer_joint_limits_rad'],
                   tool_configuration_id='original_gripper_FLANGE_joint_jog_' + cfg['joint_test_session'],
                   commissioning_note='Held right-arm continuation. Single-axis jog only. Local clearance confirmation required.')
    if integrated:
        cfg.pop('test_entry_hold_generation')
        cfg.pop('test_expires_unix')
        hardware = control.load_control_config(ROOT.parent / 'robot_control_config/hardware.yaml')
        cfg.update(integrated_control=True, pose_root=hardware['pose_root'],
                   tool_configuration_id='original_gripper_FLANGE_right_integrated_v1',
                   commissioning_note='Right-arm Move J tested on site. Joint control and measured poses; Cartesian pending.')
    control.require_manual_commissioning(cfg)
    save_config(cfg, path)
    print(path, flush=True)


def require_session(cfg):
    control.require_manual_commissioning(cfg)
    if (cfg.get('operator_joint_jog') and not cfg.get('integrated_control') and
            not time.time() < cfg['test_expires_unix']):
        raise ValueError('关节点动测试会话已到期')


def load_config(*, all_axes=False, integrated=False):
    cfg = control.load_control_config(configuration_path(all_axes, integrated))
    require_session(cfg)
    generation = cfg.get('test_entry_hold_generation')
    if integrated and cfg.get('integrated_control') is True and cfg.get('operator_joint_jog') is True:
        if cfg['control_profile'] == 'manual' and generation is None:
            return cfg
        raise ValueError('需要右臂采集工作台的关节控制配置')
    profile_ok = (cfg['control_profile'] == 'manual' and cfg.get('operator_joint_jog') is True
                  if all_axes else cfg['control_profile'] == 'joint_test')
    if (not profile_ok or cfg.get('dynamic_test_scope') or
            type(generation) is not int or generation <= 0 or 'test_entry_reset_generation' in cfg):
        raise ValueError('此入口需要当前姿态保持已确认的右臂点动配置')
    return cfg


def held_driver_type(base):
    class HeldJointDriver(base):
        def __init__(self, cfg):
            self.jog_origin = None
            self.jog_axis = None
            self.active_peak_rad_s = 0.
            self.group_return = False
            self.quest_follow_active = False
            self.quest_lease = None
            self.quest_last_heartbeat = 0.
            self.quest_high_active = False
            self.quest_stairvla = False
            self.quest_last_mode = 0.
            self.quest_full_speed = False
            self.quest_full_deadline = None
            self.quest_gripper_commanded = False
            self.hold_recovery_required = bool(cfg.get('operator_joint_jog'))
            super().__init__(cfg)
            if cfg.get('operator_joint_jog'):
                if not cfg.get('integrated_control'):
                    self.latch.check(cfg['test_entry_hold_generation'])
                self.test_prepared = False

        def _load_parameters(self):
            from rclpy.parameter import Parameter
            super()._load_parameters()
            # Speed is applied with an explicit Move J acknowledgement at gate open.
            self.speed_percent = 0
            self.set_parameters([Parameter('speed_percent', value=0)])

        def _setup_subscribers(self):
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
            self.create_subscription(JointState, 'control/move_j', self._move_j_callback, 1)
            if self.platform_cfg.get('integrated_control'):
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                self.create_subscription(String, 'control/quest_heartbeat', self._quest_heartbeat, qos)

        def _setup_services(self):
            from rcl_interfaces.srv import SetParametersAtomically
            from std_srvs.srv import SetBool, Trigger
            self.create_service(Trigger, 'platform/emergency_stop', self.stop_callback,
                                callback_group=self.platform_group)
            self.create_service(Trigger, 'platform/hold', self.hold_callback,
                                callback_group=self.platform_group)
            self.create_service(SetBool, 'control_enable', self._control_gate_callback,
                                callback_group=self.platform_group)
            if self.platform_cfg.get('operator_joint_jog'):
                self.create_service(Trigger, 'platform/return_can', self.return_can_callback)
            if self.platform_cfg.get('integrated_control'):
                self.create_service(SetBool, 'platform/return_gate', self._return_gate_callback,
                                    callback_group=self.platform_group)
                self.create_service(SetParametersAtomically, 'platform/open_joint_motion', self._open_joint_motion,
                                    callback_group=self.platform_group)
                self.create_service(SetBool, 'enable_agx_arm', self.enable_callback)
                self.create_service(Trigger, 'platform/reset_stop', self.reset_after_stop)
                self.quest_watchdog = self.create_timer(.025, self._check_quest_command_timeout)

        def _held_mode(self, *, newer_than=None):
            status = self.agx_arm.get_arm_status()
            if status is None or not 0 <= time.time() - status.timestamp <= 1:
                return False
            if newer_than is not None and status.timestamp <= newer_than:
                return False
            arm = status.msg
            return (int(arm.ctrl_mode), int(arm.mode_feedback), int(arm.arm_status), int(arm.err_code)) == (1, 1, 0, 0)

        def _control_gate_callback(self, request, response):
            return self._set_control_gate(request, response, group_return=False)

        def _return_gate_callback(self, request, response):
            return self._set_control_gate(request, response, group_return=True)

        def _open_joint_motion(self, request, response):
            from rcl_interfaces.msg import ParameterType
            from std_srvs.srv import SetBool

            values = {parameter.name: parameter.value for parameter in request.parameters}
            required = {'peak_speed_rad_s', 'return_pose'}
            optional = {'quest_high_follow', 'quest_lease', 'quest_response', 'quest_continuous_100'}
            if (len(request.parameters) != len(values) or not required <= values.keys() <= required | optional or
                    values['peak_speed_rad_s'].type != ParameterType.PARAMETER_DOUBLE or
                    values['return_pose'].type != ParameterType.PARAMETER_BOOL):
                response.result.successful = False
                response.result.reason = '运动请求必须包含规划峰值和返程类型'
                return response
            quest_high = values.get('quest_high_follow')
            lease = values.get('quest_lease')
            response_profile = values.get('quest_response')
            if lease is not None and (quest_high is None or lease.type != ParameterType.PARAMETER_STRING or
                                      not re.fullmatch(r'[a-f0-9]{32}', lease.string_value)):
                response.result.successful = False
                response.result.reason = 'Quest 会话标识无效'
                return response
            peak = values['peak_speed_rad_s'].double_value
            group_return = values['return_pose'].bool_value
            continuous_100 = values.get('quest_continuous_100')
            namespace = self.platform_cfg.get('namespace')
            stairvla = (quest_high is not None and quest_high.bool_value and
                        continuous_100 is not None and namespace in ('/left', '/right'))
            if quest_high is not None and (quest_high.type != ParameterType.PARAMETER_BOOL or
                    not group_return or not self.platform_cfg.get('integrated_control') or
                    (peak != 0. if stairvla else not 0. < peak <= QUEST_FOLLOW_MAX_SPEED) or
                    (quest_high.bool_value and self.firmware_version not in QUEST_HIGH_FOLLOW_FIRMWARE)):
                response.result.successful = False
                response.result.reason = 'Quest 跟随配置、速度或高跟随固件未获验收'
                return response
            response_percent = None
            if response_profile is not None:
                if response_profile.type == ParameterType.PARAMETER_BOOL and response_profile.bool_value:
                    response_percent = QUEST_RESPONSE_SPEED_PERCENT
                elif response_profile.type == ParameterType.PARAMETER_INTEGER:
                    response_percent = response_profile.integer_value
                if (response_percent not in QUEST_RESPONSE_SPEED_OPTIONS or quest_high is None or
                        (quest_high.bool_value and not (stairvla and response_percent == 100)) or
                        lease is None or (not stairvla and
                        not math.isclose(peak, QUEST_FOLLOW_MAX_SPEED, rel_tol=0., abs_tol=1e-9))):
                    response.result.successful = False
                    response.result.reason = '响应档仅用于有心跳保护的 8°/s 普通 Quest 跟随'
                    return response
            if namespace == '/left' and quest_high is not None and (
                    self.platform_cfg.get('quest_left_enabled') is not True or lease is None or
                    (not stairvla and (quest_high.bool_value or response_percent != 10 or continuous_100 is not None))):
                response.result.successful = False
                response.result.reason = '左臂尚未启用 Quest 或跟随档配置无效'
                return response
            if continuous_100 is not None and (
                    continuous_100.type != ParameterType.PARAMETER_BOOL or
                    not continuous_100.bool_value or response_percent != 100):
                response.result.successful = False
                response.result.reason = '连续 100% 请求必须使用有心跳保护的 Quest 100% 档'
                return response
            opened = self._set_control_gate(SetBool.Request(data=True), SetBool.Response(),
                                            group_return=group_return, planned_peak=peak,
                                            quest_high=quest_high.bool_value if quest_high is not None else None,
                                            quest_lease=lease.string_value if lease is not None else None,
                                            quest_response_percent=response_percent,
                                            quest_continuous_100=continuous_100 is not None)
            response.result.successful = opened.success
            response.result.reason = opened.message
            return response

        def _set_control_gate(self, request, response, *, group_return, planned_peak=None,
                              quest_high=None, quest_lease=None, quest_response_percent=None,
                              quest_continuous_100=False):
            from std_srvs.srv import Trigger

            with self.command_lock:
                if not request.data:
                    if self.quest_follow_active:
                        hold = self.hold_callback(None, Trigger.Response())
                        response.success, response.message = hold.success, hold.message
                        return response
                    self.group_return = False
                    self.active_peak_rad_s = 0.
                    return super()._control_gate_callback(request, response)
                if self.platform_cfg.get('integrated_control') and self.control_enabled:
                    response.success = False
                    response.message = '上一段运动仍在执行'
                    return response
                self.control_enabled = False
                try:
                    generation = self.latch.check()
                    require_session(self.platform_cfg)
                    stairvla = quest_high is True and quest_continuous_100 and quest_response_percent == 100
                    if stairvla:
                        speed_percent, peak = 100, 0.
                    else:
                        speed_percent, peak = motion_speed_settings(self.platform_cfg, planned_peak)
                        if quest_response_percent is not None:
                            speed_percent = max(speed_percent, quest_response_percent)
                    if not self.test_prepared or not self._check_arm_ready() or not self.enable_flag:
                        raise ValueError('机械臂保持、使能或反馈尚未就绪')
                    if not self._held_mode():
                        raise ValueError('当前没有正常的 CAN Move J 状态')
                    if self.quest_high_active or self.quest_full_speed:
                        raise ValueError('请先恢复普通 Move J 的当前位置保持')

                    sdk = self.agx_arm
                    if self.platform_cfg.get('operator_joint_jog'):
                        q, enabled = control.disabled_enable_snapshot(sdk, self.platform_cfg)
                        if not all(enabled):
                            raise ValueError('需要六轴全部使能')
                        self.jog_origin = q
                        self.jog_axis = None
                    # The SDK's speed-only setter sends move_mode=255 on this firmware.
                    # Send the configured speed with Move J and keep target calls in that mode.
                    sdk.set_auto_set_motion_mode_enabled(False)
                    if quest_high:
                        # Align the firmware target to the measured hold before changing its servo.
                        self.latch.check(generation)
                        sdk.move_j(q)
                        self.quest_high_active = True
                    self.quest_follow_active = quest_high is not None
                    self.quest_full_speed = quest_response_percent == 100
                    self.quest_full_deadline = (time.monotonic() + QUEST_FULL_SPEED_TRIAL_SECONDS
                                                if self.quest_full_speed and not quest_continuous_100 else None)
                    stamp = sdk.get_arm_status().timestamp
                    self.latch.check(generation)
                    sdk._send_msg(sdk._MSG_ModeCtrl(ctrl_mode=1, move_mode=1,
                                                   move_spd_rate_ctrl=speed_percent,
                                                   mit_mode=0xAD if quest_high else 0x00))
                    if quest_high:
                        self.latch.check(generation)
                        sdk.move_j(q)
                    deadline = time.monotonic() + .5
                    while not self._held_mode(newer_than=stamp):
                        self.latch.check(generation)
                        if time.monotonic() >= deadline:
                            raise TimeoutError('固件未确认低速 Move J，控制入口保持关闭')
                        time.sleep(.01)
                    self.latch.check(generation)
                    self.last_command = time.monotonic()
                    self.quest_lease = quest_lease
                    self.quest_last_heartbeat = self.last_command
                    self.group_return = group_return
                    self.active_peak_rad_s = peak
                    self.quest_stairvla = stairvla
                    self.quest_last_mode = self.last_command
                    self.control_enabled = True
                    response.success = True
                    modifier = '，已发送高跟随请求 0xAD' if quest_high else ''
                    response.message = f'Move J 已确认，已发送 {speed_percent}% 速度档{modifier}，关节控制入口开启'
                except Exception as exc:
                    response.success = False
                    response.message = str(exc)
                    if self.quest_follow_active:
                        hold = self.hold_callback(None, Trigger.Response())
                        if not hold.success:
                            response.message += '。恢复保持失败：' + hold.message
                return response

        def _quest_heartbeat(self, msg):
            lease, _, stamp = msg.data.partition(':')
            with self.command_lock:
                if (not self.quest_follow_active or not self.control_enabled or
                        lease != self.quest_lease or not stamp.isascii() or not stamp.isdecimal() or len(stamp) > 20):
                    return
                sent = int(stamp) / 1e9
                now = time.monotonic()
                timeout = self._quest_timeout()
                if (now-self.quest_last_heartbeat < timeout and
                        self.quest_last_heartbeat < sent <= now and now-sent < timeout):
                    self.quest_last_heartbeat = sent

        def _quest_timeout(self):
            return QUEST_STAIRVLA_TIMEOUT if self.quest_stairvla else QUEST_FOLLOW_COMMAND_TIMEOUT

        def _check_quest_command_timeout(self):
            from std_srvs.srv import Trigger

            with self.command_lock:
                if not self.quest_follow_active:
                    return
                now = time.monotonic()
                reason = 'Quest 发令超时'
                if self.quest_lease is not None:
                    feedback = self.agx_arm.get_joint_angles()
                    if (feedback is None or feedback.hz <= 0 or
                            not 0 <= time.time()-feedback.timestamp <= self.platform_cfg['feedback_timeout_s'] or
                            not self._held_mode() or not self.enable_flag or self.latch.read()['latched']):
                        reason = 'Quest 实机反馈失效或不可控'
                    elif self.quest_full_deadline is not None and now >= self.quest_full_deadline:
                        reason = '100% 固件试动时间已到'
                    elif now-self.quest_last_heartbeat >= self._quest_timeout():
                        reason = 'Quest 心跳超时'
                    elif now-self.last_command >= QUEST_FOLLOW_MAX_TRACKING_PAUSE:
                        reason = ('Quest 未收到有效关节目标' if self.quest_stairvla
                                  else 'Quest 等待跟踪反馈超时')
                    else:
                        return
                elif now-self.last_command < QUEST_FOLLOW_COMMAND_TIMEOUT:
                    return
                held = self.hold_callback(None, Trigger.Response())
                self.hold_recovery_required = True
                self.test_prepared = False
                self.get_logger().warning(reason + '，入口已关闭。' + held.message)

        def _check_can_control(self):
            if time.time() >= self.platform_cfg.get('test_expires_unix', math.inf):
                self.control_enabled = False
                return False
            if self.quest_lease is not None:
                now = time.monotonic()
                if ((self.quest_full_deadline is not None and now >= self.quest_full_deadline) or
                        now-self.quest_last_heartbeat >= self._quest_timeout() or
                        now-self.last_command >= QUEST_FOLLOW_MAX_TRACKING_PAUSE):
                    return False
            return self._held_mode() and super()._check_can_control()

        def publish_platform_state(self):
            if self.platform_cfg.get('operator_joint_jog'):
                with self.command_lock:
                    if not self._held_mode():
                        self.hold_recovery_required = True
                    self.test_prepared = (time.time() < self.platform_cfg.get('test_expires_unix', math.inf) and
                                          not self.hold_recovery_required)
                    if not self.test_prepared:
                        self.control_enabled = False
            super().publish_platform_state()

        def return_can_callback(self, request, response):
            return self._resume_with_hold(response, enable_motors=False)

        def enable_callback(self, request, response):
            if not request.data:
                response.success = False
                response.message = '此按钮用于使能并保持当前位置'
                return response
            return self._resume_with_hold(response, enable_motors=True)

        def _resume_with_hold(self, response, *, enable_motors):
            try:
                with control.manual_motion_lock(self.platform_cfg), self.command_lock:
                    self.control_enabled = False
                    self.test_prepared = False
                    self.hold_recovery_required = True
                    self.jog_origin = self.jog_axis = None
                    require_session(self.platform_cfg)
                    self._return_can_with_current_pose(enable_motors=enable_motors)
                    self.hold_recovery_required = False
                response.success = True
                response.message = '已切回 CAN Move J，当前姿态保持稳定。重新勾选后可点动。'
            except Exception as exc:
                response.success = False
                response.message = str(exc)
            return response

        def _return_can_with_current_pose(self, *, enable_motors=False):
            sdk = self.agx_arm
            cfg = self.platform_cfg
            generation = self.latch.check(cfg.get('test_entry_hold_generation'))
            enable_requested = False

            def feedback():
                self.latch.check(generation)
                status = sdk.get_arm_status()
                if status is None or not 0 <= time.time() - status.timestamp <= 1:
                    raise ValueError('没有新鲜的机械臂状态反馈')
                arm = status.msg
                if int(arm.arm_status) != 0 or int(arm.err_code) != 0:
                    raise ValueError('固件有故障或处于急停，暂停切换')
                mode = int(arm.ctrl_mode)
                # Firmware 0x06 reports a terminated teach trajectory.
                inactive_teach = (0, 2, 6) if cfg.get('namespace') == '/left' else (0, 2)
                if mode not in (0, 1, 2) or int(arm.teach_status) not in inactive_teach:
                    raise ValueError('请先结束示教，等待示教灯熄灭')
                q, enabled = control.disabled_enable_snapshot(sdk, cfg)
                if not all(enabled) and (not enable_motors or enable_requested):
                    raise ValueError('六轴未全部保持使能，停止交接')
                return status, q, enabled

            def check_pose(q, target, tolerance=ANGLE_TOLERANCE):
                if max(abs(a - b) for a, b in zip(q, target)) > tolerance:
                    raise ValueError('六轴位置在交接中变化，控制入口保持关闭')

            def send_mode(mode, target):
                previous, q, _ = feedback()
                check_pose(q, target)
                stamp = previous.timestamp
                sdk._send_msg(sdk._MSG_ModeCtrl(ctrl_mode=mode, move_mode=1,
                                               move_spd_rate_ctrl=cfg['speed_percent']))
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    status, q, _ = feedback()
                    check_pose(q, target, cfg['joint_tracking_tolerance_rad'])
                    arm = status.msg
                    if (status.timestamp > stamp and int(arm.ctrl_mode) == mode and
                            (mode == 0 or int(arm.mode_feedback) == 1)):
                        return
                    time.sleep(.02)
                raise TimeoutError('固件没有确认待机或 CAN Move J')

            status, reference, before_enable = feedback()
            target = reference
            starting_mode = int(status.msg.ctrl_mode)
            deadline = time.monotonic() + 1.
            while time.monotonic() < deadline:
                status, target, flags = feedback()
                check_pose(target, reference)
                if (int(status.msg.ctrl_mode) != starting_mode or int(status.msg.motion_status) != 0 or
                        flags != before_enable):
                    raise ValueError('机械臂尚未停稳，未切换控制模式')
                time.sleep(.025)

            sdk.set_auto_set_motion_mode_enabled(False)
            if (starting_mode, int(status.msg.mode_feedback)) != (1, 1):
                if starting_mode != 0:
                    send_mode(0, target)
                self.latch.check(generation)
                sdk.move_j(target)
                send_mode(1, target)
            elif self.quest_high_active or self.quest_full_speed:
                send_mode(1, target)
            self.latch.check(generation)
            sdk.move_j(target)
            if enable_motors and not any(before_enable):
                send_mode(1, target)
                _, q, flags = feedback()
                check_pose(q, target)
                if any(flags):
                    raise ValueError('检测到外部使能，请重新核对右臂状态')
                sdk.enable()
                self._wait_enabled(target, generation)
                enable_requested = True
                sdk.move_j(target)
            deadline = time.monotonic() + 3.
            stable_since = time.monotonic()
            stable_pose = target
            while time.monotonic() < deadline:
                status, q, _ = feedback()
                check_pose(q, target, cfg['joint_tracking_tolerance_rad'])
                if (int(status.msg.ctrl_mode), int(status.msg.mode_feedback)) != (1, 1):
                    raise ValueError('固件未保持在 Move J')
                if any(abs(a - b) > ANGLE_TOLERANCE for a, b in zip(q, stable_pose)):
                    stable_since = time.monotonic()
                    stable_pose = q
                elif time.monotonic() - stable_since >= 1.5:
                    self.quest_high_active = False
                    self.quest_full_speed = False
                    self.quest_full_deadline = None
                    return
                time.sleep(.025)
            raise ValueError('切换后姿态还未停稳，控制入口保持关闭')

        def _wait_enabled(self, target, generation):
            cfg = self.platform_cfg
            deadline = time.monotonic() + 2.
            while time.monotonic() < deadline:
                self.latch.check(generation)
                current = self.agx_arm.get_joint_angles()
                if (not self._held_mode() or current is None or
                        not 0 <= time.time() - current.timestamp <= cfg['feedback_timeout_s']):
                    raise ValueError('使能后状态异常，控制入口保持关闭')
                q = control.check_manufacturer_position(cfg, current.msg)
                if max(abs(a - b) for a, b in zip(q, target)) > cfg['joint_tracking_tolerance_rad']:
                    raise ValueError('使能后实测角度偏移，控制入口保持关闭')
                drivers = [self.agx_arm.get_driver_states(i) for i in range(1, 7)]
                if all(d is not None and 0 <= time.time() - d.timestamp <= 1 and
                       d.msg.foc_status.driver_enable_status for d in drivers):
                    return
                time.sleep(.025)
            raise ValueError('未确认六轴使能，控制入口保持关闭')

        def reset_after_stop(self, request, response):
            try:
                with control.manual_motion_lock(self.platform_cfg), self.command_lock:
                    self.control_enabled = self.test_prepared = False
                    self.hold_recovery_required = True
                    require_session(self.platform_cfg)
                    stopped = self.latch.read()
                    if not stopped['latched'] or stopped['generation'] < 0:
                        raise ValueError('没有可解除的软件停止锁')
                    status = self.agx_arm.get_arm_status()
                    if status is None or not 0 <= time.time() - status.timestamp <= 1:
                        raise ValueError('没有新鲜的固件状态')
                    q, _ = control.disabled_enable_snapshot(self.agx_arm, self.platform_cfg)
                    deadline = time.monotonic() + .6
                    while time.monotonic() < deadline:
                        current, _ = control.disabled_enable_snapshot(self.agx_arm, self.platform_cfg)
                        if max(abs(a - b) for a, b in zip(q, current)) > ANGLE_TOLERANCE:
                            raise ValueError('右臂未停稳，急停保持')
                        time.sleep(.02)
                    with (self.latch.root / 'stop.lock').open('r+') as lock:
                        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
                        if self.latch.read() != stopped:
                            raise InterruptedError('收到新的停止请求')
                        status = self.agx_arm.get_arm_status()
                        if status is None or not 0 <= time.time() - status.timestamp <= 1:
                            raise ValueError('没有新鲜的固件状态')
                        arm_status = int(status.msg.arm_status)
                        if arm_status not in (0, 1) or int(status.msg.err_code) != 0:
                            raise ValueError('固件仍报告其他故障')
                        if arm_status == 1:
                            self.agx_arm.reset()
                    deadline = time.monotonic() + 3.
                    stable_since = None
                    while time.monotonic() < deadline:
                        if self.latch.read() != stopped:
                            raise InterruptedError('收到新的停止请求')
                        status = self.agx_arm.get_arm_status()
                        if (status is not None and 0 <= time.time() - status.timestamp <= 1 and
                                int(status.msg.arm_status) == 0 and int(status.msg.err_code) == 0):
                            actual, _ = control.disabled_enable_snapshot(self.agx_arm, self.platform_cfg)
                            if max(abs(a - b) for a, b in zip(actual, q)) > self.platform_cfg['joint_tracking_tolerance_rad']:
                                raise ValueError('固件已解除急停，姿态有变化。放稳后再解除软件停止锁。')
                            if stable_since is None:
                                stable_since = time.monotonic()
                            elif time.monotonic() - stable_since >= .6:
                                break
                        else:
                            stable_since = None
                        time.sleep(.025)
                    else:
                        raise ValueError('固件未确认解除急停')
                    with (self.latch.root / 'stop.lock').open('r+') as lock:
                        fcntl.flock(lock.fileno(), fcntl.LOCK_EX)
                        if self.latch.read() != stopped:
                            raise InterruptedError('收到新的停止请求')
                        now = time.time_ns()
                        atomic_json(self.latch.root / 'stop.json', dict(schema='piperx.software-stop.v1', latched=False,
                            generation=max(now, stopped['generation'] + 1), wall_time_ns=now, reason='operator stop reset'))
                response.success = True
                response.message = '停止锁已解除，点动入口关闭。确认承托后可使能并保持当前位置。'
            except Exception as exc:
                response.success = False
                response.message = str(exc)
            return response

        def _move_j_callback(self, msg):
            with self.command_lock:
                now = time.monotonic()
                if (self.quest_stairvla and now-self.quest_last_mode >= QUEST_STAIRVLA_MODE_REFRESH
                        and self._check_can_control()):
                    sdk = self.agx_arm
                    sdk._send_msg(sdk._MSG_ModeCtrl(ctrl_mode=1, move_mode=1, move_spd_rate_ctrl=100,
                                                   mit_mode=0xAD))
                    self.quest_last_mode = now
                super()._move_j_callback(msg)

        def _valid_joint_command(self, msg, allow_gripper_only=False):
            if not self.platform_cfg.get('operator_joint_jog'):
                return super()._valid_joint_command(msg, allow_gripper_only)
            names = self.platform_cfg['joint_names']
            gripper = self.platform_cfg['gripper_joint']
            has_gripper = self.quest_follow_active and gripper in msg.name
            expected = set(names) | ({gripper} if has_gripper else set())
            if self.jog_origin is None or len(msg.name) != len(expected) or set(msg.name) != expected:
                return False
            if has_gripper and self.quest_full_deadline is not None:
                return False
            if not super()._valid_joint_command(msg):
                return False
            target = dict(zip(msg.name, msg.position))
            if has_gripper:
                try:
                    width = self._quest_gripper_width()
                except ValueError:
                    return False
                if abs(target[gripper] - width) > QUEST_GRIPPER_MAX_LEAD_M:
                    return False
            measured = self.agx_arm.get_joint_angles()
            cfg = self.platform_cfg
            if (measured is None or not 0 <= time.time() - measured.timestamp <= cfg['feedback_timeout_s'] or
                    len(measured.msg) != 6 or not all(map(math.isfinite, measured.msg))):
                return False
            if self.quest_stairvla:
                return True
            command_hz = QUEST_FOLLOW_HZ if self.quest_follow_active else cfg['hz']
            lead_limit = cfg['joint_tracking_tolerance_rad'] + self.active_peak_rad_s / command_hz + ANGLE_TOLERANCE
            if any(abs(target[name] - position) > lead_limit for name, position in zip(names, measured.msg)):
                return False
            if self.group_return:
                return True
            offsets = [abs(target[name] - start) for name, start in zip(names, self.jog_origin)]
            axes = [axis for axis, offset in enumerate(offsets) if offset > ANGLE_TOLERANCE]
            if len(axes) > 1 or (axes and self.jog_axis not in (None, axes[0])):
                return False
            if axes:
                self.jog_axis = axes[0]
            return True

        def _quest_gripper_width(self):
            status = self.gripper.get_status() if self.gripper is not None else None
            if (status is None or status.hz <= 0 or not 0 <= time.time()-status.timestamp <=
                    self.platform_cfg['feedback_timeout_s'] or
                    not status.driver_enable_status or any(getattr(status, attr) for attr in GRIPPER_FAULTS)):
                raise ValueError('夹爪回读过期、未使能或有故障')
            # Keep the raw width for the driver-side command lead check.
            max_width = self.platform_cfg.get('gripper_max_width_m', QUEST_GRIPPER_MAX_WIDTH_M)
            normalize_quest_gripper_width(status.width, max_width)
            return status.width

        def _control_gripper_joint(self, joint_pos, joint_effort):
            if self.quest_follow_active and self.platform_cfg['gripper_joint'] in joint_pos:
                self.quest_gripper_commanded = True
            super()._control_gripper_joint(joint_pos, joint_effort)

        def hold_callback(self, request, response):
            with self.command_lock:
                self.control_enabled = False
                self.quest_follow_active = False
                self.quest_stairvla = False
                self.quest_lease = None
                hold_gripper = self.quest_gripper_commanded
                self.quest_gripper_commanded = False
                if not self._held_mode():
                    response.success = False
                    response.message = '当前 Move J 状态异常，控制入口已关闭'
                    return response
                if self.quest_full_speed and not self.latch.read()['latched']:
                    try:
                        self.latch.check()
                        sdk = self.agx_arm
                        sdk._send_msg(sdk._MSG_ModeCtrl(ctrl_mode=1, move_mode=1,
                                                       move_spd_rate_ctrl=self.platform_cfg['speed_percent'],
                                                       mit_mode=0x00))
                    except Exception as exc:
                        self.hold_recovery_required = True
                        self.test_prepared = False
                        response = super().hold_callback(request, response)
                        response.success = False
                        response.message = '100% 档退出时未确认速度恢复：' + str(exc)
                        return response
                    self.quest_full_speed = False
                    self.quest_full_deadline = None
                    self.quest_high_active = False
                response = super().hold_callback(request, response)
                if self.latch.read()['latched']:
                    return response
                try:
                    if self.quest_high_active:
                        if not response.success:
                            raise ValueError(response.message)
                        self.latch.check()
                        sdk = self.agx_arm
                        sdk._send_msg(sdk._MSG_ModeCtrl(ctrl_mode=1, move_mode=1,
                                                       move_spd_rate_ctrl=self.platform_cfg['speed_percent'],
                                                       mit_mode=0x00))
                        response = super().hold_callback(request, response)
                        if not response.success:
                            raise ValueError(response.message)
                        self.quest_high_active = False
                        response.message += '，已请求恢复普通 Move J'
                    if hold_gripper:
                        width = max(0., self._quest_gripper_width())
                        self.latch.check()
                        if not self.gripper.move(width, self.gripper_default_effort):
                            raise ValueError('夹爪保持指令发送失败')
                        response.message += '，已发送夹爪保持'
                except Exception as exc:
                    self.hold_recovery_required = True
                    self.test_prepared = False
                    response.success = False
                    response.message = str(exc)
                return response

    return HeldJointDriver


def run_driver(*, all_axes=False, integrated=False, arm='right'):
    from piperx_shell_capture import robot_control_driver as platform

    if arm == 'left':
        if not integrated:
            raise ValueError('左臂需要集成控制配置')
        path = INTEGRATED_CONFIG.with_name('left_control.yaml')
        cfg = control.load_control_config(path)
        require_session(cfg)
        if cfg['namespace'] != '/left' or not cfg.get('integrated_control') or not cfg.get('operator_joint_jog'):
            raise ValueError('左臂驱动配置不匹配')
    else:
        path = configuration_path(all_axes, integrated)
        cfg = load_config(all_axes=all_axes, integrated=integrated)
        if not integrated:
            control.StopLatch().check(cfg['test_entry_hold_generation'])
    platform.PlatformControlDriver = held_driver_type(platform.PlatformControlDriver)
    platform.main(['--config', str(path), '--ros-args', '-r', '__ns:=' + cfg['namespace'],
                   '-p', 'can_port:=' + cfg.get('can_port', 'can0'),
                   '-p', 'arm_type:=piper_x', '-p', 'effector_type:=agx_gripper',
                   '-p', 'auto_enable:=false', '-p', 'control_enabled:=false', '-p', 'speed_percent:=0'])


def panel_type(base):
    from PyQt5 import QtGui, QtWidgets as qt

    class JointPanel(base):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            self.closing = False
            all_axes = bool(self.cfg.get('operator_joint_jog'))
            integrated = bool(self.cfg.get('integrated_control'))
            if not integrated:
                self.setWindowTitle('PiPER-X 右臂 · 六轴点动' if all_axes else 'PiPER-X 右臂 · J1 点动')
                self.resize(690, 440)
            self.allow.setText('已清场，实体急停可用，所选关节的运动路径无干涉')
            self.stop_button.setText('电子急停（仅限紧急情况）')
            if integrated:
                self.allow.setText('已清场，启用本次手动控制')
                self.support_confirm.setText('右臂已稳固承托，人员已离开运动范围')
                self.support_confirm.show()
                self.enable_button.setText('使能并保持当前位置')
            else:
                self.reset_button.hide()
                self.enable_button.hide()
            for group in self.findChildren(qt.QGroupBox):
                if group.title() == '关节点动':
                    group.setTitle('六轴角度调节' if all_axes else 'J1 角度调节')
                    if all_axes:
                        self.jog_speed = qt.QLineEdit(f'{math.degrees(DEFAULT_JOG_SPEED_RAD_S):.2f}')
                        self.jog_speed.setToolTip('输入请求速度，规划按设备关节速度和加减速计算')
                        self.jog_speed.textChanged.connect(self.update_return_preview)
                        group.layout().addWidget(qt.QLabel('点动与返回速度 °/s' if integrated else '请求速度 °/s'), 7, 0)
                        group.layout().addWidget(self.jog_speed, 7, 1, 1, 2)
                        if integrated:
                            self.jog_acceleration = qt.QLineEdit(f"{math.degrees(self.cfg['max_joint_accel_rad_s2']):.3f}")
                            self.jog_acceleration.setToolTip('用于点动和位姿返回的规划加速度，设备参数提供上限')
                            self.jog_acceleration.textChanged.connect(self.update_return_preview)
                            group.layout().addWidget(qt.QLabel('点动与返回加速度 °/s²'), 8, 0)
                            group.layout().addWidget(self.jog_acceleration, 8, 1, 1, 2)
                    else:
                        for label in group.findChildren(qt.QLabel):
                            if label.text() in {'J2', 'J3', 'J4', 'J5', 'J6'}:
                                label.hide()
                elif integrated and group.title().startswith('末端点动'):
                    group.setTitle('末端点动 · 等待现场工作区确认')
                    group.setEnabled(False)
                elif group.title() != '当前位置' and not integrated:
                    group.hide()
            if not integrated:
                for button in self.motion_buttons[12 if all_axes else 2:]:
                    button.hide()
            if all_axes:
                span = max(hi - lo for lo, hi in self.cfg['joint_limits_rad'])
                self.joint_step.setMaximum(math.ceil(math.degrees(span)))
                self.joint_step.setValue(1.)
                limit = qt.QLabel('每次按住调一轴 · 松手保持当前位置')
                self.can_button = qt.QPushButton('切回 CAN 并保持当前位置')
                self.can_button.setToolTip('结束示教并确认灯熄灭，放稳机械臂并清场后使用')
                self.can_button.clicked.connect(self.return_can)
                self.layout().insertWidget(3, self.can_button)
            else:
                self.motion_buttons[0].setText('按住 −0.1°')
                self.motion_buttons[1].setText('按住 +0.1°')
                low, high = map(math.degrees, self.cfg['joint_limits_rad'][0])
                limit = qt.QLabel(f'J1 测试范围 {low:.3f}° 至 {high:.3f}° · 松手保持当前位置')
            self.layout().insertWidget(2, limit)
            if not integrated:
                self.escape = qt.QShortcut(QtGui.QKeySequence('Escape'), self)
                self.escape.activated.connect(self.hold_current)
            self.idle.connect(self.finish_close)

        def can_move(self):
            if not super().can_move() or self.jobs:
                return False
            try:
                require_session(self.cfg)
                state = self.bridge.driver_state()
                return (state.get('ready') is True and state.get('motors_enabled') is True and
                        state.get('fault') is False)
            except ValueError:
                return False

        def refresh(self):
            if (self.cfg.get('integrated_control') and self.allow.isChecked() and
                    (self.other_busy() or self.latch.read()['latched'])):
                self.allow.setChecked(False)
            super().refresh()
            if hasattr(self, 'can_button'):
                self.can_button.setEnabled(bool(self.bridge and self.allow.isChecked() and not self.jobs and
                                                 not self.other_busy() and not self.latch.read()['latched'] and
                                                 self.bridge.available().get('return_can')))
                self.jog_speed.setEnabled(not self.busy())
                if hasattr(self, 'jog_acceleration'):
                    self.jog_acceleration.setEnabled(not self.busy())
            if self.cfg.get('integrated_control'):
                self.reset_button.setEnabled(self.reset_button.isEnabled() and self.support_confirm.isChecked() and
                                             not self.jobs and bool(self.bridge and self.bridge.available().get('reset')))

        def jog_joint(self, axis, sign, button):
            if not self.cfg.get('operator_joint_jog'):
                return super().jog_joint(axis, sign, button)
            try:
                current = control.measured_snapshot(self.store, self.cfg)['joints_rad']
                plan = plan_jog(self.cfg, current, axis, sign * self.joint_step.value(), self.requested_speed(),
                                acceleration_rad_s2=self.requested_acceleration())
                if 'j5_crossing' in plan:
                    self.start_motion(button, lambda: run_j5_crossing(self.bridge, self.cfg, plan, self.cancel.is_set))
                    if self.busy():
                        speed = math.degrees(plan['j5_crossing']['speed'])
                        self.result.setText(f'J5 过零 · 速度设置 {speed:.3g}°/s · 松手保持。')
                    return
                self.start_motion(button, lambda: self.bridge.run_joint(plan, self.cancel.is_set))
                if self.busy():
                    peak = math.degrees(plan['max_speed_rad_s'])
                    acceleration = math.degrees(plan['max_accel_rad_s2'])
                    self.result.setText(f'规划峰值 {peak:.3g}°/s，加速度峰值 {acceleration:.3g}°/s²，松手保持。')
            except ValueError as exc:
                self.result.setText(str(exc))

        def requested_speed(self):
            try:
                return math.radians(float(self.jog_speed.text()))
            except ValueError as exc:
                raise ValueError('请输入有效的速度数字，单位 °/s') from exc

        def requested_acceleration(self):
            if not hasattr(self, 'jog_acceleration'):
                return self.cfg['max_joint_accel_rad_s2']
            try:
                return math.radians(float(self.jog_acceleration.text()))
            except ValueError as exc:
                raise ValueError('请输入有效的加速度数字，单位 °/s²') from exc

        def return_can(self):
            if not self.can_button.isEnabled():
                return
            self.allow.setChecked(False)
            self.result.setText('正在读取当前六轴角度并交接 CAN 控制…')
            self.run_job(lambda: self.bridge.call('return_can', timeout=10))

        def can_enable(self):
            if (not self.cfg.get('integrated_control') or self.offline or not self.bridge or self.jobs or
                    self.other_busy() or not self.support_confirm.isChecked() or self.latch.read()['latched']):
                return False
            try:
                state = self.bridge.driver_state()
                return (state.get('fault') is False and state.get('motors_enabled') is False and
                        self.bridge.available().get('enable') is True)
            except ValueError:
                return False

        def enable_motors(self):
            if self.can_enable():
                self.allow.setChecked(False)
                self.run_job(lambda: self.bridge.call('enable', True, timeout=12))

        def reset_stop(self):
            if self.cfg.get('integrated_control') and self.support_confirm.isChecked() and self.reset_button.isEnabled():
                super().reset_stop()

        def preview_return(self):
            if not self.cfg.get('integrated_control'):
                return super().preview_return()
            self.preview = None
            self.preview_path = self.saved.currentData()
            self.restore_button.setEnabled(False)
            try:
                if not self.preview_path:
                    raise ValueError('请先保存或选择一个位姿')
                current = control.measured_snapshot(self.store, self.cfg)['joints_rad']
                target = control.read_pose(self.preview_path, self.cfg)
                self.preview = plan_control_motion(self.cfg, current, target, self.requested_speed(),
                                                   acceleration_rad_s2=self.requested_acceleration())
                self.preview['operator_return'] = True
                peak = math.degrees(self.preview['max_speed_rad_s'])
                acceleration = math.degrees(self.preview['max_accel_rad_s2'])
                self.preview_label.setText(f"返回约需 {self.preview['duration_seconds']:.3g} 秒，速度峰值 {peak:.3g}°/s，加速度峰值 {acceleration:.3g}°/s²。请确认完整路径无干涉，再按住返回。")
            except (ValueError, OSError) as exc:
                self.preview_label.setText(str(exc))

        def update_return_preview(self):
            if self.busy():
                return
            if self.cfg.get('integrated_control') and self.preview_path and self.preview_path == self.saved.currentData():
                self.preview_return()
            else:
                self.invalidate_preview()

        def restore(self):
            if not self.cfg.get('integrated_control'):
                return super().restore()
            plan = self.preview
            if not plan or self.preview_path != self.saved.currentData():
                self.result.setText('请先生成当前所选位姿的返回预览。')
                return
            self.start_motion(self.restore_button, lambda: self.bridge.run_joint(plan, self.cancel.is_set))
            self.jog_speed.setEnabled(not self.busy())
            self.jog_acceleration.setEnabled(not self.busy())

        def finish_close(self):
            if self.closing and not self.jobs:
                self.close()

        def closeEvent(self, event):
            if self.shutdown():
                event.accept()
            else:
                self.closing = True
                self.allow.setChecked(False)
                event.ignore()

    return JointPanel


def open_panel(*, all_axes=False, integrated=False):
    from PyQt5 import QtCore as qt_core, QtWidgets as qt
    from piperx_shell_capture.platform_live import LiveStore
    from piperx_shell_capture.robot_control_gui import RobotControlPanel

    app = qt.QApplication([])
    try:
        load_config(all_axes=all_axes, integrated=integrated)
    except (OSError, ValueError) as exc:
        qt.QMessageBox.information(None, '右臂关节点动', str(exc))
        return 2
    panel = panel_type(RobotControlPanel)(LiveStore(), configuration_path(all_axes, integrated))
    panel.show()
    qt_core.QTimer.singleShot(0, panel.connect_services)
    return app.exec_()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument('--all-axes', action='store_true')
    profile.add_argument('--integrated', action='store_true')
    subcommands = parser.add_subparsers(dest='command', required=True)
    subcommands.add_parser('prepare').add_argument('generation', type=int)
    driver = subcommands.add_parser('driver')
    driver.add_argument('--owner', choices=[OWNER], required=True)
    driver.add_argument('--arm', choices=('left', 'right'), default='right')
    subcommands.add_parser('panel')
    args = parser.parse_args()
    if args.command == 'prepare':
        prepare(args.generation, all_axes=args.all_axes, integrated=args.integrated)
    elif args.command == 'driver':
        run_driver(all_axes=args.all_axes, integrated=args.integrated, arm=args.arm)
    else:
        return open_panel(all_axes=args.all_axes, integrated=args.integrated)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
