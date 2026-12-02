import math
import itertools
import threading
import time
from contextlib import nullcontext
from types import SimpleNamespace

import pytest

import operator_panel


@pytest.fixture
def config(tmp_path, monkeypatch):
    latch = operator_panel.control.StopLatch(tmp_path / 'stop')
    generation = latch.clear()['generation']
    monkeypatch.setattr(operator_panel.control, 'StopLatch', lambda: latch)
    monkeypatch.setattr(operator_panel, 'check_host', lambda: None)
    monkeypatch.setitem(operator_panel.make_preview_config.__globals__, 'registered_serial', lambda: 'TEST-RIGHT')
    monkeypatch.setattr(operator_panel, 'CONFIG', tmp_path / 'operator_panel.yaml')
    monkeypatch.setattr(operator_panel, 'ALL_AXES_CONFIG', tmp_path / 'operator_axes.yaml')
    q = list(map(math.radians, (7.011, 81.402, -38.925, 50.956, 0, 1.152)))

    def sample(modes, *, allow_brief_speed_spikes=False):
        assert modes == ('1',)
        return dict(joints_rad=q, flange_xyz_m=[.2, .1, .3], motion_mode='1', motors_enabled=True)

    monkeypatch.setattr(operator_panel, 'sample', sample)
    operator_panel.prepare(generation)
    return operator_panel.load_config(), generation


def test_scope_preserves_measured_hold_without_recentring(config):
    cfg, generation = config
    assert cfg['test_entry_hold_generation'] == generation
    assert cfg['test_hold_target_rad'] == cfg['test_center_rad']
    assert not cfg['dynamic_test_scope']
    target = list(cfg['test_center_rad'])
    target[0] += math.radians(.1)
    operator_panel.control.check_joint_test_target(cfg, target)
    target[1] += math.radians(.1)
    with pytest.raises(ValueError, match='只允许 J1'):
        operator_panel.control.check_joint_test_target(cfg, target)
    with pytest.raises(ValueError, match='现有配置'):
        operator_panel.prepare(generation)


@pytest.fixture
def gate_driver(config):
    class Base:
        def __init__(self, cfg):
            self.platform_cfg = cfg

        def _valid_joint_command(self, msg, allow_gripper_only=False):
            return True

        def _move_j_callback(self, msg):
            if self._valid_joint_command(msg):
                self.last_command = time.monotonic()

        def _control_gate_callback(self, request, response):
            assert not request.data
            self.control_enabled = False
            response.success = True
            return response

    driver = operator_panel.held_driver_type(Base)(config[0])
    driver.platform_cfg = config[0]
    driver.latch = operator_panel.control.StopLatch()
    driver.command_lock = threading.RLock()
    driver.test_prepared = driver.enable_flag = True
    driver._check_arm_ready = lambda: True
    status = SimpleNamespace(timestamp=time.time(), msg=SimpleNamespace(ctrl_mode=1, mode_feedback=1, arm_status=0, err_code=0))
    driver.agx_arm = SimpleNamespace(get_arm_status=lambda: status)
    return driver, status


def test_driver_rejects_gate_open_outside_move_j(gate_driver):
    driver, status = gate_driver
    status.msg.mode_feedback = 255
    assert not driver._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace()).success
    assert not driver.control_enabled
    assert driver._control_gate_callback(SimpleNamespace(data=False), SimpleNamespace()).success


@pytest.mark.parametrize('acknowledged_mode', [1, 255])
def test_gate_sets_low_speed_with_move_j_and_requires_fresh_ack(gate_driver, acknowledged_mode):
    driver, status = gate_driver
    frames = []

    def send(frame):
        frames.append((frame.ctrl_mode, frame.move_mode, frame.move_spd_rate_ctrl))
        status.timestamp = time.time()
        status.msg.mode_feedback = acknowledged_mode

    sdk = driver.agx_arm
    sdk._MSG_ModeCtrl = SimpleNamespace
    sdk._send_msg = send
    sdk.set_auto_set_motion_mode_enabled = lambda enabled: setattr(sdk, 'auto_mode', enabled)
    for _ in range(2 if acknowledged_mode == 1 else 1):
        response = driver._control_gate_callback(SimpleNamespace(data=True), SimpleNamespace())
        assert response.success == driver.control_enabled == (acknowledged_mode == 1)
        assert frames[-1] == (1, 1, 1) and not sdk.auto_mode
        assert driver._control_gate_callback(SimpleNamespace(data=False), SimpleNamespace()).success
    assert not driver.control_enabled


def test_panel_shows_j1_buttons_without_arming(config, monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtWidgets import QApplication
    from piperx_shell_capture.platform_live import LiveStore
    from piperx_shell_capture.robot_control_gui import RobotControlPanel

    app = QApplication.instance() or QApplication([])
    panel = operator_panel.panel_type(RobotControlPanel)(LiveStore(), operator_panel.CONFIG, offline=True)
    panel.show()
    app.processEvents()
    assert all(button.isVisible() for button in panel.motion_buttons[:2])
    assert not any(button.isVisible() for button in panel.motion_buttons[2:])
    assert not any(button.isEnabled() for button in panel.motion_buttons[:2])
    assert not panel.allow.isChecked()
    assert not panel.reset_button.isVisible() and not panel.enable_button.isVisible()
    assert panel.close()


def test_all_axis_session_accepts_each_axis_individually_and_rejects_mixed_targets(config):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    cfg = operator_panel.load_config(all_axes=True)
    assert cfg['joint_limits_rad'] == operator_panel.control.PIPER_X_FACTORY_LIMITS

    class Base:
        def _valid_joint_command(self, msg):
            return True

    # Exercise only message admission. Driver startup requires verified hardware.
    driver_class = operator_panel.held_driver_type(Base)
    driver = driver_class.__new__(driver_class)
    driver.platform_cfg = cfg
    driver.jog_origin = cfg['test_hold_target_rad']
    driver.group_return = False
    driver.quest_follow_active = False
    driver.quest_stairvla = False
    driver.active_peak_rad_s = operator_panel.configured_jog_speed(cfg)
    measured = SimpleNamespace(timestamp=time.time(), msg=driver.jog_origin)
    driver.agx_arm = SimpleNamespace(get_joint_angles=lambda: measured)
    for axis in range(6):
        driver.jog_axis = None
        target = list(driver.jog_origin)
        target[axis] += math.radians(5.)
        measured.msg = list(target)
        msg = SimpleNamespace(name=cfg['joint_names'], position=target)
        assert driver._valid_joint_command(msg)
        target[(axis+1) % 6] += math.radians(.1)
        assert not driver._valid_joint_command(msg)
        target = list(driver.jog_origin)
        target[axis] += math.radians(6.)
        assert not driver._valid_joint_command(SimpleNamespace(name=cfg['joint_names'], position=target))
    driver.group_return = True
    measured.msg = list(driver.jog_origin)
    target = list(driver.jog_origin)
    target[0] += math.radians(.1)
    target[1] += math.radians(.1)
    assert driver._valid_joint_command(SimpleNamespace(name=cfg['joint_names'], position=target))


def test_jog_plans_to_joint_limit_and_speed_changes_duration(config):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    cfg = operator_panel.load_config(all_axes=True)
    q = cfg['test_hold_target_rad']
    low = operator_panel.plan_jog(cfg, q, 0, 1000., operator_panel.DEFAULT_JOG_SPEED_RAD_S)
    custom_speed = math.radians(.73)
    custom = operator_panel.plan_jog(cfg, q, 0, 1000., custom_speed)
    fast = operator_panel.plan_jog(cfg, q, 0, 1000., operator_panel.MAX_JOG_SPEED_RAD_S)
    exact_limit = cfg['joint_limits_rad'][0][1]
    assert low['target_rad'] == fast['target_rad'] == [exact_limit, *q[1:]]
    assert fast['duration_seconds'] < custom['duration_seconds'] < low['duration_seconds']
    assert fast['duration_seconds'] > cfg['max_duration_s']
    assert custom['max_speed_rad_s'] <= custom_speed * (1 + 1e-9)


def test_speed_input_uses_device_limit_and_streams_long_plans(config):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    cfg = operator_panel.load_config(all_axes=True)
    cfg['jog_motor_velocity_limits_rad_s'] = [3.] * 6
    q = cfg['test_hold_target_rad']
    high = operator_panel.plan_jog(cfg, q, 0, 40., math.radians(300.))
    slow = operator_panel.plan_jog(cfg, q, 0, 2., math.radians(1e-8))
    assert high['max_speed_rad_s'] == pytest.approx(.03)
    assert slow['duration_seconds'] > 1e8 and 'positions_rad' not in slow
    assert len(list(itertools.islice(operator_panel.control._joint_plan_points(slow), 3))) == 3
    with pytest.raises(ValueError, match='大于零'):
        operator_panel.plan_jog(cfg, q, 0, 2., 0.)


def test_integrated_plan_exceeds_old_fixed_percent(config):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    cfg = operator_panel.load_config(all_axes=True)
    cfg.update(integrated_control=True, jog_motor_velocity_limits_rad_s=[3.] * 6)
    rate = math.radians(10.)
    plan = operator_panel.plan_jog(cfg, cfg['test_hold_target_rad'], 0, 20., rate)
    pct, peak = operator_panel.motion_speed_settings(cfg, plan['max_speed_rad_s'])
    assert .03 < peak < rate
    assert pct == 2
    with pytest.raises(ValueError, match='超出设备'):
        operator_panel.motion_speed_settings(cfg, 3.1)


def test_shared_acceleration_respects_motor_limit(config):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    cfg = operator_panel.load_config(all_axes=True)
    cfg.update(integrated_control=True, jog_motor_velocity_limits_rad_s=[3.] * 6,
               jog_motor_acceleration_limits_rad_s2=[5.] * 6)
    start = cfg['test_hold_target_rad']
    jog = operator_panel.plan_jog(cfg, start, 0, 40., 3., acceleration_rad_s2=10.)
    returning = operator_panel.plan_control_motion(cfg, start, jog['target_rad'], 3., acceleration_rad_s2=10.)
    assert jog == returning
    assert jog['max_accel_rad_s2'] == pytest.approx(5.)
    with pytest.raises(ValueError, match='加速度'):
        operator_panel.plan_jog(cfg, start, 0, 40., 3., acceleration_rad_s2=0.)


def test_open_joint_motion_uses_plan_speed_in_mode_frame(gate_driver):
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParametersAtomically

    driver, status = gate_driver
    driver.platform_cfg['jog_motor_velocity_limits_rad_s'] = [3.] * 6
    frames = []
    sdk = driver.agx_arm
    sdk._MSG_ModeCtrl = SimpleNamespace
    sdk.set_auto_set_motion_mode_enabled = lambda _: None

    def send(frame):
        frames.append((frame.ctrl_mode, frame.move_mode, frame.move_spd_rate_ctrl))
        status.timestamp = time.time()

    sdk._send_msg = send
    request = SetParametersAtomically.Request(parameters=[
        Parameter(name='peak_speed_rad_s', value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=.05)),
        Parameter(name='return_pose', value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True)),
    ])
    reply = driver._open_joint_motion(request, SetParametersAtomically.Response())
    assert reply.result.successful
    assert frames == [(1, 1, 2)]
    assert driver.control_enabled and driver.group_return and driver.active_peak_rad_s == .05


@pytest.mark.parametrize('side', ['left', 'right'])
def test_stairvla_driver_refreshes_high_follow_and_forwards_direct_targets(gate_driver, side):
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParametersAtomically

    driver, status = gate_driver
    cfg = driver.platform_cfg
    cfg.update(namespace=f'/{side}', integrated_control=True, operator_joint_jog=True,
               joint_tracking_tolerance_rad=math.radians(.12))
    driver.firmware_version = 'S-V1.9-1'
    start = [0., .7, -1.3, 0., -.03, .04]
    measured = SimpleNamespace(timestamp=time.time(), msg=start)
    sdk = driver.agx_arm
    sdk.get_joint_angles = lambda: measured
    sdk.set_auto_set_motion_mode_enabled = lambda _: None
    sdk.move_j = lambda _: None
    sdk._MSG_ModeCtrl = SimpleNamespace
    frames = []

    def send(frame):
        frames.append((frame.move_spd_rate_ctrl, frame.mit_mode))
        status.timestamp = time.time()

    sdk._send_msg = send
    driver._check_can_control = lambda: driver.control_enabled
    driver.control_enabled = False
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(operator_panel.control, 'disabled_enable_snapshot', lambda *_: (start, [True]*6))
        parameters = [
            Parameter(name=name, value=ParameterValue(type=kind, **value))
            for name, kind, value in (
                ('peak_speed_rad_s', ParameterType.PARAMETER_DOUBLE, dict(double_value=0.)),
                ('return_pose', ParameterType.PARAMETER_BOOL, dict(bool_value=True)),
                ('quest_high_follow', ParameterType.PARAMETER_BOOL, dict(bool_value=True)),
                ('quest_lease', ParameterType.PARAMETER_STRING, dict(string_value='0'*32)),
                ('quest_response', ParameterType.PARAMETER_INTEGER, dict(integer_value=100)),
                ('quest_continuous_100', ParameterType.PARAMETER_BOOL, dict(bool_value=True)),
            )
        ]
        request = SetParametersAtomically.Request(parameters=parameters)
        if side == 'left':
            denied = driver._open_joint_motion(request, SetParametersAtomically.Response())
            assert not denied.result.successful and not frames
            cfg['quest_left_enabled'] = True
        reply = driver._open_joint_motion(request, SetParametersAtomically.Response())
    assert reply.result.successful and driver.quest_stairvla
    assert driver._quest_timeout() == .5
    assert frames == [(100, 0xAD)]
    driver.quest_last_mode -= 1.1
    msg = SimpleNamespace(name=cfg['joint_names'], position=start[:4] + [.09, -.09])
    before = driver.last_command
    driver._move_j_callback(msg)
    assert driver.last_command > before
    assert frames == [(100, 0xAD), (100, 0xAD)]

    driver.quest_stairvla = False
    assert not driver._valid_joint_command(msg)


@pytest.mark.parametrize('axis, sign', [(4, 1), (4, -1), (5, 1), (5, -1)])
@pytest.mark.parametrize('side', ['left', 'right'])
def test_stairvla_ik_stream_crosses_zero_without_reanchoring(axis, sign, side):
    import numpy as np
    from scipy.spatial.transform import Rotation
    from stairvla_follow import StairVLAFollowPreview
    from touchgen_quest3_sim.kinematics import Arm, C

    arm = Arm()
    start = np.radians([-7., 66., -22., 21., -20., 10.])
    start[axis] = math.radians(-sign * .7)
    wanted = start.copy()
    wanted[axis] = math.radians(sign * 4.)
    model = StairVLAFollowPreview(start, arm.limits, arm=arm, command_hz=30, input_timeout=.5, side=side)
    assert model.hand is model.sim.hands[side]
    assert model.sim.calibration_side == side
    origin = model.kin.fk(start)
    pose = model.kin.fk(wanted)
    center = origin[:3, 3]
    model.sim.calibration['calibrated'] = True
    model.sim.yaw = 0.
    model.hand.update(valid=True, grip=True, anchor=(np.eye(4), origin))
    model.anchor_at_measurement(start)
    hand_pose = np.eye(4)
    hand_pose[:3, 3] = (pose[:3, 3] - center) / .6
    hand_rotation = C.T @ pose[:3, :3] @ origin[:3, :3].T @ C
    model.hand.update(pose=hand_pose, raw_quaternion=Rotation.from_matrix(hand_rotation).as_quat())
    last = start
    period = 1. / 30.
    largest_step = 0.
    for tick in range(90):
        model.hand['last_rx'] = now = tick * period
        target = model.step(now, period, measured_joints=start)
        largest_step = max(largest_step, abs(target[axis]-last[axis]))
        last = target
    assert largest_step > math.radians(8.) * period
    assert sign * math.degrees(last[axis]) > 1.
    np.testing.assert_array_equal(model.step(now + .45), last)
    assert model.active
    np.testing.assert_array_equal(model.step(now + .51), last)
    assert not model.active


def test_idle_check_preserves_joint_limit_reason():
    from quest_hand_input import wait_for_idle_pose

    control = operator_panel.control
    cfg = {'manufacturer_joint_limits_rad': control.PIPER_X_FACTORY_LIMITS}
    posture = [0., .5, -.5, math.radians(90.107), 0., 0.]
    bridge = SimpleNamespace(assert_driver=lambda: control.check_manufacturer_position(cfg, posture))

    with pytest.raises(control.JointLimitError, match=r'J4 实测 \+90.107° 超限'):
        wait_for_idle_pose(bridge, None, cfg, None, lambda: False)


def test_integrated_panel_keeps_clearance_across_moves(config, monkeypatch):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    path = operator_panel.ALL_AXES_CONFIG
    cfg = operator_panel.load_config(all_axes=True)
    cfg['integrated_control'] = True
    operator_panel.save_config(cfg, path)
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')

    from PyQt5.QtWidgets import QApplication
    from piperx_shell_capture.platform_live import LiveStore
    from piperx_shell_capture.robot_control_gui import RobotControlPanel

    app = QApplication.instance() or QApplication([])
    recording = False
    panel = operator_panel.panel_type(RobotControlPanel)(LiveStore(), path, offline=True, busy=lambda: recording,
                                                        latch=operator_panel.control.StopLatch())
    panel.jog_speed.setText('300.125')
    assert math.degrees(panel.requested_speed()) == pytest.approx(300.125)
    panel.allow.setChecked(True)
    for _ in range(2):
        panel.run_job(lambda: None, motion=True)
        deadline = time.monotonic() + 2
        while panel.jobs and time.monotonic() < deadline:
            app.processEvents()
            time.sleep(.005)
        assert not panel.jobs and panel.allow.isChecked()
    recording = True
    panel.refresh()
    assert not panel.allow.isChecked()
    assert panel.close()


def test_integrated_return_preview_follows_shared_motion_settings(config, monkeypatch, tmp_path):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    path = operator_panel.ALL_AXES_CONFIG
    cfg = operator_panel.load_config(all_axes=True)
    cfg.update(integrated_control=True, pose_root=str(tmp_path / 'poses'),
               jog_motor_acceleration_limits_rad_s2=[5.] * 6)
    operator_panel.save_config(cfg, path)
    current = cfg['test_hold_target_rad']
    target = list(current)
    target[0] += math.radians(5.)
    pose = operator_panel.control.save_pose(cfg, 'return test', dict(
        joints_rad=target, tcp_xyz_xyzw=[.2, .1, .3, 0., 0., 0., 1.], frame_verified=True))
    monkeypatch.setattr(operator_panel.control, 'measured_snapshot', lambda *args: dict(joints_rad=current))
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')

    from PyQt5.QtWidgets import QApplication
    from piperx_shell_capture.platform_live import LiveStore
    from piperx_shell_capture.robot_control_gui import RobotControlPanel

    app = QApplication.instance() or QApplication([])
    panel = operator_panel.panel_type(RobotControlPanel)(LiveStore(), path, offline=True,
                                                        latch=operator_panel.control.StopLatch())
    panel.saved.setCurrentIndex(0)
    panel.jog_speed.setText('0.20')
    panel.preview_return()
    slow = panel.preview['duration_seconds']
    assert math.degrees(panel.preview['max_speed_rad_s']) == pytest.approx(.20)
    panel.jog_speed.setText('')
    assert panel.preview is None and panel.preview_path == str(pose)
    panel.jog_speed.setText('0.80')
    assert panel.preview['duration_seconds'] < slow
    assert math.degrees(panel.preview['max_speed_rad_s']) == pytest.approx(.80)
    fast = panel.preview['duration_seconds']
    panel.jog_acceleration.setText('0.10')
    assert panel.preview['duration_seconds'] > fast
    assert math.degrees(panel.preview['max_accel_rad_s2']) == pytest.approx(.10)
    assert panel.preview['operator_return'] and panel.preview['target_rad'] == target
    assert panel.close()


def test_return_from_ended_teaching_uses_current_angles(config, monkeypatch):
    _, generation = config
    operator_panel.prepare(generation, all_axes=True)
    cfg = operator_panel.load_config(all_axes=True)
    q = list(map(math.radians, (8.072, 65.097, -68.072, 70.911, -2.257, 1.46)))
    frames = []
    status = SimpleNamespace(timestamp=time.time(), msg=SimpleNamespace(
        ctrl_mode=2, mode_feedback=1, arm_status=0, err_code=0, teach_status=2, motion_status=0))

    def send_mode(frame):
        frames.append(('mode', frame.ctrl_mode))
        status.msg.ctrl_mode = frame.ctrl_mode
        status.timestamp = time.time()

    sdk = SimpleNamespace(get_arm_status=lambda: SimpleNamespace(timestamp=time.time(), msg=status.msg),
                          _send_msg=send_mode, _MSG_ModeCtrl=SimpleNamespace,
                          set_auto_set_motion_mode_enabled=lambda enabled: None,
                          move_j=lambda values: frames.append(('hold', list(values))))
    monkeypatch.setattr(operator_panel.control, 'disabled_enable_snapshot', lambda arm, config: (q, [True] * 6))
    driver_class = operator_panel.held_driver_type(object)
    driver = driver_class.__new__(driver_class)
    driver.platform_cfg = cfg
    driver.latch = operator_panel.control.StopLatch()
    driver.agx_arm = sdk

    status.msg.teach_status = 1
    with pytest.raises(ValueError, match='结束示教'):
        driver._return_can_with_current_pose()
    assert frames == []
    status.msg.teach_status = 2
    driver._return_can_with_current_pose()
    assert frames == [('mode', 0), ('hold', q), ('mode', 1), ('hold', q)]

    frames.clear()
    driver._return_can_with_current_pose()
    assert frames == [('hold', q)]


def test_enable_preloads_measured_position_then_waits_for_drive_feedback(config, monkeypatch):
    cfg, _ = config
    q = cfg['test_hold_target_rad']
    latch = operator_panel.control.StopLatch()
    enabled = False
    frames = []
    arm = SimpleNamespace(ctrl_mode=0, mode_feedback=1, arm_status=0, err_code=0, teach_status=0, motion_status=0)

    def enable():
        nonlocal enabled
        frames.append(('enable',))
        enabled = True

    def mode(frame):
        frames.append(('mode', frame.ctrl_mode))
        arm.ctrl_mode = frame.ctrl_mode

    sdk = SimpleNamespace(get_arm_status=lambda: SimpleNamespace(timestamp=time.time(), msg=arm),
                          _send_msg=mode, _MSG_ModeCtrl=SimpleNamespace, enable=enable,
                          set_auto_set_motion_mode_enabled=lambda value: None,
                          get_joint_angles=lambda: SimpleNamespace(timestamp=time.time(), msg=q),
                          get_driver_states=lambda index: SimpleNamespace(timestamp=time.time(), msg=SimpleNamespace(
                              foc_status=SimpleNamespace(driver_enable_status=enabled))),
                          move_j=lambda values: frames.append(('hold', list(values))))
    monkeypatch.setattr(operator_panel.control, 'disabled_enable_snapshot', lambda arm, cfg: (q, [enabled]*6))
    driver_type = operator_panel.held_driver_type(object)
    driver = driver_type.__new__(driver_type)
    driver.agx_arm = sdk
    driver.platform_cfg = cfg
    driver.latch = latch
    driver._return_can_with_current_pose(enable_motors=True)
    assert frames.count(('enable',)) == 1
    assert frames[0] == frames[2] == frames[-1] == ('hold', q)
    assert frames[1] == ('mode', 1)


def test_stop_reset_releases_only_after_normal_feedback(config, monkeypatch):
    cfg, _ = config
    latch = operator_panel.control.StopLatch()
    latch.stop()
    q = cfg['test_hold_target_rad']
    arm = SimpleNamespace(arm_status=1, err_code=0)
    frames = []

    def reset():
        frames.append('reset')
        arm.arm_status = 0

    sdk = SimpleNamespace(get_arm_status=lambda: SimpleNamespace(timestamp=time.time(), msg=arm), reset=reset)
    monkeypatch.setattr(operator_panel.control, 'disabled_enable_snapshot', lambda arm, cfg: (q, [False]*6))
    monkeypatch.setattr(operator_panel.control, 'manual_motion_lock', lambda cfg: nullcontext())
    driver_type = operator_panel.held_driver_type(object)
    driver = driver_type.__new__(driver_type)
    driver.agx_arm = sdk
    driver.platform_cfg = cfg
    driver.latch = latch
    driver.command_lock = threading.RLock()
    response = driver.reset_after_stop(SimpleNamespace(), SimpleNamespace())
    assert response.success and not latch.read()['latched']
    assert frames == ['reset']
    assert driver.hold_recovery_required and not driver.control_enabled
