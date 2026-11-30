"""Low-speed manual control UI and immutable measured pose records."""
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
from PyQt5 import QtCore as C, QtWidgets as W

from .robot_control import (arm_stop_latch, joint_plan, load_control_config, measured_snapshot,
                            read_pose, require_manual_commissioning, save_pose, check_joint_test_feedback,check_manufacturer_position)


class ControlJob(C.QThread):
    result = C.pyqtSignal(object)
    error = C.pyqtSignal(str)
    def __init__(self, fn, parent=None):
        super().__init__(parent); self.fn = fn
    def run(self):
        try:
            self.result.emit(self.fn())
        except Exception as exc:
            self.error.emit(str(exc))


class RobotControlPanel(W.QWidget):
    stopped = C.pyqtSignal()
    idle = C.pyqtSignal()

    def __init__(self, store, config_path=None, busy=lambda: False, offline=False, parent=None, latch=None):
        super().__init__(parent)
        self.store = store; self.cfg = load_control_config(config_path); self.other_busy = busy; self.offline = offline
        self.latch = latch or arm_stop_latch(self.cfg); self.bridge = None; self.jobs = set(); self.connecting = False
        self.motion_job = None; self.cancel = threading.Event(); self.active_button = None
        self.preview = None; self.preview_path = None; self.pose_files = []; self.last_scan = 0
        root = W.QVBoxLayout(self)
        self.arm_name = '左臂' if self.cfg.get('namespace') == '/left' else '右臂'
        title = W.QLabel(self.arm_name + '控制'); title.setStyleSheet('font-size:25px;font-weight:700;'); root.addWidget(title)
        self.joint_test = self.cfg.get('control_profile') == 'joint_test'
        text = W.QLabel('临时 J1 验证 · 每步 0.1° · 起点附近 ±0.25° · 厂家速度 1% · TCP 显示为法兰参考点。其它关节、末端与夹爪控制关闭。' if self.joint_test else self.arm_name + ' · 实测反馈 · 低速点动 · 保存与返回位姿。RC3 和 PEA 录制期间禁止手动移动；停止操作始终优先。')
        text.setWordWrap(True); root.addWidget(text)
        self.status = W.QLabel(); self.status.setWordWrap(True); root.addWidget(self.status)
        row = W.QHBoxLayout(); self.connect_button = W.QPushButton('连接控制服务（只读检查）')
        self.connect_button.clicked.connect(self.connect_services); row.addWidget(self.connect_button)
        self.stop_button = W.QPushButton('电子急停（可能卸力）'); self.stop_button.clicked.connect(self.emergency_stop)
        self.stop_button.setStyleSheet('background:#bb2525;color:white;font-size:19px;font-weight:700;padding:12px;')
        row.addWidget(self.stop_button); self.reset_button = W.QPushButton('解除急停（先保持支撑）')
        self.reset_button.clicked.connect(self.reset_stop); row.addWidget(self.reset_button); root.addLayout(row)
        self.hold_button = W.QPushButton('停止并保持当前位置（正常停止）'); self.hold_button.clicked.connect(self.hold_current)
        root.addWidget(self.hold_button)
        self.result = W.QLabel('电子急停可能卸力下落，不能用于悬空保持。正常停止使用位置保持；电子急停经通信链路发送，不能代替实体急停。')
        self.result.setWordWrap(True); root.addWidget(self.result)
        self.allow = W.QCheckBox('已清场并在急停旁，允许低速手动控制（松开移动按钮即停止）')
        self.allow.toggled.connect(lambda value: None if value else self.release_motion()); root.addWidget(self.allow)
        self.support_confirm=W.QCheckBox('机械臂已有可靠承托并停稳，允许捕获当前位置用于复位/使能')
        self.support_confirm.setVisible(bool(self.cfg.get('dynamic_test_scope')));root.addWidget(self.support_confirm)
        self.enable_button = W.QPushButton('使能电机（不移动）'); self.enable_button.clicked.connect(self.enable_motors)
        root.addWidget(self.enable_button)
        feedback = W.QGroupBox('当前位置'); fl = W.QVBoxLayout(feedback)
        self.positions = W.QLabel('等待关节、末端与夹爪反馈'); self.positions.setWordWrap(True); fl.addWidget(self.positions)
        root.addWidget(feedback)
        grid = W.QHBoxLayout(); root.addLayout(grid); self.motion_buttons = []
        jbox = W.QGroupBox('关节点动'); jl = W.QGridLayout(jbox)
        self.joint_step = W.QDoubleSpinBox(); self.joint_step.setRange(.1, 1); self.joint_step.setSingleStep(.1); self.joint_step.setValue(.5)
        self.joint_step.setSuffix(' °'); jl.addWidget(W.QLabel('每次点动角度'), 0, 0); jl.addWidget(self.joint_step, 0, 1, 1, 2)
        if self.joint_test:
            self.joint_step.setValue(.1); self.joint_step.setEnabled(False)
        for axis in range(6):
            jl.addWidget(W.QLabel(f'J{axis+1}'), axis + 1, 0)
            for col, sign in [(1, -1), (2, 1)]:
                b = W.QPushButton('− 按住' if sign < 0 else '+ 按住')
                b.pressed.connect(lambda a=axis, s=sign, button=b: self.jog_joint(a, s, button))
                b.released.connect(self.release_motion); jl.addWidget(b, axis + 1, col); self.motion_buttons.append(b)
        grid.addWidget(jbox)
        cbox = W.QGroupBox('末端点动 · 基座坐标系'); cl = W.QGridLayout(cbox)
        cl.addWidget(W.QLabel(f"平移 {self.cfg['cartesian_step_m']*1000:g} mm / 旋转 {math.degrees(self.cfg['rotation_step_rad']):.1f}°，每次按住完成一小步"), 0, 0, 1, 3)
        for axis, name in enumerate(('X', 'Y', 'Z', 'RX', 'RY', 'RZ')):
            cl.addWidget(W.QLabel(name), axis + 1, 0)
            for col, sign in [(1, -1), (2, 1)]:
                b = W.QPushButton('− 按住' if sign < 0 else '+ 按住')
                b.pressed.connect(lambda a=axis, s=sign, button=b: self.jog_cartesian(a, s, button))
                b.released.connect(self.release_motion); cl.addWidget(b, axis + 1, col); self.motion_buttons.append(b)
        grid.addWidget(cbox)
        poses = W.QGroupBox('保存当前位置与返回'); pl = W.QVBoxLayout(poses)
        row = W.QHBoxLayout(); self.name = W.QLineEdit('start_pose'); row.addWidget(W.QLabel('位姿名称')); row.addWidget(self.name)
        self.save_button = W.QPushButton('记录当前位置'); self.save_button.clicked.connect(self.save_current); row.addWidget(self.save_button)
        pl.addLayout(row); self.saved = W.QComboBox(); self.saved.currentIndexChanged.connect(self.invalidate_preview); pl.addWidget(self.saved)
        row = W.QHBoxLayout(); self.preview_button = W.QPushButton('生成返回预览（不移动）'); self.preview_button.clicked.connect(self.preview_return)
        self.restore_button = W.QPushButton('按住返回保存位置'); self.restore_button.pressed.connect(self.restore)
        self.restore_button.released.connect(self.release_motion); self.motion_buttons.append(self.restore_button)
        row.addWidget(self.preview_button); row.addWidget(self.restore_button); pl.addLayout(row)
        self.preview_label = W.QLabel('保存关节、末端、夹爪和时间戳。返回只恢复六个关节，夹爪保持当前开度。')
        self.preview_label.setWordWrap(True); pl.addWidget(self.preview_label); root.addWidget(poses)
        root.addStretch()
        self.timer = C.QTimer(self); self.timer.timeout.connect(self.refresh); self.timer.start(150)
        W.QApplication.instance().installEventFilter(self)
        self.scan_poses(); self.refresh(); C.QTimer.singleShot(0, self.connect_if_ros_running)

    def busy(self):
        return self.motion_job is not None

    def run_job(self, fn, callback=None, motion=False):
        job = ControlJob(fn, self); self.jobs.add(job)
        job.result.connect(callback or (lambda result: self.result.setText(str(result))))
        job.error.connect(lambda error: self.result.setText('操作未完成：' + error))
        def done():
            if motion:
                self.motion_job = None
                self.active_button = None
                if not self.cfg.get('integrated_control'):
                    self.allow.setChecked(False)
            self.jobs.discard(job); job.deleteLater(); self.idle.emit()
        job.finished.connect(done)
        if motion:
            self.motion_job = job
        job.start()

    def connect_if_ros_running(self):
        if self.offline:
            return
        try:
            import rclpy
            if rclpy.ok():
                self.connect_services()
        except ImportError:
            pass

    def connect_services(self):
        if self.offline or self.bridge or self.connecting:
            return
        self.connecting = True
        def connect():
            from .robot_control_ros import ROSControlBridge
            return ROSControlBridge(self.store, self.cfg, self.latch)
        def ready(bridge):
            if self.bridge is None:
                self.bridge = bridge
            else:
                bridge.close()
            self.connecting = False
            self.result.setText('已连接 ROS 控制客户端；没有启动驱动、使能电机或发送移动命令。')
        job = ControlJob(connect, self); self.jobs.add(job)
        job.result.connect(ready)
        job.error.connect(lambda e: (setattr(self, 'connecting', False), self.result.setText(e)))
        job.finished.connect(lambda: (self.jobs.discard(job), job.deleteLater(), self.idle.emit())); job.start()

    def emergency_stop(self):
        self.latch.stop(); self.cancel.set(); self.allow.setChecked(False)
        self.support_confirm.setChecked(False)
        self.result.setText('软件停止已锁定；正在请求电子急停，可能卸力下落，请支撑机械臂并现场确认。')
        self.stopped.emit()
        self.refresh()
        def stop():
            if self.offline:
                return '离线界面：软件停止已锁定，未发送硬件命令'
            if self.bridge is None:
                end = time.monotonic() + .5
                while self.connecting and self.bridge is None and time.monotonic() < end:
                    time.sleep(.01)
            if self.bridge is None:
                from .robot_control_ros import ROSControlBridge
                self.bridge = ROSControlBridge(self.store, self.cfg, self.latch)
                time.sleep(.3)
            return self.bridge.emergency_stop()
        self.run_job(stop)

    def reset_stop(self):
        if self.cfg.get('dynamic_test_scope') and not self.support_confirm.isChecked():
            self.result.setText('请先确认机械臂已有可靠承托并停稳');return
        if self.bridge and not self.busy() and not self.other_busy():
            self.run_job(self.bridge.reset_stop)

    def hold_current(self):
        if not self.bridge or self.latch.read()['latched']:
            self.result.setText('电子停止锁定中，不能用保持按钮恢复控制。'); return
        if self.busy():
            self.release_motion()
        elif not self.other_busy():
            self.run_job(self.bridge.normal_stop)

    def enable_motors(self):
        if self.can_enable() and self.bridge:
            self.run_job(lambda: self.bridge.set_enabled(True))

    def can_enable(self):
        if not self.cfg.get('dynamic_test_scope'):return self.can_move()
        if (self.offline or not self.allow.isChecked() or not self.support_confirm.isChecked() or
                self.other_busy() or self.jobs or self.bridge is None or self.latch.read()['latched']):return False
        try:
            state=self.bridge.driver_state();require_manual_commissioning(self.cfg)
            sample=measured_snapshot(self.store,self.cfg);check_manufacturer_position(self.cfg,sample['joints_rad'])
            return state.get('ready') and not state.get('motors_enabled') and state.get('fault') is False
        except Exception:return False

    def can_move(self):
        if self.offline or not self.allow.isChecked() or self.other_busy() or self.busy() or self.bridge is None:
            return False
        try:
            driver=self.bridge.driver_state() if self.joint_test else None
            require_manual_commissioning(self.cfg); self.latch.check()
            sample = measured_snapshot(self.store, self.cfg)
            check_joint_test_feedback(self.cfg, sample['joints_rad'])
            if self.joint_test and not driver.get('ready'):
                return False
            if self.cfg.get('dynamic_test_scope') and (self.jobs or not driver.get('motors_enabled')):return False
            return True
        except Exception:
            return False

    def start_motion(self, button, fn):
        if not self.can_move():
            self.result.setText('请先完成设备验收、连接控制服务并确认清场；录制时不能手动移动。'); return
        self.cancel = threading.Event(); self.active_button = button
        action = 'Esc 正常停止并保持' if self.cfg.get('integrated_control') else 'Esc 发送紧急停止'
        self.result.setText('低速移动中；松开按钮停止，' + action + '。')
        self.run_job(fn, lambda r: self.result.setText('目标已通过新鲜实测反馈确认；夹爪未改变。'), motion=True)

    def release_motion(self):
        if self.busy() and not self.cancel.is_set():
            self.cancel.set()
            if self.bridge and not self.latch.read()['latched']:
                self.run_job(self.bridge.normal_stop)

    def jog_joint(self, axis, sign, button):
        try:
            if self.joint_test and axis != 0:
                raise ValueError('临时模式只允许 J1 点动')
            sample = measured_snapshot(self.store, self.cfg)
            current = np.asarray(sample['joints_rad']).copy()
            if self.joint_test:current[1:]=self.bridge.driver_state()['hold_target_rad'][1:]
            target = current.copy(); target[axis] += sign * math.radians(self.joint_step.value())
            plan = joint_plan(self.cfg, current, target)
            self.start_motion(button, lambda: self.bridge.run_joint(plan, self.cancel.is_set))
        except Exception as exc:
            self.result.setText(str(exc))

    def jog_cartesian(self, axis, sign, button):
        if self.joint_test:
            self.result.setText('临时 J1 测试模式未开放末端控制'); return
        self.start_motion(button, lambda: self.bridge.run_cartesian(axis, sign, self.cancel.is_set))

    def save_current(self):
        try:
            if self.cfg.get('dynamic_test_scope') and self.bridge:self.bridge.driver_state()
            path = save_pose(self.cfg, self.name.text().strip(), measured_snapshot(self.store, self.cfg,allow_unverified_frame=not self.cfg['commissioned']))
            self.scan_poses(); self.result.setText('已记录实测位置，未发送运动命令：\n' + str(path))
        except Exception as exc:
            self.result.setText(str(exc))

    def scan_poses(self):
        previous = self.saved.currentData(); self.last_scan = time.monotonic()
        self.saved.blockSignals(True); self.saved.clear()
        for p in sorted(Path(self.cfg['pose_root']).glob('*.json'), reverse=True):
            try:
                label=json.loads(p.read_text()).get('name',p.name)
                self.saved.addItem(label+' · '+p.name,str(p))
            except (OSError,ValueError):
                continue
        if previous:
            self.saved.setCurrentIndex(max(0, self.saved.findData(previous)))
        self.saved.blockSignals(False)

    def invalidate_preview(self, *_):
        self.preview = None; self.preview_path = None
        if hasattr(self, 'preview_label'):
            self.preview_label.setText('选择位姿后生成新的返回预览。夹爪不自动恢复。')

    def preview_return(self):
        try:
            if self.cfg.get('dynamic_test_scope') and self.bridge:self.bridge.driver_state()
            sample = measured_snapshot(self.store, self.cfg,allow_unverified_frame=not self.cfg['commissioned'])
            path = self.saved.currentData()
            if not path:
                raise ValueError('请先保存或选择一个位姿')
            target = read_pose(path, self.cfg)
            current=np.asarray(sample['joints_rad']).copy()
            if self.joint_test:
                current[1:]=self.bridge.driver_state()['hold_target_rad'][1:];target[1:]=current[1:]
            self.preview = joint_plan(self.cfg, current, target); self.preview_path = path
            self.preview_label.setText(f"返回用时约 {self.preview['duration_seconds']:.1f} 秒，最大关节速度 {math.degrees(self.preview['max_speed_rad_s']):.1f}°/s。\n"
                                       '夹爪保持不变；轨迹未做障碍物碰撞规划，请确认路径空旷后按住返回。')
            if self.joint_test:self.preview_label.setText(self.preview_label.text()+'\n临时模式仅返回 J1，其它关节维持既有保持目标。')
        except Exception as exc:
            self.invalidate_preview(); self.result.setText(str(exc))

    def restore(self):
        if not self.preview or self.preview_path != self.saved.currentData():
            self.result.setText('请先生成当前所选位姿的返回预览。'); return
        if self.cfg.get('dynamic_test_scope'):
            try:
                self.bridge.driver_state()
                read_pose(self.preview_path,self.cfg)
            except Exception as exc:
                self.invalidate_preview();self.result.setText(str(exc));return
        self.start_motion(self.restore_button, lambda: self.bridge.run_joint(self.preview, self.cancel.is_set))

    def refresh(self):
        state = self.latch.read(); message = '软件停止已锁定' if state['latched'] else '软件停止未锁定'
        message += (' · J1 受限测试，正式控制未开放' if self.joint_test else ' · 已配置设备验收') if self.cfg['commissioned'] else ' · 手动运动未验收，保持关闭'
        if self.other_busy():
            message += ' · 录制中，手动移动禁止'
        if self.cfg.get('namespace') == '/left':
            try:
                can_up = Path('/sys/class/net/can1/operstate').read_text().strip() == 'up'
            except OSError:
                can_up = False
            message = ('can1 已启用' if can_up else 'can1 未启用 · 等待左臂接线') + ' · ' + message
            if self.cfg.get('left_initial_handover'):
                message += f" · 初次点动上限 {math.degrees(self.cfg['max_joint_speed_rad_s']):g}°/s"
            self.stop_button.setEnabled(not self.offline and self.cfg['commissioned'])
            self.allow.setEnabled(not self.offline)
            self.support_confirm.setEnabled(not self.offline)
        self.status.setText(message)
        try:
            s = measured_snapshot(self.store, self.cfg,allow_unverified_frame=not self.cfg['commissioned'])
            gripper = f" · 夹爪 {s['gripper_width_m']*1000:.2f} mm" if s['gripper_width_m'] is not None else ' · 夹爪反馈缺失'
            self.positions.setText('  '.join(f'J{i+1} {math.degrees(v):.2f}°' for i, v in enumerate(s['joints_rad'])) +
                                   '\nTCP：' + ' / '.join(f'{v*1000:.2f}' for v in s['tcp_xyz_xyzw'][:3]) + ' mm' + gripper+
                                   (' · 坐标系待验收，仅供原始记录' if not s['frame_verified'] else ''))
            fresh = True
        except Exception as exc:
            self.positions.setText(str(exc)); fresh = False
        ready = self.can_move()
        if self.cfg.get('dynamic_test_scope') and self.preview and self.preview.get('test_scope_generation')!=self.cfg.get('test_scope_generation'):
            self.invalidate_preview()
        for b in self.motion_buttons:
            b.setEnabled((ready and (b is not self.restore_button or self.preview is not None)) or
                         (self.busy() and b is self.active_button))
        if self.joint_test:
            for b in self.motion_buttons[2:24]:
                b.setEnabled(False)
        idle=not self.busy() and (not self.cfg.get('dynamic_test_scope') or not self.jobs)
        self.save_button.setEnabled(fresh and idle)
        self.preview_button.setEnabled(fresh and idle and not self.other_busy())
        self.enable_button.setEnabled(self.can_enable())
        hold_ready = False
        if self.bridge and not self.offline and not state['latched'] and not self.other_busy():
            try:
                require_manual_commissioning(self.cfg)
                driver = self.bridge.driver_state()
                hold_ready = bool(driver.get('ready') and driver.get('motors_enabled') and fresh)
            except Exception:
                pass
        self.hold_button.setEnabled(hold_ready)
        self.reset_button.setEnabled(bool(state['latched'] and self.cfg['commissioned'] and self.bridge and idle and not self.other_busy() and
            (not self.cfg.get('dynamic_test_scope') or self.support_confirm.isChecked())))
        self.connect_button.setEnabled(not self.offline and not self.bridge and not self.connecting)
        if time.monotonic() - self.last_scan > 4:
            self.scan_poses()
        if self.cfg.get('dynamic_test_scope') and not self.offline:
            now=time.monotonic()
            if now-getattr(self,'last_telemetry',0)>.5:
                self.last_telemetry=now
                try:
                    from .core import atomic_json
                    path=Path.home()/'agx_arm_ws/logs/control_panel_state.json';path.parent.mkdir(parents=True,exist_ok=True)
                    atomic_json(path,dict(pid=__import__('os').getpid(),wall_time=time.time(),result=self.result.text(),positions=self.positions.text(),
                        stop_latched=state['latched'],reset_enabled=self.reset_button.isEnabled(),enable_enabled=self.enable_button.isEnabled(),
                        J1_plus_enabled=self.motion_buttons[1].isEnabled(),scope_generation=self.cfg.get('test_scope_generation',0),jobs=len(self.jobs)))
                except OSError:pass

    def eventFilter(self, obj, event):
        if event.type() in (C.QEvent.ApplicationDeactivate, C.QEvent.WindowDeactivate) and self.busy():
            self.release_motion()
        return False

    def shutdown(self):
        self.release_motion()
        if self.jobs:
            return False
        self.timer.stop(); W.QApplication.instance().removeEventFilter(self)
        if self.bridge:
            self.bridge.close(); self.bridge = None
        return True


def make_control_panel(store, config_path=None, **kwargs):
    if kwargs.get('offline') and config_path is None:
        config_path = Path.home() / 'agx_arm_ws/robot_control_config/hardware.yaml'
    cfg = load_control_config(config_path)
    if cfg.get('integrated_control') is True and (not kwargs.get('offline') or cfg['namespace'] == '/left'):
        from .operator_panel import panel_type
        return panel_type(RobotControlPanel)(store, config_path, **kwargs)
    return RobotControlPanel(store, config_path, **kwargs)
