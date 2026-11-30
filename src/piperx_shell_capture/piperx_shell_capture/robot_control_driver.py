"""Opt-in platform driver. No automatic enabling or recovery enabling; never starts on UI launch."""
import argparse
import json
import math
import os
from pathlib import Path
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger, SetBool
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode

from .robot_control import (DEFAULT_GRIPPER_MAX_WIDTH_M, DriverSafety, arm_stop_latch, load_control_config,
                            require_manual_commissioning, rig_fingerprint, check_joint_test_target, check_joint_test_feedback, disabled_enable_snapshot,
                            check_manufacturer_position,guided_test_scope,SCOPE_KEYS)


class PlatformControlDriver(AgxArmRosNode):
    def __init__(self, cfg):
        self.platform_cfg = cfg; self.latch = arm_stop_latch(cfg)
        self.stop_feedback = threading.Event(); self.command_lock = threading.RLock()
        self.last_command = time.monotonic(); self.platform_group = ReentrantCallbackGroup()
        self.joint_test = cfg.get('control_profile') == 'joint_test'
        self.test_prepared = not self.joint_test
        self.test_enable_primed = not self.joint_test
        self.test_hold_target = list(cfg.get('test_hold_target_rad',cfg.get('test_center_rad',[])))
        super().__init__()
        self.safety = DriverSafety(self.agx_arm, self.latch)
        self.platform_pub = self.create_publisher(DiagnosticArray, 'feedback/platform_control_state', 10)
        self.platform_timer = self.create_timer(.1, self.publish_platform_state)
        generation = cfg.get('test_entry_reset_generation')
        if self.joint_test and generation is not None:
            deadline = time.monotonic()+3
            while True:
                self.latch.check(generation)
                try:
                    _, flags = disabled_enable_snapshot(self.agx_arm, cfg)
                    status = self.agx_arm.get_arm_status()
                    if any(flags) or status is None or time.time()-status.timestamp > cfg['feedback_timeout_s'] or status.msg.arm_status != 0:
                        raise ValueError('恢复测试需要复位后的六轴失能与正常状态')
                    break
                except ValueError:
                    if time.monotonic()>=deadline:raise
                    time.sleep(.05)
            self.test_prepared = True  # Read-only admission; motor enable remains an explicit request.
        hold_generation=cfg.get('test_entry_hold_generation')
        if self.joint_test and hold_generation is not None:
            self.latch.check(hold_generation)
            check_joint_test_target(cfg,self.test_hold_target)
            deadline=time.monotonic()+3
            while True:
                try:
                    _,flags=disabled_enable_snapshot(self.agx_arm,cfg)
                    status=self.agx_arm.get_arm_status()
                    if not all(flags) or status is None or time.time()-status.timestamp>cfg['feedback_timeout_s'] or status.msg.arm_status!=0 or status.msg.ctrl_mode!=1 or status.msg.mode_feedback!=1:
                        raise ValueError('保持状态交接要求六轴使能、正常 CAN 关节模式')
                    break
                except ValueError:
                    if time.monotonic()>=deadline:raise
                    time.sleep(.05)
            self.test_prepared=True;self.test_enable_primed=True

    def _load_parameters(self):
        super()._load_parameters()
        if (self.arm_type != 'piper_x' or self.can_port != self.platform_cfg.get('can_port', 'can0') or
                self.get_namespace() != self.platform_cfg['namespace']):
            raise ValueError('control driver requires the configured PiPER-X CAN interface and namespace')
        self.auto_enable = False; self.control_enabled = False; self.fast_mode = False
        # Test startup only reads feedback. Apply CAN mode/speed while electronically stopped at reset.
        self.speed_percent = 0 if self.joint_test else self.platform_cfg['speed_percent']
        self.tcp_offset = self.platform_cfg['tcp_offset_m_rad']
        self.set_parameters([Parameter('auto_enable', value=False), Parameter('control_enabled', value=False),
                             Parameter('fast_mode', value=False), Parameter('speed_percent', value=self.speed_percent)])

    def _setup_services(self):
        # Electronic stop has a reentrant callback group; enabling cannot queue it behind a long callback.
        self.create_service(Trigger, 'platform/emergency_stop', self.stop_callback, callback_group=self.platform_group)
        self.create_service(Trigger, 'platform/reset_stop', self.reset_callback)
        self.create_service(Trigger, 'platform/hold', self.hold_callback, callback_group=self.platform_group)
        self.create_service(SetBool, 'enable_agx_arm', self._enable_callback)
        self.create_service(SetBool, 'control_enable', self._control_gate_callback, callback_group=self.platform_group)

    def _check_can_control(self):
        if self.joint_test:
            try:
                require_manual_commissioning(self.platform_cfg)
                if not self.test_prepared:
                    return False
            except ValueError:
                self.control_enabled = False
                return False
        if self.latch.read()['latched']:
            return False
        return super()._check_can_control()

    def _control_gate_callback(self, request, response):
        with self.command_lock:
            if request.data:
                try:
                    self.latch.check(); require_manual_commissioning(self.platform_cfg)
                    if self.joint_test and not self.test_prepared:
                        raise ValueError('请先在静止状态测试电子停止和复位')
                    if not self._check_arm_ready() or not self.enable_flag:
                        raise ValueError('arm feedback/motor enable not ready')
                    self.agx_arm.set_speed_percent(self.platform_cfg['speed_percent'])
                    self.last_command = time.monotonic()
                except Exception as exc:
                    response.success = False; response.message = str(exc); return response
            self.control_enabled = bool(request.data)
            response.success = True; response.message = 'control gate opened' if request.data else 'control gate closed'
            return response

    def _enable_arm(self, enable, timeout=5):
        if enable:
            generation=self.latch.check()
            require_manual_commissioning(self.platform_cfg)
            if self.joint_test and not self.test_prepared:
                raise ValueError('临时测试需先完成电子停止与复位')
            q, flags = disabled_enable_snapshot(self.agx_arm, self.platform_cfg,allow_rebase=True)
            if all(flags):
                if self.joint_test and not self.test_enable_primed:
                    raise ValueError('电机由外部使能，临时测试未接管')
                return True
            if self.platform_cfg.get('dynamic_test_scope'):
                self.capture_supported_scope(stopped=False)
                q,flags=disabled_enable_snapshot(self.agx_arm,self.platform_cfg)
                if any(flags):raise ValueError('捕获期间电机状态变化，未发送使能')
            # Reset may have cleared its earlier hold target. Re-prime only while every joint is disabled.
            with self.command_lock:
                self.latch.check(generation);self.control_enabled = False
                self.agx_arm.set_speed_percent(self.platform_cfg['speed_percent'])
                self.agx_arm.move_j(q)
            if self.joint_test:self.test_hold_target=list(q)
            self.latch.check(generation)
        result = super()._enable_arm(enable, timeout)
        if enable and result:self.test_enable_primed = True
        if enable and self.latch.read()['latched']:
            self.control_enabled = False
            raise RuntimeError('stop requested during enable; control gate remains closed')
        return result

    def stop_callback(self, request, response):
        self.latch.stop('operator electronic emergency stop')
        self.control_enabled = False
        if self.joint_test:self.test_prepared = False;self.test_enable_primed = False
        try:
            with self.command_lock:
                self.control_enabled = False
                response.message = self.safety.emergency_stop()
            response.success = True
        except Exception as exc:
            response.success = False; response.message = '电子停止发送失败：' + str(exc)
        return response

    def reset_callback(self, request, response):
        try:
            require_manual_commissioning(self.platform_cfg)
            if not self._check_arm_ready():
                raise ValueError('fresh feedback required before reset')
            for i in range(1, 7):
                state = self.agx_arm.get_motor_states(i)
                if state is None or time.time()-state.timestamp > self.platform_cfg['feedback_timeout_s'] or abs(state.msg.velocity) > .02:
                    raise ValueError('wait for stationary measured motor feedback')
            captured_generation=None
            if self.platform_cfg.get('dynamic_test_scope'):
                captured_generation=self.capture_supported_scope(stopped=True)
            with self.command_lock:
                self.control_enabled = False
                if not self.latch.read()['latched']:
                    raise ValueError('请先触发电子停止，再复位')
                if captured_generation is not None and self.latch.read()['generation']!=captured_generation:
                    raise ValueError('捕获期间停止状态变化，请重新确认支撑')
                status = self.agx_arm.get_arm_status()
                if status is None or time.time()-status.timestamp > self.platform_cfg['feedback_timeout_s'] or status.msg.arm_status != 1:
                    raise ValueError('控制器尚未确认电子停止，未切换模式或下发目标')
                current = self.agx_arm.get_joint_angles()
                if current is None or time.time()-current.timestamp > self.platform_cfg['feedback_timeout_s']:
                    raise ValueError('fresh measured joints required before reset')
                limits = self.platform_cfg['joint_limits_rad']
                if len(current.msg)!=6 or not all(math.isfinite(v) and lo<=v<=hi for v,(lo,hi) in zip(current.msg,limits)):
                    raise ValueError('当前支撑姿态超出配置范围，未发送复位或旧目标')
                if self.joint_test:
                    check_joint_test_target(self.platform_cfg, current.msg)
                # Both mode/speed change and current-position target are loaded under electronic stop.
                self.agx_arm.set_speed_percent(self.platform_cfg['speed_percent'])
                self.agx_arm.move_j(list(current.msg))
                response.message = self.safety.reset()
                self.test_prepared = True
                if self.joint_test:self.test_enable_primed = False
            response.success = True
        except Exception as exc:
            response.success = False; response.message = str(exc)
        return response

    def capture_supported_scope(self,stopped):
        """Read stable supported feedback; updates only the test window, never sends device commands."""
        import numpy as np
        state=self.latch.read();generation=state['generation']
        if bool(state['latched'])!=bool(stopped) or self.control_enabled:
            raise ValueError('只有停止或六轴失能状态才能捕获新测试窗口')
        samples=[]
        for _ in range(9):
            current=self.agx_arm.get_joint_angles()
            if current is None or time.time()-current.timestamp>self.platform_cfg['feedback_timeout_s']:
                raise ValueError('需要新鲜关节反馈才能捕获当前位置')
            q=check_manufacturer_position(self.platform_cfg,current.msg);samples.append(q)
            status=self.agx_arm.get_arm_status();latch=self.latch.read()
            if (latch['generation']!=generation or bool(latch['latched'])!=bool(stopped) or
                    status is None or time.time()-status.timestamp>self.platform_cfg['feedback_timeout_s'] or
                    status.msg.arm_status!=(1 if stopped else 0)):
                raise ValueError('停止/控制器状态变化，未捕获测试窗口')
            if not stopped:
                _,flags=disabled_enable_snapshot(self.agx_arm,self.platform_cfg,allow_rebase=True)
                if any(flags):raise ValueError('必须六轴均失能才能重新捕获使能位置')
            time.sleep(.05)
        if np.max(np.ptp(samples,axis=0))>math.radians(.03):
            raise ValueError('机械臂尚未停稳，请先可靠支撑后再操作')
        flange=self.agx_arm.get_flange_pose()
        if flange is None or time.time()-flange.timestamp>self.platform_cfg['feedback_timeout_s'] or abs(flange.timestamp-current.timestamp)>.1:
            raise ValueError('需要新鲜法兰反馈')
        update=guided_test_scope(self.platform_cfg,samples[-1],flange.msg[:3],time.time_ns())
        with self.command_lock:
            if self.latch.read()['generation']!=generation:raise ValueError('停止代次变化，捕获取消')
            self.platform_cfg.update(update);self.test_hold_target=list(update['test_hold_target_rad'])
        return generation

    def hold_callback(self, request, response):
        self.control_enabled = False
        try:
            with self.command_lock:
                if self.latch.read()['latched']:
                    response.message = '电子停止锁定保持，未发送运动命令'
                else:
                    if not self.agx_arm.get_joint_enable_status(255):
                        raise ValueError('电机未全部使能，未发送保持目标')
                    js = self.agx_arm.get_joint_angles()
                    if js is None or js.hz <= 0 or time.time() - js.timestamp > self.platform_cfg['feedback_timeout_s']:
                        raise ValueError('fresh measured joints required for hold')
                    limits = self.platform_cfg['joint_limits_rad']
                    if len(js.msg)!=6 or not all(math.isfinite(v) and lo<=v<=hi for v,(lo,hi) in zip(js.msg,limits)):
                        raise ValueError('实测关节超出已配置范围，未发送保持目标')
                    if self.joint_test:
                        require_manual_commissioning(self.platform_cfg)
                        if not self.test_prepared:raise ValueError('temporary test not prepared')
                        check_joint_test_feedback(self.platform_cfg, js.msg)
                        target=list(getattr(self,'test_hold_target',self.platform_cfg['test_center_rad']));target[0]=js.msg[0]
                        check_joint_test_target(self.platform_cfg,target)
                    else:target=list(js.msg)
                    self.agx_arm.move_j(target)
                    response.message = '已发送保持实测关节位置请求，控制入口关闭'
            response.success = True
        except Exception as exc:
            response.success = False; response.message = str(exc)
        return response

    def _joint_states_callback(self, msg):
        with self.command_lock:
            if self._check_can_control() and self._valid_joint_command(msg, allow_gripper_only=True):
                self.last_command = time.monotonic(); super()._joint_states_callback(msg)

    def _move_j_callback(self, msg):
        with self.command_lock:
            if self._check_can_control() and self._valid_joint_command(msg):
                self.last_command = time.monotonic(); super()._move_j_callback(msg)

    def _move_p_callback(self, msg):
        if self.joint_test:
            return
        with self.command_lock:
            if self._check_can_control():
                import numpy as np
                p = msg.pose.position; q = msg.pose.orientation
                values = np.array([p.x,p.y,p.z,q.x,q.y,q.z,q.w])
                if (not np.isfinite(values).all() or abs(np.linalg.norm(values[3:])-1)>.01 or
                        msg.header.frame_id != self.platform_cfg['tcp_frame'] or
                        np.any(values[:3]<self.platform_cfg['workspace_min_m']) or np.any(values[:3]>self.platform_cfg['workspace_max_m'])):
                    self.get_logger().error('invalid Cartesian target rejected');return
                self.last_command = time.monotonic(); super()._move_p_callback(msg)

    def _valid_joint_command(self, msg, allow_gripper_only=False):
        import numpy as np
        if len(msg.name)!=len(msg.position) or len(set(msg.name))!=len(msg.name) or not np.isfinite(msg.position).all():return False
        values=dict(zip(msg.name,msg.position));names=self.platform_cfg['joint_names']
        if self.platform_cfg.get('control_profile') == 'joint_test':
            if set(values) != set(names):return False
            try:check_joint_test_target(self.platform_cfg, [values[n] for n in names])
            except ValueError:return False
        if any(n in values for n in names):
            if not all(n in values for n in names):return False
            q=np.array([values[n] for n in names]);limits=np.array(self.platform_cfg['joint_limits_rad'])
            if np.any(q<limits[:,0]) or np.any(q>limits[:,1]):return False
        elif not allow_gripper_only or set(values)!={self.platform_cfg['gripper_joint']}:return False
        gripper = self.platform_cfg['gripper_joint']
        max_width = self.platform_cfg.get('gripper_max_width_m', DEFAULT_GRIPPER_MAX_WIDTH_M)
        if gripper in values and not 0. <= values[gripper] <= max_width:
            return False
        return True

    def _setup_subscribers(self):
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import PoseStamped
        self.create_subscription(JointState, 'control/move_j', self._move_j_callback, 1)
        if not self.joint_test:
            self.create_subscription(JointState, 'control/joint_states', self._joint_states_callback, 1)
            self.create_subscription(PoseStamped, 'control/move_p', self._move_p_callback, 1)

    def _publish_pose(self):
        # The existing vendor implementation leaves frame_id empty. Capture the message before publishing.
        class FramedPublisher:
            def __init__(self, publisher, frame): self.publisher = publisher; self.frame = frame
            def publish(self, msg): msg.header.frame_id = self.frame; self.publisher.publish(msg)
        original = self.tcp_pose_pub
        self.tcp_pose_pub = FramedPublisher(original, self.platform_cfg['tcp_frame'])
        try:
            super()._publish_pose()
        finally:
            self.tcp_pose_pub = original

    def _publish_thread(self):
        while rclpy.ok() and not self.stop_feedback.is_set():
            try:
                js=self.agx_arm.get_joint_angles()
                ready = bool(self.agx_arm.is_ok() and js is not None and js.hz>0 and time.time()-js.timestamp <= self.platform_cfg['feedback_timeout_s'])
                self.control_ready = ready
                if self.joint_test and time.time() >= self.platform_cfg['test_expires_unix']:
                    was_controlling = self.control_enabled
                    self.control_enabled = False; self.test_prepared = False
                    if was_controlling:
                        self.latch.stop('temporary joint test expired')
                    # Expiry closes software command admission; it does not unload a held arm.
                if ready:
                    self._publish_joint_states(); self._publish_pose(); self._publish_leader_joint_states()
                else:
                    was_controlling=self.control_enabled
                    self.control_enabled = False
                    if was_controlling:
                        self.latch.stop('driver feedback lost during control')
                        with self.command_lock:self.agx_arm.electronic_emergency_stop()
                # No automatic re-enable on feedback recovery.
            except Exception as exc:
                self.control_ready = False; self.control_enabled = False
                self.get_logger().error(str(exc))
            self.stop_feedback.wait(1 / max(1, self.pub_rate))

    def publish_platform_state(self):
        arm = self.agx_arm.get_arm_status()
        self.enable_flag=bool(self.agx_arm.get_joint_enable_status(255))
        fault = bool(arm.msg.err_code or arm.msg.arm_status in (*range(1,11),14,15)) if arm is not None and time.time()-arm.timestamp<1 else None
        fields = dict(role='piperx_platform_control_v1', rig_fingerprint=rig_fingerprint(self.platform_cfg),
                      ready=bool(self.control_ready and self.test_prepared and (not self.joint_test or not self.enable_flag or self.test_enable_primed)), motors_enabled=bool(self.enable_flag),
                      speed_percent=self.platform_cfg['speed_percent'], fault=fault,
                      gate_open=bool(self.control_enabled), stop_latched=self.latch.read()['latched'])
        if self.joint_test:fields['hold_target_rad']=self.test_hold_target
        if self.platform_cfg.get('dynamic_test_scope'):
            fields['test_scope']={k:self.platform_cfg[k] for k in SCOPE_KEYS}
        msg = DiagnosticArray(); msg.header.stamp = self.get_clock().now().to_msg()
        status = DiagnosticStatus(); status.name = 'platform_control'; status.level = DiagnosticStatus.OK
        status.values = [KeyValue(key=k, value=json.dumps(v)) for k, v in fields.items()]
        msg.status = [status]; self.platform_pub.publish(msg)


def driver_binding(tokens):
    # An unknown or contradictory command line cannot prove arm isolation.
    namespaces = {arg.split(':=',1)[1] for arg in tokens if arg.startswith('__ns:=')}
    ports = {arg.split(':=',1)[1] for arg in tokens if arg.startswith('can_port:=')}
    bindings = {'left': ('/left', 'can1'), 'right': ('/right', 'can0')}
    if 'piperx_shell_capture.robot_control_driver' in tokens and 'driver' in tokens and any(
            Path(token).name == 'operator_panel.py' for token in tokens):
        arm = 'right'
        if '--arm' in tokens:
            if tokens.count('--arm') != 1 or tokens.index('--arm')+1 == len(tokens):
                return None
            arm = tokens[tokens.index('--arm')+1]
        if arm not in bindings:
            return None
        namespace, port = bindings[arm]
        namespaces.add(namespace)
        ports.add(port)
    for namespace, port in bindings.values():
        if namespaces == {namespace} and ports == {port}:
            return namespace, port
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__); parser.add_argument('--config')
    args, ros_args = parser.parse_known_args(argv)
    cfg = load_control_config(args.config)
    require_manual_commissioning(cfg)  # Before ROS initialization or opening CAN.
    namespace = cfg['namespace']
    can_port = cfg.get('can_port', 'can0')
    expected_serial = cfg.get('expected_usb_can_serial')
    identity = Path.home()/'agx_arm_ws/rc3_capture_config/robot_mapping.json'
    if namespace == '/right' and expected_serial is None and identity.exists():
        expected_serial = json.loads(identity.read_text())['task_arm']['usb_serial']
    if expected_serial is not None and (Path('/sys/class/net') / can_port / 'device/../serial').read_text().strip() != expected_serial:
        raise RuntimeError('task arm USB-CAN identity mismatch; control driver did not open CAN')
    if namespace == '/left':
        mapping = json.loads(identity.read_text())
        right_serial = (Path('/sys/class/net/can0/device/../serial')).read_text().strip()
        if (right_serial != mapping['task_arm']['usb_serial'] or expected_serial == right_serial or
                expected_serial not in {arm['usb_serial'] for arm in mapping['standby_arms']}):
            raise RuntimeError('left USB-CAN assignment is not verified independently of the right arm')
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        if int(path.parts[2])==os.getpid():continue
        try:tokens=path.read_bytes().decode().split('\0')
        except (OSError,UnicodeError):continue
        if any(x in tokens for x in ('record','record-plan')) and any('piperx_shell_capture' in x for x in tokens):
            raise RuntimeError('recording active; control driver not started')
        if ('piperx_shell_capture.robot_control_driver' in tokens or
            any(Path(t).name in ('read_only_feedback.py','agx_arm_ctrl_single_node','agx_arm_ctrl_single_node.py') for t in tokens if t)):
            binding = driver_binding(tokens)
            if binding is None or namespace == binding[0] or can_port == binding[1]:
                raise RuntimeError('a conflicting feedback/control driver is active')
    rclpy.init(args=['piperx_platform_control_driver',*ros_args]); node = None; executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = PlatformControlDriver(cfg); executor.add_node(node); executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.control_enabled = False
            node.stop_feedback.set(); node.publisher_thread.join(timeout=2)
            node.agx_arm.disconnect(); node.destroy_node()
        executor.shutdown(timeout_sec=2); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
