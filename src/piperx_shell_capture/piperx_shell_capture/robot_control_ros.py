"""ROS control client. No CAN access, driver startup or automatic motor enable."""
import json
import threading
import time

import numpy as np

from .pea import advance_pose, pose_delta
from .robot_control import (arm_stop_latch, execute_joint_plan, manual_motion_lock,
    measured_snapshot, require_manual_commissioning, rig_fingerprint, check_joint_test_feedback,
    sync_guided_scope,check_manufacturer_position)


class ROSControlBridge:
    def __init__(self, store, cfg, latch=None):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import PoseStamped
        from diagnostic_msgs.msg import DiagnosticArray
        from std_srvs.srv import Trigger, SetBool, Empty
        self.rclpy = rclpy; self.store = store; self.cfg = cfg; self.latch = latch or arm_stop_latch(cfg)
        self.owns_context = not rclpy.ok()
        if self.owns_context:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.namespace = cfg.get('namespace', '/right')
        name = 'piperx_platform_left_control_client' if self.namespace == '/left' else 'piperx_platform_control_client'
        self.node = rclpy.create_node(name)
        self.joint_type = JointState; self.pose_type = PoseStamped
        self.subs = []
        for key, topic, kind in [('joints', self.namespace + '/feedback/joint_states', JointState),
                                 ('tcp', self.namespace + '/feedback/tcp_pose', PoseStamped),
                                 ('control_status', self.namespace + '/feedback/platform_control_state', DiagnosticArray)]:
            self.subs.append(self.node.create_subscription(kind, topic, lambda m, k=key: store.receive(k, m), qos_profile_sensor_data))
        self.clients = {}
        for key, kind, topic in [('estop', Trigger, self.namespace + '/platform/emergency_stop'),
                                  ('reset', Trigger, self.namespace + '/platform/reset_stop'),
                                  ('hold', Trigger, self.namespace + '/platform/hold'),
                                  ('enable', SetBool, self.namespace + '/enable_agx_arm'),
                                  ('gate', SetBool, self.namespace + '/control_enable'),
                                  ('legacy_hold', Empty, self.namespace + '/emergency_stop')]:
            self.clients[key] = (self.node.create_client(kind, topic), kind)
        if cfg.get('operator_joint_jog') is True:
            self.clients['return_can'] = (self.node.create_client(Trigger, self.namespace + '/platform/return_can'), Trigger)
        if cfg.get('integrated_control') is True:
            self.clients['return_gate'] = (self.node.create_client(SetBool, self.namespace + '/platform/return_gate'), SetBool)
            from rcl_interfaces.srv import SetParametersAtomically
            self.clients['open_joint_motion'] = (self.node.create_client(
                SetParametersAtomically, self.namespace + '/platform/open_joint_motion'), SetParametersAtomically)
        self.executor = SingleThreadedExecutor(); self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True); self.thread.start()
        self.publisher = None; self.generation = None; self.motion_open = False

    def available(self):
        return {k: client.service_is_ready() for k, (client, _) in self.clients.items()}

    def _request(self, key, request, timeout):
        client, _ = self.clients[key]
        if not client.service_is_ready():
            raise ValueError('控制服务不可用：' + key)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(.01)
        if not future.done():
            future.cancel()
            raise TimeoutError('控制服务未响应：' + key)
        result = future.result()
        if result is None:
            raise ValueError('控制服务没有返回结果：' + key)
        return result

    def call(self, key, data=None, timeout=2):
        _, kind = self.clients[key]
        request = kind.Request()
        if data is not None:
            request.data = bool(data)
        result = self._request(key, request, timeout)
        if hasattr(result, 'success') and not result.success:
            raise ValueError(result.message)
        return getattr(result, 'message', 'request completed')

    def open_planned_joint(self, peak_speed_rad_s, return_pose):
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        _, kind = self.clients['open_joint_motion']
        request = kind.Request(parameters=[
            Parameter(name='peak_speed_rad_s', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(peak_speed_rad_s))),
            Parameter(name='return_pose', value=ParameterValue(
                type=ParameterType.PARAMETER_BOOL, bool_value=return_pose)),
        ])
        result = self._request('open_joint_motion', request, 2).result
        if not result.successful:
            raise ValueError(result.reason)
        return result.reason

    def driver_state(self):
        item = self.store.snapshot().get('control_status', {})
        if not item.get('fresh') or item.get('age', 10) > .5:
            raise ValueError('尚无平台控制驱动的新鲜状态；只读反馈驱动不能执行移动')
        fields = {v.key: v.value for s in item['msg'].status for v in s.values}
        fields = {k: json.loads(v) for k, v in fields.items()}
        if fields.get('role') != 'piperx_platform_control_v1' or fields.get('rig_fingerprint') != rig_fingerprint(self.cfg):
            raise ValueError('控制驱动的机器人/工具配置与平台不匹配')
        if self.cfg.get('dynamic_test_scope'):
            sync_guided_scope(self.cfg,fields.get('test_scope'))
        return fields

    def assert_driver(self, need_enabled=True, allow_recovery=False):
        require_manual_commissioning(self.cfg)
        self.latch.check(self.generation)
        state = self.driver_state()
        if not state.get('ready') or state.get('fault') is not False or state.get('speed_percent') != self.cfg['speed_percent']:
            raise ValueError('驱动未就绪、有故障或低速设置未确认')
        if need_enabled and not state.get('motors_enabled'):
            raise ValueError('电机尚未使能')
        sample = measured_snapshot(self.store, self.cfg)
        if allow_recovery and self.cfg.get('dynamic_test_scope') and not state.get('motors_enabled'):
            check_manufacturer_position(self.cfg,sample['joints_rad'])
            return sample
        check_joint_test_feedback(self.cfg,sample['joints_rad'])
        if self.cfg.get('operator_joint_jog') is True:
            check_manufacturer_position(self.cfg, sample['joints_rad'])
            return sample
        p = np.asarray(sample['tcp_xyz_xyzw'][:3])
        if np.any(p < self.cfg['workspace_min_m']) or np.any(p > self.cfg['workspace_max_m']):
            raise ValueError('实测末端超出已验收工作范围')
        return sample

    def emergency_stop(self):
        self.latch.stop()
        # Submit gate closure and electronic stop without a motion/data lock.
        gate_error = None
        client, kind = self.clients['gate']
        if client.service_is_ready():
            request = kind.Request(); request.data = False; client.call_async(request)
        if self.clients['estop'][0].service_is_ready():
            return self.call('estop')
        if self.clients['legacy_hold'][0].service_is_ready():
            self.call('legacy_hold')
            return '已发送保持位置请求；电子停止服务不可用，请用实体急停确认停止'
        return '软件停止已锁定，但机械臂停止服务不可用；请使用实体急停'

    def reset_stop(self):
        require_manual_commissioning(self.cfg)
        measured_snapshot(self.store, self.cfg, require_stationary=True)
        self.driver_state();previous=self.cfg.get('test_scope_generation',0)
        result=self.call('reset')
        if self.cfg.get('dynamic_test_scope'):self.wait_scope(previous)
        return result

    def set_enabled(self, value):
        self.generation = None
        self.assert_driver(need_enabled=False,allow_recovery=True)
        self.call('gate', False)
        already_enabled=bool(self.driver_state().get('motors_enabled')) if value and self.cfg.get('dynamic_test_scope') else False
        previous=self.cfg.get('test_scope_generation',0)
        result=self.call('enable', value, timeout=7)
        if value and self.cfg.get('dynamic_test_scope') and not already_enabled:self.wait_scope(previous,enabled=True)
        return result

    def wait_scope(self,previous,enabled=False):
        end=time.monotonic()+2
        while time.monotonic()<end:
            try:
                state=self.driver_state()
                if (self.cfg.get('test_scope_generation',0)>previous and not state.get('stop_latched') and
                        state.get('fault') is False and (not enabled or state.get('motors_enabled'))):return
            except ValueError:pass
            time.sleep(.03)
        raise ValueError('操作已回执，但新的测试窗口/状态尚未确认；请先保持支撑')

    def sample(self):
        return self.assert_driver()

    def wait_until(self, deadline, cancelled):
        while time.monotonic() < deadline:
            if cancelled():
                raise InterruptedError('已松开移动按钮')
            self.latch.check(self.generation)
            time.sleep(min(.01, max(0, deadline - time.monotonic())))

    def command_joints(self, q):
        self.assert_driver()
        msg = self.joint_type(); msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = self.cfg['joint_names']; msg.position = list(map(float, q))
        self.publisher.publish(msg)

    def normal_stop(self):
        # Hold measured current joints, never move to zero or disable motors.
        try:
            if not self.latch.read()['latched']:
                return self.call('hold')
            return '软件停止保持锁定'
        finally:
            if self.clients['gate'][0].service_is_ready():
                self.call('gate', False)

    def _open(self, kind, peak_speed_rad_s=None):
        self.generation = self.latch.check()
        self.assert_driver()
        measured_snapshot(self.store, self.cfg, require_stationary=True)
        for topic in ('joint_states', 'move_j', 'move_js', 'move_p', 'move_l', 'move_c', 'move_mit', 'move_cpv'):
            if self.node.count_publishers(self.namespace + '/control/' + topic):
                raise ValueError('检测到其他机械臂发令进程，手动控制未接管')
        joint_motion = kind in ('joint', 'joint_return')
        topic = self.namespace + '/control/move_j' if joint_motion else self.namespace + '/control/move_p'
        if self.node.count_subscribers(topic) != 1:
            raise ValueError('需要唯一且已验收的控制驱动')
        self.publisher = self.node.create_publisher(self.joint_type if joint_motion else self.pose_type, topic, 1)
        self.motion_open = True
        if self.cfg.get('integrated_control') is True and joint_motion and peak_speed_rad_s is not None:
            self.open_planned_joint(peak_speed_rad_s, kind == 'joint_return')
        else:
            self.call('return_gate' if kind == 'joint_return' else 'gate', True)

    def _close_motion(self):
        try:
            if self.motion_open:
                self.normal_stop()
        finally:
            if self.publisher:
                self.node.destroy_publisher(self.publisher); self.publisher = None
            self.generation = None
            self.motion_open = False

    def run_joint(self, plan, cancelled):
        with manual_motion_lock(self.cfg):
            try:
                is_return = self.cfg.get('integrated_control') is True and plan.get('operator_return') is True
                self._open('joint_return' if is_return else 'joint', plan['max_speed_rad_s'])
                return execute_joint_plan(self, self.cfg, plan, self.latch, cancelled)
            finally:
                self._close_motion()

    def run_cartesian(self, axis, sign, cancelled):
        if self.cfg.get('control_profile') == 'joint_test' or self.cfg.get('operator_joint_jog') is True:
            raise ValueError('当前点动配置只开放关节控制')
        with manual_motion_lock(self.cfg):
            try:
                self._open('pose'); start = self.sample()
                delta = np.zeros(6); delta[axis] = sign * (self.cfg['cartesian_step_m'] if axis < 3 else self.cfg['rotation_step_rad'])
                target = advance_pose(start['tcp_xyz_xyzw'], delta)
                if np.any(target[:3] < self.cfg['workspace_min_m']) or np.any(target[:3] > self.cfg['workspace_max_m']):
                    raise ValueError('点动目标超出工作范围')
                self.latch.check(self.generation)
                if cancelled():
                    raise InterruptedError('已松开移动按钮')
                msg = self.pose_type(); msg.header.stamp = self.node.get_clock().now().to_msg(); msg.header.frame_id = self.cfg['tcp_frame']
                msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, target[:3])
                (msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w) = map(float, target[3:])
                self.publisher.publish(msg)
                end = time.monotonic() + 3; previous_stamp = None; stable = 0
                while time.monotonic() < end:
                    self.wait_until(time.monotonic() + 1 / self.cfg['hz'], cancelled)
                    sample = self.sample(); error = pose_delta(target, sample['tcp_xyz_xyzw'])
                    reached = np.linalg.norm(error[:3]) < .0005 and np.linalg.norm(error[3:]) < .003
                    stamp = sample['tcp_source_timestamp_ns']
                    if stamp != previous_stamp:
                        stable = stable + 1 if reached else 0; previous_stamp = stamp
                    if stable >= 3:
                        return dict(reached=True, gripper_commanded=False)
                raise ValueError('点动目标未通过实测反馈确认')
            finally:
                self._close_motion()

    def close(self):
        self.executor.shutdown(timeout_sec=2); self.thread.join(timeout=3)
        self.node.destroy_node()
        if self.owns_context:
            self.rclpy.try_shutdown()
