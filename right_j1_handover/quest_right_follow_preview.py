"""Preview continuous Quest right-arm targets using real joint feedback as the starting pose.

This program only subscribes to ROS topics. It creates no motion publisher or service client.
"""

import argparse
import json
import math
import os
import time

import numpy as np
from scipy.spatial.transform import Rotation

from touchgen_quest3_sim.kinematics import Arm, CLIENT_BUILD, Simulator, filtered_target


PERIOD = .05
INPUT_TIMEOUT = .20
JOINT_SPEED = math.radians(1.)
JOINT_WINDOW = math.radians(3.)
WRIST_ZERO_MARGIN = math.radians(1.)
WRIST_CROSS_MARGIN = math.radians(.32)
WRIST_CROSS_TARGET = math.radians(.42)
# Routine targets need room for 0.12° tracking error above the feedback guard.
WRIST_APPROACH_FLOOR = math.radians(.46)
WRIST_CROSS_START = math.radians(.60)
JOINT_BRAKING_MARGIN = math.radians(.12)
TRANSLATION_WINDOW_M = .015
ORIENTATION_WINDOW_RAD = math.radians(3.)


class LocalMotionLimit(ValueError):
    """A proposed motion would leave the local trial envelope."""


class WristZeroRegion(ValueError):
    """A wrist target or feedback value entered the guarded zero region."""


class WristCrossing(Exception):
    def __init__(self, axis, target):
        self.axis = axis
        self.target = target


def bound_vector(vector, limit):
    length = np.linalg.norm(vector)
    return vector * (limit / length) if length > limit else vector


def cartesian_limit_face(position, box):
    low, high = box
    excess = np.maximum(low - position, position - high)
    axis = int(np.argmax(excess))
    if excess[axis] <= 0.:
        return None
    sign = '+' if position[axis] > high[axis] else '-'
    return 'XYZ'[axis] + sign


def bound_feedback_step(start, candidate, measured, lead):
    error = start - measured
    if np.max(np.abs(error)) > lead + 1e-9:
        raise ValueError('连续跟随的上一目标超出关节跟踪范围')
    delta = candidate - start
    room = np.where(delta > 0., lead-error, -lead-error)
    ratios = np.ones(6)
    np.divide(room, delta, out=ratios, where=delta != 0.)
    scale = float(np.clip(np.min(ratios), 0., 1.))
    return start + scale*delta, scale < 1.


class RightFollowPreview:
    def __init__(self, start, limits, arm=None, joint_speed=JOINT_SPEED, joint_accel=None,
                 joint_window=JOINT_WINDOW, translation_window=TRANSLATION_WINDOW_M,
                 saturate_target=False, cartesian_box=None, translation_only=False, wrist_crossing=False,
                 *, translation_scale=.5, rotation_scale=.7, filter_retention_at_30hz=.65, side='right'):
        self.arm = arm or Arm()
        self.sim = Simulator(self.arm, translation_scale=translation_scale, rotation_scale=rotation_scale,
                             calibration_side=side)
        self.right = self.sim.hands['right']
        self.hand = self.sim.hands[side]
        self.start = np.asarray(start, dtype=float)
        self.q = self.start.copy()
        self.limits = np.asarray(limits)
        self.origin, _ = self.arm.fk(self.start)
        self.filtered = self.origin.copy()
        self.hand['q'] = self.q
        self.joint_speed = joint_speed
        self.joint_accel = joint_accel
        self.joint_window = joint_window
        self.translation_window = translation_window
        self.saturate_target = saturate_target
        self.cartesian_box = cartesian_box
        self.translation_only = translation_only
        self.wrist_crossing = wrist_crossing
        self.filter_retention_at_30hz = filter_retention_at_30hz
        if wrist_crossing and (cartesian_box is None or not saturate_target or translation_only):
            raise ValueError('腕轴过零需要已确认的末端工作区和完整位姿遥操')
        self.wrist_sides = np.sign(self.start[4:6])
        self.wrist_margin = WRIST_CROSS_MARGIN if wrist_crossing else WRIST_ZERO_MARGIN
        self.coordinated_steps = cartesian_box is not None or translation_only
        self.minimum = self.limits[:, 0].copy()
        self.maximum = self.limits[:, 1].copy()
        if wrist_crossing:
            self.minimum += JOINT_BRAKING_MARGIN
            self.maximum -= JOINT_BRAKING_MARGIN
        if joint_window is not None:
            self.minimum = np.maximum(self.minimum, self.start - joint_window)
            self.maximum = np.minimum(self.maximum, self.start + joint_window)
        self.base_minimum = self.minimum.copy()
        self.base_maximum = self.maximum.copy()
        self.apply_wrist_limits()
        self.velocity = np.zeros(6)
        self.limiting_joint = None
        self.limiting_face = None
        self.lead_limited = False
        self.ik_limited = False
        self.active = False
        self.validate(self.q)

    def apply_wrist_limits(self):
        self.minimum[:] = self.base_minimum
        self.maximum[:] = self.base_maximum
        if self.saturate_target:
            bound = WRIST_APPROACH_FLOOR if self.wrist_crossing else WRIST_ZERO_MARGIN + math.radians(.10)
            for axis, side in enumerate(self.wrist_sides, start=4):
                if side > 0.:
                    self.minimum[axis] = max(self.minimum[axis], bound)
                else:
                    self.maximum[axis] = min(self.maximum[axis], -bound)

    def validate(self, q, *, crossing_axis=None, measured=False):
        if not np.isfinite(q).all():
            raise ValueError('关节角度包含无效数值')
        outside = np.flatnonzero((q < self.limits[:, 0]) | (q > self.limits[:, 1]))
        if outside.size:
            axis = outside[0]
            source = '实测' if measured else '目标'
            low, high = np.degrees(self.limits[axis])
            raise ValueError(f'J{axis+1} {source} {math.degrees(q[axis]):+.3f}° 超出限位 [{low:.2f}°, {high:.2f}°]')
        for axis, side in enumerate(self.wrist_sides, start=4):
            if axis != crossing_axis and q[axis] * side <= self.wrist_margin:
                source = '实测' if measured else '目标'
                raise WristZeroRegion(f'J{axis+1} {source} {math.degrees(q[axis]):+.3f}° 进入过零保护区')
        if self.joint_window is not None and np.any(np.abs(q-self.start) > self.joint_window + 1e-12):
            raise LocalMotionLimit('preview target exceeds the local joint window')

    def crossing_request(self, solution, measured_joints=None):
        if not self.wrist_crossing:
            return None
        axes = [axis for axis, side in enumerate(self.wrist_sides, start=4)
                if solution[axis] * side <= -WRIST_CROSS_TARGET]
        if len(axes) == 1 and abs(self.q[axes[0]]) <= WRIST_CROSS_START:
            axis = axes[0]
            if measured_joints is not None and abs(measured_joints[axis]) > WRIST_CROSS_START:
                return None
            if np.max(np.abs(self.velocity)) <= math.radians(.8):
                return WristCrossing(axis, -self.wrist_sides[axis-4] * WRIST_CROSS_TARGET)
        return None

    def crossing_target(self, measured, request):
        axis = request.axis
        current = np.asarray(measured, dtype=float)
        self.validate(current)
        if (not self.wrist_crossing or axis not in (4, 5) or abs(request.target) != WRIST_CROSS_TARGET or
                abs(current[axis]) > WRIST_CROSS_START or
                current[axis] * request.target >= 0.):
            raise LocalMotionLimit('腕轴实测位置超出单次过零范围')
        goal = current.copy()
        goal[axis] = request.target
        origin = self.arm.fk(current)[0]
        low, high = self.cartesian_box
        for fraction in np.linspace(0., 1., 9):
            q = current + fraction * (goal-current)
            self.validate(q, crossing_axis=axis)
            pose = self.arm.fk(q)[0]
            if (np.any(pose[:3,3] < low) or np.any(pose[:3,3] > high) or
                    np.linalg.norm(pose[:3,3]-origin[:3,3]) > .003 or
                    Rotation.from_matrix(pose[:3,:3] @ origin[:3,:3].T).magnitude() > math.radians(1.1)):
                raise LocalMotionLimit('腕轴过零路径超出允许的末端范围')
        return goal

    def finish_crossing(self, q, request):
        q = np.asarray(q, dtype=float)
        self.validate(q, crossing_axis=request.axis)
        if q[request.axis] * np.sign(request.target) <= WRIST_CROSS_MARGIN:
            raise LocalMotionLimit('腕轴新鲜回读尚未确认过零')
        self.wrist_sides[request.axis-4] = np.sign(request.target)
        self.apply_wrist_limits()
        self.q[:] = q
        self.filtered = self.arm.fk(q)[0]
        self.velocity.fill(0.)

    def coordinated_target(self, current, turn_limit_deg):
        target = self.filtered.copy()
        target[:3, 3] = current[:3, 3] + bound_vector(target[:3, 3] - current[:3, 3], .003)
        turn = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()
        target[:3, :3] = Rotation.from_rotvec(bound_vector(turn, math.radians(turn_limit_deg))).as_matrix() @ current[:3, :3]
        return target

    def bound_solution(self, solution):
        if not np.isfinite(solution).all():
            raise ValueError('non-finite IK solution')
        # A stroke can start between the routine target limit and the hard limit.
        # From this position the first step may hold or head back into range.
        low = np.minimum(self.minimum, self.q)
        high = np.maximum(self.maximum, self.q)
        delta = solution - self.q
        ratio = np.ones(6)
        np.divide(high-self.q, delta, out=ratio, where=delta>0.)
        np.divide(low-self.q, delta, out=ratio, where=delta<0.)
        scale = max(0., min(1., np.min(ratio)))
        return np.clip(self.q + scale * delta, low, high)

    def hold(self, invalidate=False):
        self.active = False
        self.limiting_joint = None
        self.limiting_face = None
        self.sim.hold(self.hand, invalidate=invalidate)
        self.filtered = self.arm.fk(self.q)[0]
        self.velocity.fill(0.)

    def anchor_at_measurement(self, q):
        q = np.asarray(q, dtype=float)
        self.validate(q)
        self.q[:] = q
        self.filtered = self.arm.fk(q)[0]
        self.velocity.fill(0.)
        hand_anchor, _ = self.hand['anchor']
        self.hand['anchor'] = (hand_anchor, self.filtered.copy())
        self.hand['desired'] = self.filtered.copy()

    def ingest(self, packet, now):
        view = packet.get('presentation') or {}
        if (packet.get('source') != 'quest_webxr' or packet.get('client_build') != CLIENT_BUILD or
                packet.get('visibility') != 'visible' or view.get('mode') != 'immersive-ar' or
                view.get('draw_simulation') is not False or view.get('context_alpha') is not True or
                view.get('environment_blend_mode') not in ('alpha-blend', 'additive')):
            self.hold(invalidate=True)
            return
        if self.sim.last_rx is not None and now-self.sim.last_rx > INPUT_TIMEOUT:
            self.hold(invalidate=True)
        reference = (self.sim.session_id, self.sim.reference_id)
        self.sim.ingest(packet, now=now)
        if reference != (self.sim.session_id, self.sim.reference_id):
            self.hold(invalidate=True)

    def step(self, now, dt=PERIOD, *, elapsed_dt=None, measured_joints=None, lead=None):
        self.limiting_joint = None
        self.limiting_face = None
        self.lead_limited = False
        self.ik_limited = False
        hand = self.hand
        if (not hand['valid'] or hand['last_rx'] is None or now-hand['last_rx'] > INPUT_TIMEOUT):
            self.hold(invalidate=True)
            return self.q.copy()
        if not hand['grip'] or not self.sim.calibration['calibrated']:
            self.hold(invalidate=hand['grip'])
            return self.q.copy()
        command_dt = min(PERIOD, max(0., dt))
        dt = command_dt if elapsed_dt is None else min(PERIOD, max(command_dt, elapsed_dt))
        current = self.arm.fk(self.q)[0] if self.coordinated_steps else None
        step_box = self.cartesian_box
        desired = hand['desired'].copy()
        if step_box is not None:
            if self.wrist_crossing:
                # A current pose in the stopping margin can hold or retreat.
                # The step may never push it farther out on any such face.
                low, high = step_box
                position = current[:3, 3]
                step_box = np.minimum(low, position), np.maximum(high, position)
                self.limiting_face = cartesian_limit_face(desired[:3, 3], step_box)
            desired[:3, 3] = np.clip(desired[:3, 3], *step_box)
        else:
            desired[:3, 3] = self.origin[:3, 3] + bound_vector(
                desired[:3, 3] - self.origin[:3, 3], self.translation_window)
        r0 = self.origin[:3, :3]
        if self.translation_only:
            desired[:3, :3] = r0
        elif self.cartesian_box is None:
            offset = Rotation.from_matrix(desired[:3, :3] @ r0.T).as_rotvec()
            desired[:3, :3] = Rotation.from_rotvec(bound_vector(offset, ORIENTATION_WINDOW_RAD)).as_matrix() @ r0
        self.filtered = filtered_target(self.filtered, desired, dt,
                                        retention_at_30hz=self.filter_retention_at_30hz)
        target = self.filtered
        if self.coordinated_steps:
            # Small numerical increments keep the IK branch and joint interpolation continuous.
            target = self.coordinated_target(current, 1.)
            if self.wrist_crossing and np.min(np.abs(self.q[4:6])) <= WRIST_CROSS_START:
                intent = self.arm.solve(self.coordinated_target(current, 3.), self.q)
                request = self.crossing_request(intent, measured_joints)
                if request is not None:
                    raise request
        solution = self.arm.solve(target, self.q)
        if self.wrist_crossing:
            # Keep an outward request on a braking boundary from shrinking
            # the coordinated step of every other joint to zero.
            low = np.minimum(self.minimum + JOINT_BRAKING_MARGIN, self.q)
            high = np.maximum(self.maximum - JOINT_BRAKING_MARGIN, self.q)
            excess = np.maximum(low - solution, solution - high)
            if np.max(excess) > 1e-9:
                self.limiting_joint = int(np.argmax(excess)) + 1
                solution = self.arm.solve(target, self.q, limits=np.column_stack((low, high)))
        if self.translation_only and self.cartesian_box is not None:
            fixed = np.zeros(6, dtype=bool)
            margin = math.radians(.12)
            lower_wrist = (self.q[4:] <= self.minimum[4:] + margin) & (solution[4:] < self.q[4:])
            upper_wrist = (self.q[4:] >= self.maximum[4:] - margin) & (solution[4:] > self.q[4:])
            fixed[4:] = lower_wrist | upper_wrist
            if np.any(fixed):
                if np.any(np.abs(self.velocity[fixed]) > 1e-10):
                    raise LocalMotionLimit('near-zero wrist is still moving; await measured hold')
                limits = np.column_stack((self.minimum, self.maximum))
                limits[fixed] = self.q[fixed][:, None]
                solution = self.arm.solve(target, self.q, limits=limits)
                solved = self.arm.fk(solution)[0]
                orientation_error = Rotation.from_matrix(solved[:3, :3] @ target[:3, :3].T).magnitude()
                if (np.linalg.norm(solved[:3, 3] - target[:3, 3]) > .001 or
                        orientation_error > math.radians(.5)):
                    raise LocalMotionLimit('requested translation cannot hold the near-zero wrist and tool orientation')
        if self.saturate_target:
            solution = self.bound_solution(solution)
        if self.wrist_crossing:
            reached = self.arm.fk(solution)[0]
            position_error = np.linalg.norm(reached[:3,3]-target[:3,3])
            rotation_error = Rotation.from_matrix(target[:3,:3] @ reached[:3,:3].T).magnitude()
            self.ik_limited = position_error > .0015 or rotation_error > math.radians(.75)
        self.validate(solution)
        delta = solution - self.q
        if self.joint_accel is None:
            candidate = self.q + np.clip(delta, -self.joint_speed*dt, self.joint_speed*dt)
        else:
            # Bound the step velocity and its change, slowing as the target approaches.
            margin = JOINT_BRAKING_MARGIN if self.saturate_target else 0.
            room = np.where(delta >= 0., self.maximum-self.q, self.q-self.minimum)
            braking_distance = np.minimum(np.abs(delta), np.maximum(0., room - margin))
            speed = np.minimum(self.joint_speed, np.sqrt(2. * self.joint_accel * braking_distance))
            if self.coordinated_steps:
                magnitude = np.abs(delta)
                ratio = np.full(6, np.inf)
                np.divide(speed, magnitude, out=ratio, where=magnitude > 1e-12)
                requested = delta * min(1./max(dt, 1e-12), np.min(ratio))
                change = requested - self.velocity
                peak_change = np.max(np.abs(change))
                if peak_change > self.joint_accel*dt:
                    change *= self.joint_accel*dt/peak_change
            else:
                change = np.clip(np.sign(delta)*speed - self.velocity, -self.joint_accel*dt, self.joint_accel*dt)
            self.velocity += change
            candidate = self.q + self.velocity*dt
        if self.wrist_crossing:
            # The acceleration-limited step can still overshoot a bounded IK solution.
            candidate = self.bound_solution(candidate)
        if elapsed_dt is not None:
            # Use elapsed time for acceleration, while keeping the increment
            # of each published target inside the driver's nominal tick budget.
            step = candidate - self.q
            peak_step = np.max(np.abs(step))
            command_budget = self.joint_speed * command_dt
            if peak_step > command_budget:
                candidate = self.q + step * (command_budget / peak_step)
        if lead is not None:
            candidate, self.lead_limited = bound_feedback_step(self.q, candidate, measured_joints, lead)
        pose = self.arm.fk(candidate)[0]
        if step_box is not None:
            face = cartesian_limit_face(pose[:3, 3], step_box)
            if face and not self.wrist_crossing:
                raise LocalMotionLimit(f'末端目标触及 {face} 工作区边界')
            if face:
                self.limiting_face = face
                # The Cartesian check is on the final joint step, including
                # residual velocity and any rotation/translation coupling.
                delta = candidate - self.q
                lower, upper = 0., 1.
                candidate, pose = self.q, current
                for _ in range(10):
                    fraction = (lower + upper) / 2.
                    probe = self.q + fraction * delta
                    probe_pose = self.arm.fk(probe)[0]
                    if cartesian_limit_face(probe_pose[:3, 3], step_box):
                        upper = fraction
                    else:
                        lower = fraction
                        candidate, pose = probe, probe_pose
        else:
            if np.linalg.norm(pose[:3, 3] - self.origin[:3, 3]) > self.translation_window + .0005:
                raise LocalMotionLimit('planned TCP leaves the Cartesian trial window')
        if dt > 0. and self.joint_accel is not None and (self.wrist_crossing or elapsed_dt is not None):
            self.velocity[:] = (candidate - self.q) / dt
        self.validate(candidate)
        if (self.cartesian_box is None and
                Rotation.from_matrix(pose[:3, :3] @ r0.T).magnitude() > ORIENTATION_WINDOW_RAD + math.radians(.1)):
            raise LocalMotionLimit('planned TCP rotation exceeds the trial limit')
        self.q[:] = candidate
        self.active = True
        return self.q.copy()


def main():
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from operator_panel import control, load_config

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=90.)
    args = parser.parse_args()
    if not 1. <= args.seconds <= 180.:
        parser.error('--seconds must be between 1 and 180')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        parser.error('set ROS_LOCALHOST_ONLY=1')
    cfg = load_config(integrated=True)
    contexts, nodes, executors = [], [], []
    for domain, name in ((0, 'quest_follow_arm_feedback'), (87, 'quest_follow_right_input')):
        context = Context()
        rclpy.init(context=context, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node(name, context=context, start_parameter_services=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        contexts.append(context)
        nodes.append(node)
        executors.append(executor)
    actual = None
    latest_input = None

    def on_joint(msg):
        nonlocal actual
        positions = dict(zip(msg.name, msg.position))
        if all(name in positions for name in cfg['joint_names']):
            q = control.finite_vector([positions[name] for name in cfg['joint_names']], 6, 'measured joints')
            stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
            if stamp:
                actual = (time.monotonic(), stamp, q)

    def on_input(msg):
        nonlocal latest_input
        latest_input = (time.monotonic(), msg.data)

    nodes[0].create_subscription(JointState, '/right/feedback/joint_states', on_joint, qos_profile_sensor_data)
    nodes[1].create_subscription(String, '/quest3_sim/vr/raw', on_input, qos_profile_sensor_data)
    try:
        until = time.monotonic() + 4.
        while actual is None and time.monotonic() < until:
            executors[0].spin_once(timeout_sec=.05)
        if actual is None:
            raise TimeoutError('no right-arm feedback')
        preview = RightFollowPreview(actual[2], cfg['joint_limits_rad'])
        print('READY read_only origin_deg', np.degrees(preview.q).round(3).tolist(), flush=True)
        last_input = None
        started = time.monotonic()
        last_tick = started
        deadline = started + args.seconds
        minimum = maximum = preview.q.copy()
        active_ticks = 0
        holds = 0
        actual_min = actual_max = actual[2].copy()
        blocked = []
        while time.monotonic() < deadline:
            executors[0].spin_once(timeout_sec=0.)
            executors[1].spin_once(timeout_sec=.005)
            now = time.monotonic()
            actual_min = np.minimum(actual_min, actual[2])
            actual_max = np.maximum(actual_max, actual[2])
            if latest_input is not None and latest_input is not last_input:
                last_input = latest_input
                try:
                    preview.ingest(json.loads(last_input[1]), last_input[0])
                except (ValueError, KeyError, TypeError):
                    preview.hold(invalidate=True)
            if now-last_tick >= PERIOD:
                active_before = preview.active
                try:
                    if now-actual[0] > cfg['feedback_timeout_s']:
                        preview.hold(invalidate=True)
                    else:
                        q = preview.step(now, now-last_tick)
                        minimum, maximum = np.minimum(minimum, q), np.maximum(maximum, q)
                except ValueError as exc:
                    if str(exc) not in blocked:
                        blocked.append(str(exc))
                    preview.hold(invalidate=True)
                active_ticks += int(preview.active)
                holds += int(active_before and not preview.active)
                last_tick = now
        print(json.dumps(dict(active_ticks=active_ticks, hold_transitions=holds,
                              calibrated=preview.sim.calibration['count'],
                              planned_span_deg=np.degrees(maximum-minimum).round(3).tolist(),
                              actual_span_deg=np.degrees(actual_max-actual_min).round(3).tolist(),
                              blocked=blocked, motion_commands=0)), flush=True)
    finally:
        for context, node, executor in zip(contexts, nodes, executors):
            executor.shutdown()
            node.destroy_node()
            context.try_shutdown()


if __name__ == '__main__':
    main()
