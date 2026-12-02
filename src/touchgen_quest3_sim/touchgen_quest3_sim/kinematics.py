import copy
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation as R

DOMAIN = '87'
NAMESPACE = 'quest3_sim'
CLIENT_BUILD = 'passthrough_v3'
C = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
HOME = np.array([0., .7, -1.3, 0., .6, 0.])
BASES = {'left': np.array([0., .36, 0.]), 'right': np.array([0., -.36, 0.])}


def source_model():
    from ament_index_python.packages import get_package_share_directory
    import xacro
    path = Path(get_package_share_directory('agx_arm_description')) / 'agx_arm_urdf/piper_x/urdf/piper_x_with_gripper_description.xacro'
    return ET.fromstring(xacro.process_file(str(path)).toxml())


def dual_description():
    model = source_model()
    robot = ET.Element('robot', name='quest3_virtual_dual_piperx')
    ET.SubElement(robot, 'link', name='world')
    for side, base in BASES.items():
        for element in model:
            if element.tag == 'link' and element.get('name') == 'world':
                continue
            element = copy.deepcopy(element)
            for item in element.iter():
                for attr in ('name', 'link', 'joint'):
                    if attr in item.attrib and item.get(attr) != 'world':
                        item.set(attr, side + '_' + item.get(attr))
            if element.tag == 'joint' and element.find('parent').get('link') == 'world':
                origin = element.find('origin')
                origin.set('xyz', ' '.join(map(str, base)))
                origin.set('rpy', '0 0 0')
            robot.append(element)
    return ET.tostring(robot, encoding='unicode')


class Arm:
    def __init__(self, model=None):
        model = source_model() if model is None else model
        self.joints = [model.find("joint[@name='joint%d']" % i) for i in range(1, 7)]
        self.origins, self.axes, limits = [], [], []
        for joint in self.joints:
            origin = joint.find('origin')
            transform = np.eye(4)
            transform[:3, :3] = R.from_euler('xyz', list(map(float, origin.get('rpy', '0 0 0').split()))).as_matrix()
            transform[:3, 3] = list(map(float, origin.get('xyz', '0 0 0').split()))
            self.origins.append(transform)
            self.axes.append(np.array(list(map(float, joint.find('axis').get('xyz').split()))))
            limits.append([float(joint.find('limit').get(k)) for k in ('lower', 'upper')])
        self.limits = np.array(limits)

    def fk(self, q, jacobian=False):
        transform = np.eye(4)
        centers, axes, points = [], [], [np.zeros(3)]
        for angle, origin, axis in zip(q, self.origins, self.axes):
            transform = transform @ origin
            centers.append(transform[:3, 3].copy())
            axes.append(transform[:3, :3] @ axis)
            rotation = np.eye(4)
            rotation[:3, :3] = R.from_rotvec(axis * angle).as_matrix()
            transform = transform @ rotation
            points.append(transform[:3, 3].copy())
        if not jacobian:
            return transform, points
        position = transform[:3, 3]
        j = np.array([np.r_[np.cross(axis, position - center), axis] for center, axis in zip(centers, axes)]).T
        return transform, points, j

    def solve(self, target, seed, iterations=14, limits=None):
        q = np.asarray(seed, dtype=float).copy()
        bounds = self.limits if limits is None else np.asarray(limits)
        moving = bounds[:, 0] < bounds[:, 1]
        for _ in range(iterations):
            current, _, jacobian = self.fk(q, True)
            error = np.r_[target[:3, 3] - current[:3, 3],
                          .25 * R.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()]
            if np.linalg.norm(error) < .0004:
                break
            jacobian[3:] *= .25
            jacobian = jacobian[:, moving]
            delta = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + .0004 * np.eye(6), error)
            q[moving] += np.clip(delta, -.12, .12)
            q = np.clip(q, bounds[:, 0], bounds[:, 1])
        return q


def converted_pose(data):
    position = np.asarray(data['position'], dtype=float)
    quaternion = np.asarray(data['quaternion'], dtype=float)
    if position.shape != (3,) or quaternion.shape != (4,) or not np.isfinite(np.r_[position, quaternion]).all():
        raise ValueError('invalid pose')
    if np.linalg.norm(position) > 30 or not .5 < np.linalg.norm(quaternion) < 1.5:
        raise ValueError('invalid pose range')
    transform = np.eye(4)
    transform[:3, 3] = C @ position
    transform[:3, :3] = C @ R.from_quat(quaternion).as_matrix() @ C.T
    return transform


def filtered_target(current, desired, dt, *, retention_at_30hz=.65):
    """Deadband + time-normalized low-pass + Cartesian speed limits, on SE(3)."""
    dt = float(np.clip(dt, 0., .1))
    alpha = 1. - retention_at_30hz ** (30. * dt)
    result = current.copy()
    translation = desired[:3, 3] - current[:3, 3]
    rotation = R.from_matrix(desired[:3, :3] @ current[:3, :3].T).as_rotvec()
    for vector, deadband, max_speed in ((translation, .002, .18), (rotation, np.deg2rad(1.), 1.2)):
        norm = np.linalg.norm(vector)
        vector *= 0. if norm < deadband else min(alpha, max_speed * dt / max(norm, 1e-12))
    result[:3, 3] += translation
    result[:3, :3] = R.from_rotvec(rotation).as_matrix() @ current[:3, :3]
    return result


class Simulator:
    def __init__(self, arm=None, expected_source='quest_webxr', *, translation_scale=.5, rotation_scale=.7,
                 calibration_side='right', input_timeout=.4):
        if expected_source not in ('quest_webxr', 'synthetic_regression'):
            raise ValueError('unknown input source')
        self.expected_source = expected_source
        self.input_timeout = input_timeout
        self.arm = arm or Arm()
        self.translation_scale = translation_scale
        self.rotation_scale = rotation_scale
        if calibration_side not in BASES:
            raise ValueError('unknown calibration controller')
        self.calibration_side = calibration_side
        controller = '左手柄' if calibration_side == 'left' else '右手柄'
        self.calibration_prompt = f'未校准：松开双侧握键，{controller}红色 X 轴对准前方，再按左 X'
        self.frames = 0
        self.client_build = None
        self.presentation = {}
        self.session_id = None
        self.reference_id = None
        self.last_seq = -1
        self.last_rx = None
        self.last_tick = None
        self.yaw = 0.
        self.calibration = dict(calibrated=False, yaw_deg=0., count=0,
                                message=self.calibration_prompt)
        self.hands = {}
        for side in BASES:
            initial = self.arm.fk(HOME)[0]
            self.hands[side] = dict(q=HOME.copy(), target=initial.copy(), desired=initial.copy(), anchor=None,
                                   valid=False, grip=False, pose=None, buttons=[], axes=[], profiles=[],
                                   last_rx=None, observed_at=None, opening=.1, opening_target=.1,
                                   opening_min=.1, opening_max=.1, samples=0, press_counts=[],
                                   position_min=None, position_max=None, q_min=HOME.copy(), q_max=HOME.copy(),
                                   input_kind='missing', observed_button_values=[], needs_release=True,
                                   reason='尚未收到手柄数据', raw_quaternion=None)

    def hold(self, hand, invalidate=False):
        hand.update(anchor=None, grip=False)
        hand['target'] = self.arm.fk(hand['q'])[0]
        hand['desired'] = hand['target'].copy()
        if invalidate:
            hand.update(valid=False, needs_release=True, buttons=[])

    def release(self):
        for hand in self.hands.values():
            self.hold(hand, invalidate=True)

    def calibrate(self, now):
        if any(not h['valid'] or now - h['last_rx'] > self.input_timeout for h in self.hands.values()):
            self.calibration['message'] = '校准未完成：需要左右实体手柄都在跟踪中'
            return False
        if any(h['observed_button_values'][1] > .55 for h in self.hands.values()):
            self.calibration['message'] = '校准未完成：先松开双侧握键，再按左 X'
            return False
        # Same convention as StairVLA: the raw grip-space red +X arrow is robot forward.
        forward = C @ R.from_quat(self.hands[self.calibration_side]['raw_quaternion']).apply([1., 0., 0.])
        if np.linalg.norm(forward[:2]) < .2:
            self.calibration['message'] = '校准未完成：手柄红色 X 轴过于竖直，请指向水平方向'
            return False
        self.yaw = -float(np.arctan2(forward[1], forward[0]))
        self.calibration.update(calibrated=True, yaw_deg=float(np.rad2deg(self.yaw)),
                                count=self.calibration['count'] + 1, message='方向已校准：按住侧握键开始跟随')
        for hand in self.hands.values():
            self.hold(hand)
            hand['needs_release'] = True
        return True

    def ingest(self, packet, now=None):
        now = time.monotonic() if now is None else now
        if packet.get('source') != self.expected_source:
            raise ValueError('incorrect input source')
        if not isinstance(packet.get('session_id'), str) or not isinstance(packet.get('seq'), int):
            raise ValueError('missing session or sequence')
        new_session = packet['session_id']
        reference = packet.get('reference_id', 0)
        if new_session != self.session_id or reference != self.reference_id:
            self.release()
            self.yaw = 0.
            self.calibration.update(calibrated=False, yaw_deg=0.,
                                    message=self.calibration_prompt)
            self.session_id, self.reference_id, self.last_seq = new_session, reference, -1
        if packet['seq'] <= self.last_seq:
            return False
        self.last_seq, self.last_rx = packet['seq'], now
        self.client_build = str(packet.get('client_build', 'unknown'))[:80]
        presentation = packet.get('presentation')
        if isinstance(presentation, dict):
            self.presentation = {key:presentation.get(key) for key in
                                 ('mode','environment_blend_mode','draw_simulation','context_alpha')}
        self.frames += 1
        calibrate_pressed = False
        for side, hand in self.hands.items():
            data = packet.get('hands', {}).get(side, {})
            profiles = data.get('profiles', [])[:10]
            if not all(isinstance(profile, str) for profile in profiles):
                raise ValueError('invalid profiles')
            if profiles:
                hand['profiles'] = profiles
            hand['observed_button_values'] = [float(b.get('value', 0.)) for b in data.get('buttons', [])[:16]]
            if not np.isfinite(hand['observed_button_values']).all():
                raise ValueError('invalid button value')
            hand['observed_at'] = now if data else hand['observed_at']
            is_hand = any('hand' in profile for profile in profiles)
            hand['input_kind'] = 'hand_tracking' if is_hand else ('controller' if data.get('valid') else 'missing')
            if is_hand:
                self.hold(hand, invalidate=True)
                hand['reason'] = '手部追踪：请拿起实体手柄'
                continue
            if not data.get('valid') or data.get('mapping') != 'xr-standard':
                self.hold(hand, invalidate=True)
                hand['reason'] = '手柄位姿丢失' if not data.get('valid') else '不支持的手柄按键映射'
                continue
            if hand['last_rx'] is not None and now - hand['last_rx'] > self.input_timeout:
                self.hold(hand, invalidate=True)
            pose = converted_pose(data)
            buttons = data.get('buttons', [])[:16]
            values = [float(button.get('value', 0.)) for button in buttons]
            axes = list(map(float, data.get('axes', [])[:12]))
            if len(values) < 2 or not np.isfinite(values + axes).all():
                raise ValueError('invalid controller input')
            old_buttons = hand['buttons']
            counts = hand['press_counts']
            counts.extend([0] * max(0, len(buttons) - len(counts)))
            for i, button in enumerate(buttons):
                if button.get('pressed') and (i >= len(old_buttons) or not old_buttons[i].get('pressed')):
                    counts[i] += 1
                    if side == 'left' and i == 4:
                        calibrate_pressed = True
            hand.update(valid=True, pose=pose, buttons=buttons, axes=axes,
                        profiles=profiles, last_rx=now, samples=hand['samples'] + 1,
                        raw_quaternion=data['quaternion'], reason='')
            position = pose[:3, 3]
            hand['position_min'] = position.copy() if hand['position_min'] is None else np.minimum(hand['position_min'], position)
            hand['position_max'] = position.copy() if hand['position_max'] is None else np.maximum(hand['position_max'], position)
            hand['opening_target'] = .1 * (1. - np.clip(values[0], 0., 1.))
            grip = values[1] > .55
            if not grip:
                hand['needs_release'] = False
            grip = grip and not hand['needs_release']
            if grip:
                if hand['anchor'] is None:
                    hand['anchor'] = (pose.copy(), self.arm.fk(hand['q'])[0])
                controller_anchor, arm_anchor = hand['anchor']
                alignment = R.from_euler('z', self.yaw).as_matrix()
                delta = self.translation_scale * (alignment @ (position - controller_anchor[:3, 3]))
                norm = np.linalg.norm(delta)
                if norm > .22:
                    delta *= .22 / norm
                angular = alignment @ R.from_matrix(pose[:3, :3] @ controller_anchor[:3, :3].T).as_rotvec()
                angular *= self.rotation_scale
                norm = np.linalg.norm(angular)
                if norm > 1.2:
                    angular *= 1.2 / norm
                target = arm_anchor.copy()
                target[:3, 3] += delta
                target[:3, :3] = R.from_rotvec(angular).as_matrix() @ arm_anchor[:3, :3]
                hand['desired'] = target
            else:
                self.hold(hand)
            hand['grip'] = bool(grip)
        if calibrate_pressed:
            self.calibrate(now)
        return True

    def tick(self, now=None, dt=None):
        now = time.monotonic() if now is None else now
        if dt is None:
            dt = 1/30 if self.last_tick is None else now - self.last_tick
        dt = float(np.clip(dt, 0., .1))
        self.last_tick = now
        for hand in self.hands.values():
            if hand['last_rx'] is None or now - hand['last_rx'] > self.input_timeout or not hand['valid']:
                self.hold(hand, invalidate=True)
            if hand['grip']:
                hand['target'] = filtered_target(hand['target'], hand['desired'], dt)
                solution = self.arm.solve(hand['target'], hand['q'])
                hand['q'] += np.clip(solution - hand['q'], -1.2 * dt, 1.2 * dt)
            if hand['valid']:
                delta = hand['opening_target'] - hand['opening']
                if abs(delta) >= .001:
                    hand['opening'] += np.clip(delta * (1. - .65 ** (30. * dt)), -.2 * dt, .2 * dt)
            hand['opening_min'] = min(hand['opening_min'], hand['opening'])
            hand['opening_max'] = max(hand['opening_max'], hand['opening'])
            hand['q_min'] = np.minimum(hand['q_min'], hand['q'])
            hand['q_max'] = np.maximum(hand['q_max'], hand['q'])

    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        hands = {}
        for side, hand in self.hands.items():
            current, points = self.arm.fk(hand['q'])
            age = None if hand['observed_at'] is None else max(0., now - hand['observed_at'])
            if age is None:
                state, text = 'missing', '尚未收到手柄数据'
            elif age > self.input_timeout:
                state, text = 'stale', '数据超时，已保持'
            elif not hand['valid']:
                state, text = hand['input_kind'], hand['reason']
            elif hand['needs_release']:
                state, text = 'release_required', '先松开侧握键，再重新握下'
            else:
                state, text = ('following', '跟随中') if hand['grip'] else ('ready', '就绪，按住侧握键跟随')
            hands[side] = dict(valid=hand['valid'], clutch=hand['grip'], samples=hand['samples'],
                               q=hand['q'].tolist(), opening=hand['opening'],
                               points=[(p + BASES[side]).tolist() for p in points],
                               press_counts=hand['press_counts'],
                               position_span_m=None if hand['position_min'] is None else (hand['position_max']-hand['position_min']).tolist(),
                               joint_span_rad=(hand['q_max']-hand['q_min']).tolist(),
                               target_error_m=float(np.linalg.norm(current[:3, 3] - hand['target'][:3, 3])),
                               profiles=hand['profiles'], input_kind=hand['input_kind'],
                               button_values=hand['observed_button_values'], status=state, status_text=text,
                               age_ms=None if age is None else age * 1000.,
                               gripper_span_m=hand['opening_max']-hand['opening_min'])
        return dict(source=self.expected_source, frames=self.frames, session_id=self.session_id, client_build=self.client_build,
                    presentation=self.presentation.copy(),
                    age_ms=None if self.last_rx is None else max(0., now-self.last_rx)*1000,
                    ros_domain_id=88 if self.expected_source == 'synthetic_regression' else 87,
                    namespace='/quest3_regression' if self.expected_source == 'synthetic_regression' else '/quest3_sim', hands=hands,
                    calibration=self.calibration.copy(),
                    filtering=dict(alpha_at_30hz=.35, position_deadband_m=.002, rotation_deadband_deg=1.,
                                   max_linear_speed_m_s=.18, max_angular_speed_rad_s=1.2),
                    simulation_only=True)
