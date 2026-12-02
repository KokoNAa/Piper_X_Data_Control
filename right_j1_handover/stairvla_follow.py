"""StairVLA grip-follow targets through the workbench ROS controller."""
import math

import numpy as np
from scipy.spatial.transform import Rotation

from quest_right_follow_preview import RightFollowPreview
from stairvla_backend.kinematics import PiperXKinematics, seed_candidates
from stairvla_backend.vr_mapping import PiperXVRMapper, Workspace, should_send_pose, transform_to_pose
from touchgen_quest3_sim.kinematics import C


class StairVLAFollowPreview(RightFollowPreview):
    def __init__(self, start, limits, *, arm, command_hz, input_timeout, side='right'):
        super().__init__(start, limits, arm=arm, joint_window=None,
                         guard_wrist_zero=False, input_timeout=input_timeout, side=side)
        self.kin = PiperXKinematics()
        self.ik_pose = transform_to_pose(self.kin.fk(self.q))
        self.mapper = PiperXVRMapper(
            home=self.ik_pose, workspace=Workspace(),
            scale_mm_per_m=600., y_sign=-1., z_sign=1.,
            rot_x_sign=1., rot_y_sign=1., rot_z_sign=1., rot_scale=1.,
            vr_yaw_deg=0., frame_forward_axis='+x',
            max_step_mm=350. / command_hz, max_step_deg=160. / command_hz,
            clamp_position=False, clamp_orientation=False,
            target_filter_alpha=.35, target_deadband_mm=2., target_deadband_deg=1.)

    def anchor_at_measurement(self, q):
        super().anchor_at_measurement(q)
        controller_pose, _ = self.hand['anchor']
        raw_position = C.T @ controller_pose[:3, 3]
        raw_quaternion = Rotation.from_matrix(C.T @ controller_pose[:3, :3] @ C).as_quat()
        self.ik_pose = transform_to_pose(self.kin.fk(self.q))
        self.mapper.vr_yaw_deg = math.degrees(self.sim.yaw)
        self.mapper.anchor(raw_position, raw_quaternion, pose_origin=self.ik_pose)

    def solve_target(self, target):
        # Same fast path, fallback seeds and acceptance criteria as LocalPiperXIK.
        def solve(seed, iterations):
            return self.kin.solve_ik(target, seed, max_nfev=iterations,
                                     regularization_weight=.02, regularization_target=self.q)

        def acceptable(result):
            pose = self.kin.fk(result.x)
            return (result.success and np.linalg.norm(pose[:3, 3] - target[:3, 3]) <= .005 and
                    Rotation.from_matrix(target[:3, :3].T @ pose[:3, :3]).magnitude() <= math.radians(5.))

        result = solve(self.q, 25)
        if acceptable(result):
            return result.x
        seeds = [self.q]
        for seed in seed_candidates(self.kin, self.q):
            if not any(np.allclose(seed, other) for other in seeds):
                seeds.append(seed)
        result = min((solve(seed, 60) for seed in seeds), key=lambda item: np.linalg.norm(item.fun))
        return result.x if acceptable(result) else None

    def step(self, now, dt=None, **kwargs):
        hand = self.hand
        self.ik_limited = False
        if (not hand['valid'] or hand['last_rx'] is None or now - hand['last_rx'] > self.input_timeout
                or not hand['grip'] or not self.sim.calibration['calibrated']):
            self.hold(invalidate=hand['grip'] or not hand['valid'])
            return self.q.copy()
        pose = self.mapper.map(C.T @ hand['pose'][:3, 3], hand['raw_quaternion'])
        if should_send_pose(pose, self.ik_pose, 1., .5):
            solution = self.solve_target(pose.as_transform())
            if solution is None:
                self.mapper.current_target = self.mapper.pose_origin = self.ik_pose
                self.ik_limited = True
            else:
                self.validate(solution)
                self.q[:] = solution
                self.ik_pose = pose
        self.active = True
        return self.q.copy()
