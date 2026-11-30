"""Reconstruct a bounded trajectory on the measured recording's original time axis."""
import math

import numpy as np
from scipy import sparse
from scipy.optimize import linprog


def _fit_samples(samples, step, max_speed, max_accel, max_adjustment, label):
    """Minimize position adjustments while keeping the endpoints and rate limits."""
    count = len(samples)
    identity = sparse.eye(count, format='csr')
    velocity = identity[1:] - identity[:-1]
    differences = [velocity]
    bounds = [max_speed * step]
    if max_accel is not None:
        differences.append(sparse.vstack(
            [velocity[:1], velocity[1:] - velocity[:-1], -velocity[-1:]], format='csr'))
        bounds.append(max_accel * step**2)
    motion = sparse.vstack(differences, format='csr')
    allowance = np.concatenate([np.full(diff.shape[0], limit)
                                for diff, limit in zip(differences, bounds)])
    violations = np.any(np.abs(motion @ samples) > allowance[:, None] + 1e-12, axis=0)
    if not np.any(violations):
        return samples

    zeros = sparse.csr_matrix((motion.shape[0], count))
    constraints = sparse.vstack([
        sparse.hstack([motion, zeros]), sparse.hstack([-motion, zeros]),
        sparse.hstack([identity, -identity]), sparse.hstack([-identity, -identity])
    ], format='csr')
    objective = np.r_[np.zeros(count), np.ones(count)]
    fitted = samples.copy()
    for index in np.flatnonzero(violations):
        reference = samples[:, index]
        positions = list(zip(reference - max_adjustment, reference + max_adjustment))
        positions[0] = (reference[0], reference[0])
        positions[-1] = (reference[-1], reference[-1])
        result = linprog(objective, A_ub=constraints, b_ub=np.r_[allowance, allowance, reference, -reference],
                         bounds=[*positions, *([(0, None)] * count)], method='highs',
                         options={'primal_feasibility_tolerance': 1e-9})
        axis = f'{label}{index+1}' if samples.shape[1] > 1 else label
        if not result.success:
            if result.status == 2:
                raise ValueError(f'{axis} 原速轨迹超出速度、加速度或跟踪容差')
            raise ValueError(f'{axis} 无法验证原速回放轨迹')
        fitted[:, index] = result.x[:count]
    if (np.any(np.abs(motion @ fitted) > allowance[:, None] + 1e-8) or
            np.any(np.abs(fitted - samples) > max_adjustment + 1e-8)):
        raise ValueError(f'{label} 原速轨迹复核超出保护范围')
    return fitted


def replay_points(frames, hz, max_speed, max_accel, joint_tolerance, max_gripper_speed):
    t = np.asarray([row[0] for row in frames], dtype=float)
    q = np.asarray([row[1]['q'] for row in frames], dtype=float)
    intervals = np.diff(t)
    if (len(t) < 3 or not np.isfinite(t).all() or t[0] != 0. or
            np.any(intervals <= 0.) or np.any(intervals > .25)):
        raise ValueError('实测关节轨迹时间无效或有超过 250 ms 的回读空档')
    if q.shape != (len(t), 6) or not np.isfinite(q).all():
        raise ValueError('实测关节轨迹有坏帧')
    # The planned duration equals the recording duration, including pauses.
    times = np.linspace(0., t[-1], max(3, math.ceil(t[-1] * hz) + 1))
    step = times[1] - times[0]
    sampled = np.column_stack([np.interp(times, t, positions) for positions in q.T])
    target = _fit_samples(sampled, step, max_speed, max_accel, joint_tolerance, 'J')
    widths = [row[1].get('gripper_width_m') for row in frames]
    opening = None
    if any(width is not None for width in widths):
        if any(width is None or not math.isfinite(width) or not -.002 <= width <= .08 for width in widths):
            raise ValueError('夹爪实测轨迹有缺失或超出开度范围')
        sampled_width = np.maximum(0., np.interp(times, t, widths))
        opening = _fit_samples(sampled_width[:, None], step, max_gripper_speed, None,
                               .0015, '夹爪')[:, 0]
        if np.any((opening < 0.) | (opening > .08)):
            opening = np.clip(opening, 0., .08)
    return times, target, opening
