"""Validated Quest passthrough input and measured hold for continuous teleoperation."""
from dataclasses import dataclass
import math
import time


START_TOLERANCE_DEG = .15


@dataclass(frozen=True)
class Hand:
    reference: tuple
    seq: int
    y: float
    grip: float
    received: float


def parse_hand(packet, token, client_build, now, *, side='right'):
    if (packet.get('source') != 'quest_webxr' or packet.get('client_build') != client_build or
            packet.get('right_j1_trial') != token or packet.get('visibility') != 'visible'):
        return None
    view = packet['presentation']
    hand = packet['hands'].get(side, {})
    if (view.get('mode') != 'immersive-ar' or view.get('environment_blend_mode') not in ('alpha-blend', 'additive') or
            view.get('context_alpha') is not True or view.get('draw_simulation') is not False or
            hand.get('valid') is not True or hand.get('mapping') != 'xr-standard' or
            'meta-quest-touch-plus' not in hand.get('profiles', ())):
        return None
    session, reference, seq = packet['session_id'], packet['reference_id'], packet['seq']
    y = float(hand['position'][1])
    grip = float(hand['buttons'][1]['value'])
    if (not isinstance(session, str) or not session or type(reference) is not int or type(seq) is not int or
            not math.isfinite(y) or not 0 <= grip <= 1):
        return None
    return Hand((session, reference), seq, y, grip, now)


def wait_for_idle_pose(bridge, live, cfg, pose, is_cancelled, *, wrist_margin_deg=1.):
    from operator_panel import control

    until = time.monotonic() + 4.
    while time.monotonic() < until and not is_cancelled():
        try:
            bridge.assert_driver()
            q = control.measured_snapshot(live, cfg, require_stationary=True)['joints_rad']
        except control.JointLimitError:
            raise
        except ValueError:
            time.sleep(.03)
            continue
        state = bridge.driver_state()
        if state['stop_latched']:
            raise ValueError('实机停止锁已锁定')
        if state['gate_open']:
            time.sleep(.03)
            continue
        if pose is not None and max(abs(a-b) for a,b in zip(q, pose)) > math.radians(START_TOLERANCE_DEG):
            raise ValueError('实测姿态与试动起点不符')
        if any(abs(math.degrees(q[i])) < wrist_margin_deg for i in (4, 5)):
            raise ValueError('试动起点的腕轴过于接近零位')
        return q
    raise TimeoutError('等待停稳或实机反馈超时')
