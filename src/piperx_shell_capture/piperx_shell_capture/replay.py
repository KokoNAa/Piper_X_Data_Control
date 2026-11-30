"""Position replay with explicit execution and live feedback gates; never enables motors."""
import time
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from .core import ordered_joints
from .tasks import event_topic, task_key


def execute_plan(plan, cfg, wait_for_execute=False, event_episode=None):
    if wait_for_execute and not event_episode:
        raise ValueError('--wait-for-execute requires --event-episode to bind the intended recording')
    if cfg['joint_source'] != 'joints':
        raise ValueError('replay needs normal execution feedback; exit drag mode and select joints')
    if cfg['simulated']:
        from .mock import verify_mock
        verify_mock(cfg)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node(task_key(cfg) + '_joint_replay')
    current = {'q': None, 'time': 0.0, 'stamp': None, 'advance': 0.0}

    def feedback(msg):
        try:
            q = ordered_joints(msg, cfg['joint_names'])
        except (ValueError, KeyError):
            return
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        now = time.monotonic()
        if stamp != current['stamp']:
            current['advance'] = now
        current.update(q=q, time=now, stamp=stamp)

    node.create_subscription(JointState, cfg['streams']['joints']['topic'], feedback, qos_profile_sensor_data)
    pub = node.create_publisher(JointState, cfg['replay']['topic'], 10)
    release = {'received': not wait_for_execute, 'ended': False}
    if wait_for_execute:
        import json
        from std_msgs.msg import String
        def event(msg):
            row = json.loads(msg.data)
            if row.get('episode_id') != event_episode:
                return
            if row.get('event') == 'execute_start':
                release['received'] = True
            if row.get('event') == 'episode_end':
                release['ended'] = True
        node.create_subscription(String, event_topic(cfg), event, 10)
    positions = np.array(plan['positions_rad'])
    times = np.array(plan['time_seconds'])
    result = {'published': 0, 'finished': False}
    try:
        deadline = time.monotonic()+5
        while time.monotonic() < deadline and (current['q'] is None or pub.get_subscription_count() == 0):
            rclpy.spin_once(node, timeout_sec=0.05)
        if current['q'] is None or pub.get_subscription_count() == 0:
            raise ValueError('no live execution feedback or no command subscriber')
        if wait_for_execute:
            print('Waiting for recorder execute_start (maximum 120 seconds).', flush=True)
            deadline = time.monotonic()+120
            while not release['received'] and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if release['ended']:
                    raise ValueError('recording ended before replay release')
            if not release['received']:
                raise ValueError('no execute_start event received')
        if time.monotonic()-min(current['time'],current['advance']) > 0.25:
            raise ValueError('feedback stale before starting replay')
        if np.max(np.abs(current['q']-positions[0])) > cfg['replay']['start_tolerance_rad']:
            raise ValueError('robot is not at the demonstrated start; no automatic move-to-start')
        started = time.monotonic()
        previous = positions[0]
        for t, q in zip(times, positions):
            target_time = started + t
            while time.monotonic() < target_time:
                rclpy.spin_once(node, timeout_sec=max(0.0, min(0.01, target_time-time.monotonic())))
            rclpy.spin_once(node, timeout_sec=0)
            if release['ended']:
                raise ValueError('bound recording ended; command publishing stopped')
            now = time.monotonic()
            if now - target_time > 0.15:
                raise ValueError('replay scheduling lag; stopped instead of bursting queued commands')
            if now-min(current['time'], current['advance']) > min(0.25, cfg['quality']['stale_seconds']):
                raise ValueError('feedback stale; command publishing stopped')
            if np.max(np.abs(current['q']-previous)) > cfg['replay']['tracking_tolerance_rad']:
                raise ValueError('tracking error exceeds limit; command publishing stopped')
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = cfg['joint_names']
            msg.position = q.tolist()
            pub.publish(msg)
            previous = q
            result['published'] += 1
        deadline = time.monotonic()+2
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if np.max(np.abs(current['q']-positions[-1])) <= cfg['replay']['start_tolerance_rad']:
                result['finished'] = True
                break
        if not result['finished']:
            raise ValueError('final pose not reached')
        return result
    finally:
        # No disable/reset/home calls: they can move or drop a loaded arm.
        node.destroy_node()
        rclpy.try_shutdown()
