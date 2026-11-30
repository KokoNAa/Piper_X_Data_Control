"""Synthetic-only ROS publishers, isolated from physical robot namespaces."""
import json
import os
import time
import math
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from .tasks import profile, task_key, event_topic
from .core import camera_keys


def verify_mock(cfg):
    if not cfg['simulated'] or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('mock requires simulated config and ROS_LOCALHOST_ONLY=1')
    task = task_key(cfg)
    domain = '88' if task == 'rc3' else '87'
    if os.environ.get('ROS_DOMAIN_ID') != domain:
        raise ValueError(f'mock requires ROS_DOMAIN_ID={domain} (separate from physical/model test domains)')
    prefix = f'/{task}_mock/'
    if any(not spec['topic'].startswith(prefix) for spec in cfg['streams'].values()):
        raise ValueError(f'all mock streams must use {prefix}')
    if not cfg['replay']['topic'].startswith(prefix):
        raise ValueError('mock command namespace invalid')


class Mock(Node):
    def __init__(self, cfg, target):
        super().__init__(task_key(cfg) + '_synthetic_source')
        self.cfg = cfg
        self.target = profile(cfg)['targets'].index(target)
        self.q0 = [-0.5, 1.0, -1.2, 0.0, 0.0, 0.0]
        self.executing = None
        self.teaching = None
        self.command = None
        self.pub_joint = self.create_publisher(JointState, cfg['streams'][cfg['joint_source']]['topic'], 10)
        self.pub_tcp = self.create_publisher(PoseStamped, cfg['streams']['tcp']['topic'], 10)
        self.pubs_image = [self.create_publisher(Image, cfg['streams'][key]['topic'], 10)
                           for key in camera_keys(cfg)]
        self.create_subscription(String, event_topic(cfg), self.event, 10)
        self.create_subscription(JointState, cfg['replay']['topic'], self.on_command, 10)
        self.create_timer(0.01, self.state)
        self.create_timer(1/30, self.images)

    def event(self, msg):
        event = json.loads(msg.data)['event']
        if event == 'execute_start':
            self.executing = time.monotonic()
        elif event == 'teaching_start':
            self.teaching = time.monotonic()
        elif event == 'teaching_end':
            self.teaching = None
        elif event == 'episode_start':
            self.executing = None
            self.command = None
            self.teaching = None

    def on_command(self, msg):
        self.command = list(msg.position[:6])

    def state(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.cfg['joint_names'] + ['gripper']
        q = self.q0.copy()
        if self.teaching is not None:
            q[0] += .4 * math.sin((time.monotonic()-self.teaching)*2)
        if self.executing is not None:
            u = min(1.0, (time.monotonic() - self.executing)/1.5)
            q[0] += (self.target - 1) * 0.04 * (10*u**3-15*u**4+6*u**5)
        if self.command is not None:
            q = self.command
        msg.position = q + [0.04]
        msg.velocity = [0.0]*7
        msg.effort = [0.0]*7
        self.pub_joint.publish(msg)
        tcp = PoseStamped()
        tcp.header = msg.header
        tcp.header.frame_id = task_key(self.cfg) + '_mock/base_link'
        tcp.pose.position.x = 0.3
        tcp.pose.position.y = q[0]*0.1
        tcp.pose.position.z = 0.2
        tcp.pose.orientation.w = 1.0
        self.pub_tcp.publish(tcp)

    def images(self):
        stamp = self.get_clock().now().to_msg()
        for i, pub in enumerate(self.pubs_image):
            msg = Image()
            msg.header.stamp = stamp
            msg.header.frame_id = f'{task_key(self.cfg)}_mock/camera_{i}'
            msg.height = 48
            msg.width = 64
            msg.encoding = 'rgb8'
            msg.step = msg.width*3
            msg.data = bytes([40+i*30, 80, 100]) * (msg.width*msg.height)
            pub.publish(msg)


def run_mock(cfg, target):
    verify_mock(cfg)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Mock(cfg, target)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
