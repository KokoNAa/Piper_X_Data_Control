#!/usr/bin/env python3
"""Publish vendor feedback without motion subscriptions, services or recovery enable."""
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode


class ReadOnlyFeedback(AgxArmRosNode):
    def __init__(self):
        self.stop_feedback = threading.Event()
        super().__init__()

    def _load_parameters(self):
        super()._load_parameters()
        self.auto_enable = False
        self.control_enabled = False
        self.speed_percent = 0
        self.set_parameters([
            Parameter('auto_enable', value=False),
            Parameter('control_enabled', value=False),
            Parameter('speed_percent', value=0),
        ])

    def _setup_subscribers(self):
        pass

    def _setup_services(self):
        pass

    def _enable_arm(self, *args, **kwargs):
        raise RuntimeError('Enabling/disabling motors is unavailable in the read-only node')

    def _check_can_control(self):
        return False

    def _publish_thread(self):
        # The vendor implementation can re-enable motors on feedback recovery.
        # This loop only reads and publishes; recovery never changes motor state.
        while rclpy.ok() and not self.stop_feedback.is_set():
            try:
                if self.agx_arm.is_ok():
                    self._publish_joint_states()
                    self._publish_pose()
                    self._publish_leader_joint_states()
            except Exception as exc:
                if rclpy.ok() and not self.stop_feedback.is_set():
                    self.get_logger().error('Feedback read failed: %s' % exc)
            self.stop_feedback.wait(1.0 / max(1, self.pub_rate))


def main():
    rclpy.init()
    node = None
    try:
        node = ReadOnlyFeedback()
        node.get_logger().info('READ ONLY: no motion topics/services, no motor enable or recovery enable')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_feedback.set()
            node.publisher_thread.join(timeout=2)
            node.agx_arm.disconnect()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
