"""Read-only live subscriptions for the collection UI; no robot control clients."""
from collections import deque
import threading
import time


class LiveStore:
    def __init__(self):
        self.lock=threading.Lock();self.data={}

    def receive(self,key,msg):
        now=time.monotonic();stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        with self.lock:
            item=self.data.setdefault(key,dict(received=deque(maxlen=500),changed_times=deque(maxlen=500),stamp=None,changed=0))
            item['received'].append(now)
            if stamp>0 and stamp!=item['stamp']:
                item['changed']=now;item['changed_times'].append(now)
            item.update(stamp=stamp,msg=msg)

    def snapshot(self):
        now=time.monotonic();result={}
        with self.lock:
            for key,item in self.data.items():
                samples=[t for t in item['changed_times'] if now-t<=2]
                hz=(len(samples)-1)/(samples[-1]-samples[0]) if len(samples)>1 else 0
                age=max(now-item['received'][-1],now-item['changed'])
                result[key]=dict(msg=item['msg'],hz=hz,age=age,
                                 fresh=item['stamp'] is not None and item['stamp']>0 and age<(1.5 if 'status' in key else .5))
        return result


class LeftArmStore:
    """Expose the left stream under the standard control-panel stream names."""

    def __init__(self, store):
        self.store = store

    def receive(self, key, msg):
        self.store.receive('left_' + key, msg)

    def snapshot(self):
        return {key.removeprefix('left_'): item for key, item in self.store.snapshot().items()
                if key.startswith('left_')}


class ROSReader:
    def __init__(self,cfg,store, *, include_left=False):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile,ReliabilityPolicy,qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        self.rclpy=rclpy;self.store=store
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('rc3_collection_platform')
        self.subs=[]
        keys = ['fixed_rgb', 'left_rgb', 'right_rgb', 'joints', 'tcp', 'arm_status', 'gripper_status']
        streams = cfg['streams']
        if include_left:
            left_streams = {
                'left_joints': {'topic': '/left/feedback/joint_states', 'type': 'sensor_msgs/msg/JointState'},
                'left_tcp': {'topic': '/left/feedback/tcp_pose', 'type': 'geometry_msgs/msg/PoseStamped'},
            }
            keys.extend(left_streams)
            streams = {**streams, **left_streams}
            streams.setdefault('left_rgb', {'topic': '/camera_left/color/image_raw',
                                            'type': 'sensor_msgs/msg/Image'})
        for key in keys:
            spec=streams.get(key)
            if not spec:continue
            qos=(QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)
                 if key.endswith('_rgb') and spec.get('reliability')=='reliable' else qos_profile_sensor_data)
            self.subs.append(self.node.create_subscription(get_message(spec['type']),spec['topic'],
                lambda msg,k=key:store.receive(k,msg),qos))
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,daemon=True);self.thread.start()

    def close(self):
        self.executor.shutdown(timeout_sec=2);self.thread.join(timeout=3)
        self.node.destroy_node();self.rclpy.try_shutdown()
