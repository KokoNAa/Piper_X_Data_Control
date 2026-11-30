import asyncio
import json
import os
from pathlib import Path
import time
from aiohttp import web, WSMsgType
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, Point
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory
from .kinematics import Simulator, BASES, DOMAIN, NAMESPACE, CLIENT_BUILD, converted_pose


class QuestBridge(Node):
    def __init__(self, regression=False):
        domain = '88' if regression else DOMAIN
        namespace = 'quest3_regression' if regression else NAMESPACE
        if os.environ.get('ROS_DOMAIN_ID') != domain or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('Use simulation.launch.py: isolated ROS domain 87 / localhost required')
        super().__init__('quest_bridge', namespace='/' + namespace, start_parameter_services=False)
        self.sim = Simulator(expected_source='synthetic_regression' if regression else 'quest_webxr')
        self.pose_pubs = {s: self.create_publisher(PoseStamped, 'vr/' + s + '/pose', 10) for s in BASES}
        self.joy_pubs = {s: self.create_publisher(Joy, 'vr/' + s + '/joy', 10) for s in BASES}
        self.head_pub = self.create_publisher(PoseStamped, 'vr/head/pose', 10)
        self.raw_pub = self.create_publisher(String, 'vr/raw', 10)
        self.joint_pub = self.create_publisher(JointState, 'model/joint_states', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'model/targets', 10)
        self.status_pub = self.create_publisher(String, 'status', 10)
        self.create_timer(1/30, self.tick)
        self.last_status = 0.
        self.runtime = Path.home() / ('agx_arm_ws/quest3_sim_runtime/regression' if regression else 'agx_arm_ws/quest3_sim_runtime')
        self.runtime.mkdir(parents=True, exist_ok=True)
        self.events = []
        self.follow = {}
        if not regression:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            for side in BASES:
                self.create_subscription(String, f'vr/{side}_follow_state',
                                         lambda msg, s=side: self.receive_follow(s, msg), qos)

    def receive_follow(self, side, msg):
        try:
            state = json.loads(msg.data)
            token = state.pop('token')
        except (KeyError, TypeError, ValueError, AttributeError):
            return
        if isinstance(token, str) and len(token) == 32:
            self.follow[side] = (token, time.monotonic(), state)

    def pose_message(self, transform):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'quest_stage_ros'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = transform[:3, 3].tolist()
        q = Rotation.from_matrix(transform[:3, :3]).as_quat().tolist()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
        return msg

    def ingest(self, packet):
        if not self.sim.ingest(packet):
            return
        for side, hand in self.sim.hands.items():
            if not hand['valid']:
                continue
            self.pose_pubs[side].publish(self.pose_message(hand['pose']))
            joy = Joy()
            joy.header.stamp = self.get_clock().now().to_msg()
            joy.header.frame_id = 'quest_' + side
            joy.buttons = [int(bool(b.get('pressed'))) for b in hand['buttons']]
            joy.axes = [float(b.get('value', 0.)) for b in hand['buttons'][:2]] + hand['axes']
            self.joy_pubs[side].publish(joy)
        if packet.get('head', {}).get('valid'):
            self.head_pub.publish(self.pose_message(converted_pose(packet['head'])))
        self.raw_pub.publish(String(data=json.dumps(packet, allow_nan=False)))

    def tick(self):
        self.sim.tick()
        status = self.sim.snapshot()
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        for index, (side, hand) in enumerate(self.sim.hands.items()):
            msg.name.extend([side + '_joint%d' % i for i in range(1, 7)] + [side + '_gripper'])
            msg.position.extend(hand['q'].tolist() + [float(hand['opening'])])
            marker = Marker()
            marker.header.frame_id = 'world'
            marker.header.stamp = msg.header.stamp
            marker.ns, marker.id, marker.type, marker.action = 'targets', index, Marker.SPHERE, Marker.ADD
            p = hand['target'][:3, 3] + BASES[side]
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = p.tolist()
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = marker.scale.z = .025
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = (0.2, 0.65, 1., .8) if side == 'left' else (1., .35, .2, .8)
            markers.markers.append(marker)
            label = Marker()
            label.header.frame_id = 'world'
            label.header.stamp = msg.header.stamp
            label.ns, label.id = 'controller_status', index
            label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position.y = float(BASES[side][1])
            label.pose.position.z = .68
            label.pose.orientation.w = 1.
            label.scale.z = .032
            info = status['hands'][side]
            values = info['button_values']
            # RViz's default font does not reliably contain CJK glyphs.
            label.text = ('LEFT' if side == 'left' else 'RIGHT') + ': ' + info['status']
            if info['valid'] and len(values) >= 2:
                label.text += '\ntrigger %.2f | grip %.2f' % (values[0], values[1])
            label.color.r, label.color.g, label.color.b, label.color.a = (.3, 1., .65, 1.) if info['valid'] else (1., .65, .2, 1.)
            markers.markers.append(label)
        calibration = Marker()
        calibration.header.frame_id = 'world'
        calibration.header.stamp = msg.header.stamp
        calibration.ns, calibration.id = 'calibration', 0
        calibration.type, calibration.action = Marker.TEXT_VIEW_FACING, Marker.ADD
        calibration.pose.position.x, calibration.pose.position.z = .25, .87
        calibration.pose.orientation.w = 1.
        calibration.scale.z = .035
        calibration.color.r = calibration.color.g = calibration.color.b = calibration.color.a = 1.
        cal = status['calibration']
        calibration.text = ('CALIBRATED yaw %.1f deg' % cal['yaw_deg']) if cal['calibrated'] else 'UNCALIBRATED: release grips, align right red X, press left X'
        calibration.text += '\nSIMULATION ONLY | +X = forward (red arrow)'
        if self.sim.expected_source == 'synthetic_regression':
            calibration.text += '\nSYNTHETIC TEST REPLAY (not live Quest input)'
        markers.markers.append(calibration)
        arrow = Marker()
        arrow.header = calibration.header
        arrow.ns, arrow.id = 'forward_axis', 0
        arrow.type, arrow.action = Marker.ARROW, Marker.ADD
        arrow.pose.orientation.w = 1.
        arrow.points = [Point(x=0., y=0., z=.04), Point(x=.25, y=0., z=.04)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .012, .025, .035
        arrow.color.r, arrow.color.a = 1., 1.
        markers.markers.append(arrow)
        self.joint_pub.publish(msg)
        self.marker_pub.publish(markers)
        if time.monotonic() - self.last_status > 1.:
            self.last_status = time.monotonic()
            status['client_events'] = self.events[-15:]
            text = json.dumps(status, allow_nan=False)
            self.status_pub.publish(String(data=text))
            path = self.runtime / 'status.json'
            temporary = path.with_suffix('.tmp')
            temporary.write_text(text)
            temporary.replace(path)


async def serve(node):
    share = Path(get_package_share_directory('touchgen_quest3_sim')) / 'web'
    sockets = {}
    active = None

    async def index(request):
        return web.FileResponse(share / 'index.html', headers={'Cache-Control':'no-store'})

    async def client_js(request):
        return web.FileResponse(share / request.match_info['name'], headers={'Cache-Control':'no-store'})

    async def status(request):
        return web.json_response({**node.sim.snapshot(), 'client_events': node.events[-15:]})

    async def event(request):
        data = await request.json()
        node.events.append({'time': time.time(), 'event': str(data.get('event', ''))[:120],
                            'detail': str(data.get('detail', ''))[:1500]})
        node.events[:] = node.events[-100:]
        (node.runtime / 'client_events.json').write_text(json.dumps(node.events, indent=2))
        return web.json_response({'ok': True})

    async def websocket(request):
        nonlocal active
        if request.headers.get('Origin') not in ['http://localhost:8765', 'http://127.0.0.1:8765']:
            raise web.HTTPForbidden(text='Local Quest page required')
        ws = web.WebSocketResponse(heartbeat=15, max_msg_size=32768)
        await ws.prepare(request)
        sockets[ws] = request.query.get('right_j1_trial')
        try:
            async for message in ws:
                if message.type == WSMsgType.TEXT:
                    try:
                        packet = json.loads(message.data)
                        if packet.get('client_build') != CLIENT_BUILD:
                            await ws.send_json({'error':'refresh_required','message':'Refresh the Quest page to version 0.3.0.'})
                            await ws.close(code=1008, message=b'Refresh Quest page')
                            break
                        if active is not ws:
                            if packet.get('visibility') != 'visible':
                                continue
                            previous, active = active, ws
                            node.sim.release()
                            if previous is not None:
                                await previous.close()
                        node.ingest(packet)
                    except (ValueError, TypeError, KeyError):
                        node.sim.release()
                        await ws.send_json({'error': 'invalid input frame'})
        finally:
            sockets.pop(ws, None)
            if active is ws:
                active = None
                node.sim.release()
        return ws

    app = web.Application(client_max_size=32768)
    app.add_routes([web.get('/', index), web.get('/{name:client\\.js|status\\.js|view\\.js}', client_js),
                    web.get('/api/status', status), web.post('/api/event', event),
                    web.get('/ws', websocket)])
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, '127.0.0.1', 8765).start()
    node.get_logger().info('Simulation-only Quest input ready at http://localhost:8765, ROS domain 87')
    last_broadcast = 0.
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            if time.monotonic() - last_broadcast > .067:
                last_broadcast = time.monotonic()
                for ws in list(sockets):
                    if not ws.closed:
                        response = {'state': node.sim.snapshot()}
                        for side, (token, received, state) in node.follow.items():
                            if sockets[ws] == token and (time.monotonic()-received < 1. or state.get('phase') == 'stopped'):
                                response[f'{side}_follow'] = state
                        await ws.send_json(response)
            await asyncio.sleep(.003)
    finally:
        for ws in list(sockets):
            await ws.close()
        await runner.cleanup()


def main():
    rclpy.init()
    node = QuestBridge()
    try:
        asyncio.run(serve(node))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
