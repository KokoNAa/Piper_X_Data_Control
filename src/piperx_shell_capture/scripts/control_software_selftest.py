#!/usr/bin/env python3
"""Exercise control services/targets against a synthetic driver in ROS domain 88. No CAN."""
import os
os.environ.update(ROS_DOMAIN_ID='88', ROS_LOCALHOST_ONLY='1', QT_QPA_PLATFORM='offscreen')
import copy
import json
from pathlib import Path
import tempfile
import threading
import time
import yaml

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_srvs.srv import Trigger, SetBool
from PyQt5 import QtWidgets as W

from piperx_shell_capture.platform_live import LiveStore
from piperx_shell_capture.robot_control import (DriverSafety, StopLatch, joint_plan,
    load_control_config, measured_snapshot, rig_fingerprint)
from piperx_shell_capture.robot_control_ros import ROSControlBridge
from piperx_shell_capture.robot_control_gui import RobotControlPanel

root = Path(tempfile.mkdtemp(prefix='piperx_control_test_'))
cfg = load_control_config(Path(__file__).resolve().parents[1]/'config/robot_control.yaml')
cfg.update(commissioned=True, commissioning_note='SYNTHETIC DOMAIN 88 ONLY', tool_configuration_id='UNIT_TEST_ONLY',
           workspace_min_m=[.1,-.2,.1], workspace_max_m=[.5,.2,.5],pose_root=str(root/'poses'),
           rc3_output_root=str(root/'rc3'),pea_output_root=str(root/'pea'))
latch=StopLatch(root/'stop'); report=dict(simulated=True, ROS_DOMAIN_ID=88, CAN_opened=False,
                                         hardware_validated=False, real_robot_commands_sent=0, checks=[])
sdk_calls=[]
class SDK:
    def electronic_emergency_stop(self):sdk_calls.append('electronic_stop')
    def reset(self):sdk_calls.append('reset')

class SyntheticDriver(Node):
    def __init__(self):
        super().__init__('control_acceptance_fake_driver')
        self.q=[0.,.5,-.5,0.,0.,0.];self.pose=[.3,0,.3,0,0,0,1.];self.gate=False;self.accepted=0;self.holds=0
        self.safety=DriverSafety(SDK(),latch)
        self.jpub=self.create_publisher(JointState,'/right/feedback/joint_states',10)
        self.ppub=self.create_publisher(PoseStamped,'/right/feedback/tcp_pose',10)
        self.spub=self.create_publisher(DiagnosticArray,'/right/feedback/platform_control_state',10)
        self.create_subscription(JointState,'/right/control/move_j',self.move_joint,1)
        self.create_subscription(PoseStamped,'/right/control/move_p',self.move_pose,1)
        self.create_service(SetBool,'/right/control_enable',self.set_gate)
        self.create_service(SetBool,'/right/enable_agx_arm',self.enable)
        self.create_service(Trigger,'/right/platform/emergency_stop',self.stop)
        self.create_service(Trigger,'/right/platform/reset_stop',self.reset)
        self.create_service(Trigger,'/right/platform/hold',self.hold)
        self.create_timer(1/30,self.publish)
    def move_joint(self,msg):
        if self.gate and not latch.read()['latched']:
            assert list(msg.name)==cfg['joint_names'];self.q=list(msg.position);self.accepted+=1
    def move_pose(self,msg):
        if self.gate and not latch.read()['latched']:
            p,q=msg.pose.position,msg.pose.orientation
            self.pose=[p.x,p.y,p.z,q.x,q.y,q.z,q.w];self.accepted+=1
    def set_gate(self,req,res):
        if req.data and latch.read()['latched']:res.success=False;return res
        self.gate=req.data;res.success=True;return res
    def enable(self,req,res):res.success=True;return res
    def stop(self,req,res):
        self.gate=False;res.message=self.safety.emergency_stop();res.success=True;return res
    def reset(self,req,res):
        self.gate=False;res.message=self.safety.reset();res.success=True;return res
    def hold(self,req,res):self.gate=False;self.holds+=1;res.success=True;return res
    def publish(self):
        stamp=self.get_clock().now().to_msg()
        j=JointState();j.header.stamp=stamp;j.name=cfg['joint_names']+['gripper'];j.position=self.q+[.03];j.velocity=[0.]*7
        self.jpub.publish(j)
        p=PoseStamped();p.header.stamp=stamp;p.header.frame_id=cfg['tcp_frame']
        p.pose.position.x,p.pose.position.y,p.pose.position.z=map(float,self.pose[:3])
        p.pose.orientation.x,p.pose.orientation.y,p.pose.orientation.z,p.pose.orientation.w=map(float,self.pose[3:])
        self.ppub.publish(p)
        d=DiagnosticArray();d.header.stamp=stamp;s=DiagnosticStatus();s.name='synthetic_control'
        fields=dict(role='piperx_platform_control_v1',rig_fingerprint=rig_fingerprint(cfg),ready=True,
                    motors_enabled=True,speed_percent=5,fault=False,stop_latched=latch.read()['latched'])
        s.values=[KeyValue(key=k,value=json.dumps(v)) for k,v in fields.items()];d.status=[s];self.spub.publish(d)

rclpy.init();node=SyntheticDriver();ex=SingleThreadedExecutor();ex.add_node(node)
thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
store=LiveStore();bridge=ROSControlBridge(store,cfg,latch)
app=W.QApplication([]);app.setQuitOnLastWindowClosed(False);panel=None
try:
    end=time.monotonic()+6
    while time.monotonic()<end:
        try:
            bridge.assert_driver();break
        except Exception:time.sleep(.05)
    bridge.assert_driver();time.sleep(.3)
    start=bridge.sample()['joints_rad'];target=list(start);target[0]+=.015
    result=bridge.run_joint(joint_plan(cfg,start,target),lambda:False)
    assert result['reached'] and not node.gate and node.q==target
    report['checks'].append('limited joint return confirmed through new measured feedback')
    time.sleep(.4)
    original=list(node.pose);assert bridge.run_cartesian(0,1,lambda:False)['reached']
    assert abs(node.pose[0]-original[0]-.001)<1e-8
    report['checks'].append('Cartesian jog is a 1 mm base-frame increment')
    time.sleep(.4)
    other=node.create_publisher(PoseStamped,'/right/control/move_p',1);time.sleep(.3);holds=node.holds
    try:
        bridge.run_joint(joint_plan(cfg,node.q,node.q),lambda:False)
        raise AssertionError('conflicting publisher accepted')
    except ValueError:pass
    assert node.holds==holds
    node.destroy_publisher(other);time.sleep(.4)
    report['checks'].append('conflicting controller rejected without stopping its motion')
    errors=[];start=list(node.q);target=list(start);target[0]+=.12
    def moving():
        try:bridge.run_joint(joint_plan(cfg,start,target),lambda:False)
        except Exception as exc:errors.append(type(exc).__name__)
    worker=threading.Thread(target=moving);worker.start();time.sleep(.3)
    text=bridge.emergency_stop();worker.join(timeout=5)
    assert not worker.is_alive() and errors and latch.read()['latched'] and sdk_calls==['electronic_stop']
    count=node.accepted;time.sleep(.2);assert node.accepted==count
    bridge.reset_stop();assert sdk_calls==['electronic_stop','reset'] and not node.gate and not latch.read()['latched']
    report['checks'].append('electronic stop preempts return; reset never enables or resumes')
    ui_cfg=copy.deepcopy(cfg);ui_cfg.update(commissioned=False,tool_configuration_id='UNVERIFIED')
    path=root/'ui.yaml';path.write_text(yaml.safe_dump(ui_cfg))
    panel=RobotControlPanel(store,path,offline=True,latch=StopLatch(root/'ui_stop'))
    panel.resize(1250,1000);panel.show();app.processEvents()
    assert not panel.enable_button.isEnabled() and all(not b.isEnabled() for b in panel.motion_buttons)
    panel.save_button.click();assert panel.saved.count()==1
    panel.preview_button.click();assert panel.preview is not None
    panel.stop_button.click();end=time.monotonic()+3
    while panel.jobs and time.monotonic()<end:app.processEvents();time.sleep(.01)
    assert panel.latch.read()['latched'] and not panel.jobs
    panel.grab().save(str(root/'control_ui.png'))
    assert panel.shutdown();panel.close()
    report['checks'].append('UI saves measured pose, previews return and keeps physical controls disabled')
    report.update(passed=True,synthetic_motion_targets=node.accepted,work=str(root),screenshot=str(root/'control_ui.png'))
finally:
    if panel:
        panel.shutdown();panel.close()
    bridge.close();ex.shutdown(timeout_sec=2);thread.join(timeout=3);node.destroy_node();rclpy.try_shutdown()
    (root/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print(json.dumps(report,ensure_ascii=False,indent=2))
