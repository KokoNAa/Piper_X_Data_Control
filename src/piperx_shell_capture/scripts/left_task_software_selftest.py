#!/usr/bin/env python3
"""Exercise the new task in an isolated synthetic ROS/UI session; no CAN or motion publishers."""
import os
os.environ.update(ROS_DOMAIN_ID='88',ROS_LOCALHOST_ONLY='1',QT_QPA_PLATFORM='offscreen')
import hashlib
import json
from pathlib import Path
import tempfile
import threading
import time

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState,Image
from geometry_msgs.msg import PoseStamped
from PyQt5 import QtWidgets as W

from piperx_shell_capture.pea import load_pea_config
from piperx_shell_capture.pea_tasks import LEFT,STACK,PROFILES,LEFT_MANUAL_PROTOCOL
from piperx_shell_capture.pea_gui import PeaPanel
from piperx_shell_capture.platform_live import LiveStore,ROSReader

source=Path(__file__).resolve().parents[1];root=Path(tempfile.mkdtemp(prefix='pea_left_acceptance_'))
cfg=load_pea_config(source/'config/pea_hardware.yaml')
cfg.update(simulated=True,output_root=str(root/'hardware'),simulation_root=str(root/'simulation'),rc3_output_root=str(root/'rc3'))
cfg['streams']={k:dict(v,topic='/pea_mock/left_task/'+k) for k,v in cfg['streams'].items()}
cfg['tcp_frame']='pea_mock/base_link'
path=root/'config.yaml';path.write_text(yaml.safe_dump(cfg))
oldroot=Path(cfg['simulation_root']);old=(oldroot/'legacy_stack');old.mkdir(parents=True)
legacy=dict(schema='piperx.pea.episode.v1',purpose='demonstration',condition='nominal',method='baseline',
            layout='old_layout',pair='old_pair',repeat=1,outcome='success',status='complete',simulated=True,config=cfg)
oldfile=old/'episode.json';oldfile.write_text(json.dumps(legacy));oldhash=hashlib.sha256(oldfile.read_bytes()).hexdigest()
report=dict(simulated=True,hardware_validated=False,CAN_opened=False,real_robot_commands_sent=0,checks=[])
app=W.QApplication([]);app.setQuitOnLastWindowClosed(False)
store=LiveStore();reader=ROSReader(cfg,store)
node=rclpy.create_node('left_task_synthetic_source');ex=SingleThreadedExecutor();ex.add_node(node)
thread=threading.Thread(target=ex.spin,daemon=True);thread.start()
pubs={}
for key,kind in [('joints',JointState),('tcp',PoseStamped),('fixed_rgb',Image),('right_rgb',Image)]:
    pubs[key]=node.create_publisher(kind,cfg['streams'][key]['topic'],10)
pixels=np.full((120,160,3),120,np.uint8);pixels[52:68,112:128]=[0,220,0];pixels[52:68,60:76]=[220,0,0]
stop=threading.Event()
def publish():
    deadline=time.monotonic()
    while not stop.is_set():
        stamp=node.get_clock().now().to_msg()
        j=JointState();j.header.stamp=stamp;j.name=cfg['joint_names']+['gripper'];j.position=[0.]*6+[.03];j.velocity=[0.]*7;pubs['joints'].publish(j)
        p=PoseStamped();p.header.stamp=stamp;p.header.frame_id=cfg['tcp_frame'];p.pose.position.x=.3;p.pose.position.z=.3;p.pose.orientation.w=1.;pubs['tcp'].publish(p)
        for key in ('fixed_rgb','right_rgb'):
            m=Image();m.header.stamp=stamp;m.header.frame_id=key;m.width=160;m.height=120;m.step=480;m.encoding='rgb8';m.data=pixels.tobytes();pubs[key].publish(m)
        deadline+=1/30
        stop.wait(max(0,deadline-time.monotonic()))
publisher=threading.Thread(target=publish,daemon=True);publisher.start()
panel=PeaPanel(store,config_path=path);panel.resize(1350,1200);panel.show()

def pump(predicate,timeout=15):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        app.processEvents();time.sleep(.02)
        if predicate():return
    streams={key:{k:v for k,v in item.items() if k!='msg'} for key,item in store.snapshot().items()}
    raise RuntimeError('UI timeout: '+panel.result.text()+' '+panel.console.toPlainText()[-1800:]+' streams='+repr(streams))

try:
    pump(lambda:all(store.snapshot().get(k,{}).get('hz',0)>=20 for k in ('joints','tcp','fixed_rgb','right_rgb')))
    assert panel.history.rowCount()==1
    panel.task_choice.setCurrentIndex(panel.task_choice.findData(LEFT));panel.refresh()
    assert panel.cfg['instruction']==PROFILES[LEFT]['instruction'] and panel.history.rowCount()==0
    raw_before=bytes(store.snapshot()['fixed_rgb']['msg'].data)
    assert panel.start_button.isEnabled() and not hasattr(panel,'region_button')
    assert 'placement_region' not in panel.fields()
    assert raw_before==bytes(store.snapshot()['fixed_rgb']['msg'].data)
    assert panel.cfg['output_root'].endswith('hardware_left')
    report['checks'].append('left task starts without center/region annotation and leaves raw RGB unchanged')
    panel.make_plan();assert len(panel.plan_rows)==60 and all(r['task_id']==LEFT for r in panel.plan_rows)
    assert panel.purpose.currentData()=='demonstration' and panel.method.currentData()=='baseline'
    # Keep demonstration mode; generated plans do not silently change the selected purpose.
    panel.start_button.click();pump(lambda:panel.meta is not None and not panel.pending)
    assert not panel.task_choice.isEnabled()
    for event in ('scene_ready','execute_start','release'):
        panel.mark_event();pump(lambda:len(panel.meta['events'])==('scene_ready','execute_start','release').index(event)+1 and not panel.pending)
    panel.send(dict(action='event',event='task_complete'));pump(lambda:not panel.pending)
    assert len(panel.meta['events'])==3
    time.sleep(3.05);panel.send(dict(action='event',event='task_complete'))
    pump(lambda:len(panel.meta['events'])==4 and not panel.pending)
    panel.refresh();assert not panel.success_button.isEnabled()
    panel.send(dict(action='finish',outcome='success',success_evidence={}))
    pump(lambda:not panel.pending);assert panel.recording() and '成功前请确认' in panel.result.text()
    for check in panel.evidence_checks.values():check.setChecked(True)
    panel.refresh();assert panel.success_button.isEnabled()
    episode=Path(panel.path);panel.success_button.click();pump(lambda:not panel.recording())
    meta=json.loads((episode/'episode.json').read_text())
    assert meta['task_id']==LEFT and meta['instruction']==PROFILES[LEFT]['instruction']
    assert meta['outcome']=='success' and meta['simulated']
    assert meta['success_evidence']==dict(red_lifted=True,red_left_of_green=True,green_unchanged=True)
    assert meta['success_protocol']==LEFT_MANUAL_PROTOCOL and 'placement_region' not in meta
    assert not (episode/'placement_reference.png').exists() and (episode/'checksums.json').exists()
    assert episode.parent==Path(cfg['simulation_root']+'_left')
    report['checks'].append('recording retains task metadata, timed stages and three manual confirmations without ROI files')
    panel.scan();panel.refresh();assert panel.history.rowCount()==1 and panel.task_choice.isEnabled()
    panel.grab().save(str(root/'left_task_ui.png'))
    panel.task_choice.setCurrentIndex(panel.task_choice.findData(STACK));panel.scan()
    assert panel.history.rowCount()==1 and panel.cfg['output_root']==cfg['output_root']
    assert hashlib.sha256(oldfile.read_bytes()).hexdigest()==oldhash
    assert node.count_publishers('/right/control/move_p')==0 and node.count_publishers('/right/control/joint_states')==0
    report['checks'].append('switching back preserves legacy stack bytes/history and separates new task records')
    report.update(passed=True,work=str(root),screenshot=str(root/'left_task_ui.png'))
finally:
    if panel.recording():
        panel.abort()
        try:pump(lambda:not panel.recording())
        except Exception:pass
    panel.timer.stop();panel.close()
    stop.set();publisher.join(timeout=2)
    ex.shutdown(timeout_sec=2);thread.join(timeout=3);node.destroy_node();reader.close()
    (root/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print(json.dumps(report,ensure_ascii=False,indent=2))
