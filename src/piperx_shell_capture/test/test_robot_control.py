import copy
import json
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from piperx_shell_capture.robot_control import (DriverSafety, StopLatch, execute_joint_plan,
    joint_plan, load_control_config, manual_motion_lock, measured_snapshot, read_pose, save_pose)


@pytest.fixture
def cfg(tmp_path):
    c = load_control_config(Path(__file__).resolve().parents[1]/'config/robot_control.yaml')
    c.update(pose_root=str(tmp_path/'poses'), rc3_output_root=str(tmp_path/'rc3'), pea_output_root=str(tmp_path/'pea'))
    return c


def commissioned(c):
    c = copy.deepcopy(c)
    c.update(commissioned=True, commissioning_note='TEST TRANSPORT ONLY', tool_configuration_id='TEST_FIXTURE',
             workspace_min_m=[.1,-.2,.1], workspace_max_m=[.5,.2,.5])
    return c


def snapshot():
    return dict(joints_rad=[0,.5,-.5,0,0,0],tcp_xyz_xyzw=[.3,0,.3,0,0,0,1],
                gripper_width_m=.03,joint_source_timestamp_ns=1,tcp_source_timestamp_ns=1)


def test_stop_latch_generation_prevents_resume_after_fast_reset(tmp_path):
    latch=StopLatch(tmp_path/'stop');generation=latch.check()
    latch.stop();assert latch.read()['latched']
    with pytest.raises(InterruptedError):latch.check()
    latch.clear();assert not latch.read()['latched']
    with pytest.raises(InterruptedError):latch.check(generation)
    (latch.root/'stop.json').write_text('broken')
    assert latch.read()['latched']


def test_electronic_stop_and_reset_never_home_or_enable(tmp_path):
    calls=[]
    class Device:
        def electronic_emergency_stop(self):calls.append('electronic_stop')
        def reset(self):calls.append('reset')
    latch=StopLatch(tmp_path/'stop');driver=DriverSafety(Device(),latch)
    driver.emergency_stop();assert calls==['electronic_stop'] and latch.read()['latched'] and not driver.gate
    driver.reset();assert calls==['electronic_stop','reset'] and not latch.read()['latched'] and not driver.gate


def test_saved_pose_is_measured_immutable_and_rig_bound(cfg):
    p=save_pose(cfg,'start',snapshot());q=save_pose(cfg,'start',snapshot())
    assert p!=q and json.loads(p.read_text())['restore_gripper'] is False
    np.testing.assert_allclose(read_pose(p,cfg),snapshot()['joints_rad'])
    changed=copy.deepcopy(cfg);changed['tool_configuration_id']='different_tool'
    with pytest.raises(ValueError,match='不匹配'):read_pose(p,changed)
    with pytest.raises(ValueError):save_pose(cfg,'../bad',snapshot())


def test_joint_return_velocity_accel_limits_and_no_wrap(cfg):
    start=snapshot()['joints_rad'];target=np.array(start)+[.3,0,0,0,0,0]
    p=joint_plan(cfg,start,target)
    assert p['max_speed_rad_s']<=cfg['max_joint_speed_rad_s']+1e-10
    assert p['max_accel_rad_s2']<=cfg['max_joint_accel_rad_s2']+1e-10
    np.testing.assert_allclose(p['positions_rad'][0],start)
    np.testing.assert_allclose(p['positions_rad'][-1],target)
    assert p['gripper']=='unchanged' and not p['collision_checked']
    with pytest.raises(ValueError,match='limits'):joint_plan(cfg,start,[100]*6)


class Transport:
    def __init__(self):self.s=snapshot();self.commands=[];self.stamp=1
    def sample(self):
        self.stamp+=1
        return dict(self.s,joint_source_timestamp_ns=self.stamp)
    def command_joints(self,q):self.commands.append(q);self.s['joints_rad']=q
    def wait_until(self,deadline,cancelled):pass


def test_return_completion_and_start_change_guard(cfg,tmp_path):
    cfg=commissioned(cfg);t=Transport();latch=StopLatch(tmp_path/'stop')
    target=np.array(t.s['joints_rad'])+[.03,0,0,0,0,0]
    plan=joint_plan(cfg,t.s['joints_rad'],target)
    assert execute_joint_plan(t,cfg,plan,latch)['reached']
    np.testing.assert_allclose(t.commands[-1],target)
    stale=Transport();stale.s['joints_rad']=[.2,.5,-.5,0,0,0]
    with pytest.raises(ValueError,match='起点已变化'):execute_joint_plan(stale,cfg,plan,latch)
    assert not stale.commands


def test_stopped_cancelled_and_uncommissioned_send_no_targets(cfg,tmp_path):
    t=Transport();p=joint_plan(cfg,t.s['joints_rad'],t.s['joints_rad']);latch=StopLatch(tmp_path/'stop')
    with pytest.raises(ValueError,match='未验收'):execute_joint_plan(t,cfg,p,latch)
    c=commissioned(cfg);latch.stop()
    with pytest.raises(InterruptedError):execute_joint_plan(t,c,p,latch)
    latch.clear()
    with pytest.raises(InterruptedError):execute_joint_plan(t,c,p,latch,cancelled=lambda:True)
    assert not t.commands


def test_capture_lock_prevents_manual_motion(cfg):
    import fcntl
    root=Path(cfg['rc3_output_root']);root.mkdir()
    with (root/'.capture.lock').open('a') as held:
        fcntl.flock(held.fileno(),fcntl.LOCK_EX)
        with pytest.raises(ValueError,match='capture is active'):
            with manual_motion_lock(cfg):pass


def test_position_save_requires_fresh_actual_feedback(cfg):
    stamp=NS(sec=1,nanosec=0)
    j=NS(name=cfg['joint_names']+['gripper'],position=snapshot()['joints_rad']+[.03],velocity=[0]*7,header=NS(stamp=stamp))
    pose=NS(position=NS(x=.3,y=0,z=.3),orientation=NS(x=0,y=0,z=0,w=1))
    tcp=NS(header=NS(stamp=stamp,frame_id=cfg['tcp_frame']),pose=pose)
    items=dict(joints=dict(fresh=True,age=.01,msg=j),tcp=dict(fresh=True,age=.01,msg=tcp))
    store=NS(snapshot=lambda:items)
    s=measured_snapshot(store,cfg);assert s['gripper_width_m']==.03
    items['tcp']['age']=5
    with pytest.raises(ValueError,match='实测'):measured_snapshot(store,cfg)


def test_driver_refuses_uncommissioned_start_before_ros_or_can(cfg,tmp_path,monkeypatch):
    pytest.importorskip('agx_arm_ctrl')
    import yaml
    from piperx_shell_capture import robot_control_driver as driver
    path=tmp_path/'control.yaml';path.write_text(yaml.safe_dump(cfg))
    def forbidden(*args,**kwargs):raise AssertionError('ROS/CAN initialization was attempted')
    monkeypatch.setattr(driver.rclpy,'init',forbidden)
    monkeypatch.setattr(driver.PlatformControlDriver,'__init__',forbidden)
    with pytest.raises(ValueError,match='未验收'):driver.main(['--config',str(path)])


def test_driver_rejects_partial_joint_targets_instead_of_zero_filling(cfg):
    pytest.importorskip('agx_arm_ctrl')
    from piperx_shell_capture.robot_control_driver import PlatformControlDriver
    driver=object.__new__(PlatformControlDriver);driver.platform_cfg=cfg
    assert not driver._valid_joint_command(NS(name=['joint1'],position=[.1]))
    assert driver._valid_joint_command(NS(name=cfg['joint_names'],position=snapshot()['joints_rad']))
    assert not driver._valid_joint_command(NS(name=cfg['joint_names'],position=[float('nan')]*6))
    assert driver._valid_joint_command(NS(name=['gripper'],position=[.03]),allow_gripper_only=True)


def test_connection_wrapper_refuses_to_restart_new_control_driver(monkeypatch):
    import importlib.util
    path=Path(__file__).resolve().parents[1]/'scripts/connect_collection_devices.py'
    spec=importlib.util.spec_from_file_location('connection_guard_under_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module,'processes',lambda:[(123,['python3','-m','piperx_shell_capture.robot_control_driver'])])
    with pytest.raises(module.ConnectionError,match='其他机械臂控制驱动'):
        module.safe_processes(path.parent)
