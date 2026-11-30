import copy
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from piperx_shell_capture.robot_control import (load_control_config,validate_joint_test,check_joint_test_target,
    require_manual_commissioning,joint_plan,DriverSafety,StopLatch)

@pytest.fixture
def cfg(tmp_path):
    c=load_control_config(Path(__file__).resolve().parents[1]/'config/robot_control.yaml')
    center=[0.,.7,-1.,.5,0.,0.]
    c.update(control_profile='joint_test',commissioned=True,commissioning_note='SYNTHETIC TEST',
             test_center_rad=center,test_expires_unix=time.time()+600,expected_usb_can_serial='SYNTHETIC',
             tool_configuration_id='original_gripper_FLANGE_reference_joint_test',speed_percent=1,
             max_joint_speed_rad_s=.005,max_joint_accel_rad_s2=.02,workspace_min_m=[.29,-.01,.29],workspace_max_m=[.31,.01,.31],
             pose_root=str(tmp_path/'poses'))
    c['joint_limits_rad']=[[v-math.radians(.25 if i==0 else .05),v+math.radians(.25 if i==0 else .05)] for i,v in enumerate(center)]
    return c


def test_only_small_J1_plans_are_accepted(cfg):
    q=cfg['test_center_rad'];target=list(q);target[0]+=math.radians(.1)
    validate_joint_test(cfg);require_manual_commissioning(cfg)
    plan=joint_plan(cfg,q,target);assert plan['max_speed_rad_s']<=.005
    target=list(q);target[1]+=math.radians(.1)
    with pytest.raises(ValueError):joint_plan(cfg,q,target)
    target=list(q);target[0]+=math.radians(.3)
    with pytest.raises(ValueError):joint_plan(cfg,q,target)


def test_expired_configuration_rejects_targets_and_activation(cfg):
    cfg['test_expires_unix']=time.time()-1
    with pytest.raises(ValueError,match='过期'):require_manual_commissioning(cfg)
    with pytest.raises(ValueError,match='过期'):check_joint_test_target(cfg,cfg['test_center_rad'])


@pytest.mark.parametrize('change',[dict(speed_percent=5),dict(workspace_max_m=[.5,.01,.31]),dict(expected_usb_can_serial=''),dict(tcp_offset_m_rad=[0,0,.1,0,0,0])])
def test_test_profile_cannot_expand_speed_workspace_or_tool(cfg,change):
    cfg.update(change)
    with pytest.raises(ValueError):validate_joint_test(cfg)


def driver_fixture(cfg,tmp_path,stop_confirmed):
    pytest.importorskip('agx_arm_ctrl')
    from piperx_shell_capture.robot_control_driver import PlatformControlDriver
    calls=[]
    class SDK:
        def get_motor_states(self,i):return NS(timestamp=time.time(),msg=NS(velocity=0.))
        def get_arm_status(self):return NS(timestamp=time.time(),msg=NS(arm_status=1 if stop_confirmed else 0))
        def get_joint_angles(self):return NS(timestamp=time.time(),msg=list(cfg['test_center_rad']))
        def get_joint_enable_status(self,i):return True
        def set_speed_percent(self,n):calls.append(('speed',n))
        def move_j(self,q):calls.append(('target',q))
        def reset(self):calls.append(('reset',))
    d=object.__new__(PlatformControlDriver);d.platform_cfg=cfg;d.joint_test=True;d.test_prepared=False
    d.test_enable_primed=False;d.command_lock=threading.RLock();d.control_enabled=False;d.latch=StopLatch(tmp_path/'stop');d.latch.stop()
    d.agx_arm=SDK();d.safety=DriverSafety(d.agx_arm,d.latch);d._check_arm_ready=lambda:True
    return d,calls


def test_reset_loads_current_target_under_confirmed_stop_then_resets(cfg,tmp_path):
    d,calls=driver_fixture(cfg,tmp_path,True);r=NS(success=False,message='')
    d.reset_callback(NS(),r)
    assert r.success and d.test_prepared and not d.control_enabled
    assert calls==[('speed',1),('target',cfg['test_center_rad']),('reset',)]
    assert not d.latch.read()['latched']


def test_reset_does_not_send_mode_target_or_reset_without_hardware_stop(cfg,tmp_path):
    d,calls=driver_fixture(cfg,tmp_path,False);r=NS(success=False,message='')
    d.reset_callback(NS(),r)
    assert not r.success and not d.test_prepared and d.latch.read()['latched'] and calls==[]


def test_backend_rejects_gripper_other_joints_and_cartesian(cfg,tmp_path):
    d,_=driver_fixture(cfg,tmp_path,True)
    assert d._valid_joint_command(NS(name=cfg['joint_names'],position=cfg['test_center_rad']))
    assert not d._valid_joint_command(NS(name=['gripper'],position=[.03]),allow_gripper_only=True)
    q=list(cfg['test_center_rad']);q[1]+=math.radians(.1)
    assert not d._valid_joint_command(NS(name=cfg['joint_names'],position=q))
    # Cartesian callback must return before touching transport/locks in this profile.
    d.command_lock=None;d._move_p_callback(NS())


def test_hold_does_not_send_out_of_range_or_unprepared_target(cfg,tmp_path):
    d,calls=driver_fixture(cfg,tmp_path,True)
    # Unlatched but not prepared is still not allowed to change CAN mode.
    d.latch.clear();d.test_prepared=False
    d.agx_arm.get_joint_angles=lambda:NS(timestamp=time.time(),hz=100,msg=list(cfg['test_center_rad']))
    r=NS(success=False,message='');d.hold_callback(NS(),r)
    assert not r.success and calls==[]
    d.test_prepared=True
    q=list(cfg['test_center_rad']);q[0]+=math.radians(1)
    d.agx_arm.get_joint_angles=lambda:NS(timestamp=time.time(),hz=100,msg=q)
    d.hold_callback(NS(),r)
    assert not r.success and calls==[]


def test_hold_uses_fresh_measured_position_after_preparation(cfg,tmp_path):
    d,calls=driver_fixture(cfg,tmp_path,True);d.latch.clear();d.test_prepared=True
    q=list(cfg['test_center_rad']);q[0]+=math.radians(.1)
    d.agx_arm.get_joint_angles=lambda:NS(timestamp=time.time(),hz=100,msg=q)
    r=NS(success=False,message='');d.hold_callback(NS(),r)
    assert r.success and calls==[('target',q)] and not d.control_enabled


def test_each_test_configuration_has_distinct_driver_fingerprint(cfg):
    from piperx_shell_capture.robot_control import rig_fingerprint
    original=rig_fingerprint(cfg);changed=copy.deepcopy(cfg)
    changed['test_expires_unix']+=1
    assert rig_fingerprint(changed)!=original
    changed=copy.deepcopy(cfg);changed['test_center_rad'][0]+=.0001
    assert rig_fingerprint(changed)!=original


def test_normal_driver_reset_also_preloads_current_pose(cfg,tmp_path):
    cfg=copy.deepcopy(cfg);cfg['control_profile']='manual';cfg['speed_percent']=5
    d,calls=driver_fixture(cfg,tmp_path,True);d.joint_test=False
    r=NS(success=False,message='');d.reset_callback(NS(),r)
    assert r.success and calls==[('speed',5),('target',cfg['test_center_rad']),('reset',)]
    assert not d.control_enabled


def test_enable_reloads_current_hold_target_while_all_motors_disabled(cfg,tmp_path,monkeypatch):
    pytest.importorskip('agx_arm_ctrl')
    from agx_arm_ctrl.agx_arm_ctrl_single_node import AgxArmRosNode
    d,calls=driver_fixture(cfg,tmp_path,True);d.latch.clear();d.test_prepared=True
    d.agx_arm.get_driver_states=lambda i:NS(timestamp=time.time(),msg=NS(foc_status=NS(driver_enable_status=False)))
    def enabled(self,enable,timeout=5):calls.append(('enable',enable));return True
    monkeypatch.setattr(AgxArmRosNode,'_enable_arm',enabled)
    assert d._enable_arm(True)
    assert calls==[('speed',1),('target',cfg['test_center_rad']),('enable',True)]


def test_enable_rejects_partial_enable_without_sending_a_target(cfg,tmp_path,monkeypatch):
    d,calls=driver_fixture(cfg,tmp_path,True);d.latch.clear();d.test_prepared=True
    d.agx_arm.get_driver_states=lambda i:NS(timestamp=time.time(),msg=NS(foc_status=NS(driver_enable_status=i==1)))
    with pytest.raises(ValueError,match='部分关节'):d._enable_arm(True)
    assert calls==[]


def test_enable_rejects_stale_motor_states_without_sending_a_target(cfg,tmp_path):
    from piperx_shell_capture.robot_control import disabled_enable_snapshot
    d,calls=driver_fixture(cfg,tmp_path,True)
    d.agx_arm.get_driver_states=lambda i:NS(timestamp=time.time()-3,msg=NS(foc_status=NS(driver_enable_status=False)))
    with pytest.raises(ValueError,match='新鲜使能'):disabled_enable_snapshot(d.agx_arm,cfg)
    assert calls==[]


def test_feedback_settling_does_not_become_a_new_unselected_joint_target(cfg,tmp_path):
    from piperx_shell_capture.robot_control import check_joint_test_feedback
    cfg['joint_limits_rad']=[[v-math.radians(.25),v+math.radians(.25)] for v in cfg['test_center_rad']]
    d,calls=driver_fixture(cfg,tmp_path,True);d.latch.clear();d.test_prepared=True
    q=list(cfg['test_center_rad']);q[5]-=math.radians(.089)
    check_joint_test_feedback(cfg,q)
    with pytest.raises(ValueError):check_joint_test_target(cfg,q)
    d.agx_arm.get_joint_angles=lambda:NS(timestamp=time.time(),hz=100,msg=q)
    r=NS(success=False,message='');d.hold_callback(NS(),r)
    assert r.success and calls==[('target',cfg['test_center_rad'])]


def test_J1_verification_allows_bounded_nonselected_tracking_error(cfg,tmp_path):
    from piperx_shell_capture.robot_control import execute_joint_plan
    cfg['joint_tracking_tolerance_rad']=math.radians(.12);cfg['return_tolerance_rad']=math.radians(.03)
    q=list(cfg['test_center_rad']);target=list(q);target[0]+=math.radians(.1)
    plan=joint_plan(cfg,q,target)
    class Transport:
        def __init__(self):self.goal=list(q);self.stamp=0
        def sample(self):
            actual=list(self.goal);actual[5]-=math.radians(.089);self.stamp+=1
            return dict(joints_rad=actual,joint_source_timestamp_ns=self.stamp)
        def command_joints(self,value):self.goal=list(value)
        def wait_until(self,*args):pass
    t=Transport();result=execute_joint_plan(t,cfg,plan,StopLatch(tmp_path/'stop'))
    assert result['reached'] and t.goal[1:]==q[1:]


@pytest.fixture
def guided_cfg(cfg):
    from piperx_shell_capture.robot_control import PIPER_X_FACTORY_LIMITS
    cfg.update(dynamic_test_scope=True,joint_test_session='UNIT_TEST_SESSION',
               manufacturer_joint_limits_rad=copy.deepcopy(PIPER_X_FACTORY_LIMITS),test_scope_generation=0,
               test_hold_target_rad=list(cfg['test_center_rad']))
    return cfg


def test_guided_scope_rebases_only_within_manufacturer_limits(guided_cfg):
    from piperx_shell_capture.robot_control import guided_test_scope,sync_guided_scope
    q=[.2,.9,-1.2,.6,.1,.2]
    update=guided_test_scope(guided_cfg,q,[.3,0,.3],123)
    sync_guided_scope(guided_cfg,update)
    assert guided_cfg['test_scope_generation']==123 and guided_cfg['test_center_rad']==q
    assert np.allclose(np.ptp(guided_cfg['joint_limits_rad'],axis=1),math.radians(.5))
    q[2]=.01
    with pytest.raises(ValueError,match='厂家'):guided_test_scope(guided_cfg,q,[.3,0,.3],124)


def test_guided_fingerprint_binds_session_not_explicit_scope_capture(guided_cfg):
    from piperx_shell_capture.robot_control import guided_test_scope,sync_guided_scope,rig_fingerprint
    original=rig_fingerprint(guided_cfg)
    sync_guided_scope(guided_cfg,guided_test_scope(guided_cfg,[.2,.9,-1.2,.6,.1,.2],[.3,0,.3],123))
    assert rig_fingerprint(guided_cfg)==original
    changed=copy.deepcopy(guided_cfg);changed['joint_test_session']='ANOTHER_SESSION'
    assert rig_fingerprint(changed)!=original


def test_guided_scope_cannot_expand_manufacturer_bounds(guided_cfg):
    from piperx_shell_capture.robot_control import guided_test_scope,sync_guided_scope
    s=guided_test_scope(guided_cfg,guided_cfg['test_center_rad'],[.3,0,.3],123)
    s['joint_limits_rad'][0][1]+=1
    with pytest.raises(ValueError):sync_guided_scope(guided_cfg,s)
    guided_cfg['manufacturer_joint_limits_rad'][1][0]=-.1
    with pytest.raises(ValueError):validate_joint_test(guided_cfg)


def test_guided_saved_pose_expires_on_scope_change(guided_cfg,tmp_path):
    from piperx_shell_capture.robot_control import save_pose,read_pose
    guided_cfg['test_scope_generation']=123
    p=save_pose(guided_cfg,'start',dict(joints_rad=guided_cfg['test_center_rad'],tcp_xyz_xyzw=[.3,0,.3,0,0,0,1],frame_verified=True))
    assert len(read_pose(p,guided_cfg))==6
    guided_cfg['test_scope_generation']=124
    with pytest.raises(ValueError,match='起点已更新'):read_pose(p,guided_cfg)


def test_guided_reset_capture_reads_new_stable_pose_without_device_commands(guided_cfg,tmp_path):
    d,calls=driver_fixture(guided_cfg,tmp_path,True)
    q=[.2,.9,-1.2,.6,.1,.2]
    d.agx_arm.get_joint_angles=lambda:NS(timestamp=time.time(),msg=list(q))
    d.agx_arm.get_flange_pose=lambda:NS(timestamp=time.time(),msg=[.3,0,.3,0,0,0])
    d.capture_supported_scope(True)
    assert calls==[] and d.platform_cfg['test_center_rad']==q and d.platform_cfg['test_scope_generation']>0


def test_guided_capture_rejects_motion_without_changing_scope(guided_cfg,tmp_path):
    d,calls=driver_fixture(guided_cfg,tmp_path,True);count=[0]
    def moving():
        count[0]+=1;q=list(guided_cfg['test_center_rad']);q[0]+=.001*count[0]
        return NS(timestamp=time.time(),msg=q)
    d.agx_arm.get_joint_angles=moving
    d.agx_arm.get_flange_pose=lambda:NS(timestamp=time.time(),msg=[.3,0,.3,0,0,0])
    with pytest.raises(ValueError,match='尚未停稳'):d.capture_supported_scope(True)
    assert calls==[] and guided_cfg['test_scope_generation']==0


def test_guided_return_rejects_preview_from_before_a_recapture(guided_cfg,tmp_path):
    from piperx_shell_capture.robot_control import execute_joint_plan
    q=list(guided_cfg['test_center_rad']);target=list(q);target[0]+=math.radians(.1)
    plan=joint_plan(guided_cfg,q,target)
    calls=[]
    transport=NS(sample=lambda:dict(joints_rad=q),command_joints=lambda value:calls.append(value))
    guided_cfg['test_scope_generation']+=1
    with pytest.raises(ValueError,match='重新生成'):execute_joint_plan(transport,guided_cfg,plan,StopLatch(tmp_path/'stop'))
    assert calls==[]


def test_guided_repeat_enable_does_not_wait_for_a_new_capture(guided_cfg):
    from piperx_shell_capture.robot_control_ros import ROSControlBridge
    bridge=object.__new__(ROSControlBridge);bridge.cfg=guided_cfg
    calls=[]
    bridge.assert_driver=lambda **kwargs:None
    bridge.driver_state=lambda:dict(motors_enabled=True)
    bridge.call=lambda *args,**kwargs:calls.append(args) or 'enabled'
    bridge.wait_scope=lambda *args,**kwargs:pytest.fail('an already enabled hold must not be recaptured')
    assert bridge.set_enabled(True)=='enabled'
    assert calls==[('gate',False),('enable',True)]
