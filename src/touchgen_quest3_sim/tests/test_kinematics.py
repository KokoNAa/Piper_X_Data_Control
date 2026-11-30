import unittest
import numpy as np
from scipy.spatial.transform import Rotation as R
from touchgen_quest3_sim.kinematics import Arm, Simulator, HOME, C, converted_pose, filtered_target


def packet(seq, position=(0., 1., -.3), grip=0., trigger=0., valid=True, both=False, calibrate=False, quaternion=None):
    buttons = [{'value':trigger,'pressed':trigger>.5},{'value':grip,'pressed':grip>.5}]
    buttons += [{'value':0.,'pressed':False} for _ in range(4)]
    buttons[4] = {'value':float(calibrate),'pressed':calibrate}
    result = {'source':'quest_webxr','session_id':'unit-test','seq':seq,'hands':{
        'left': {'valid':valid,'mapping':'xr-standard','position':list(position),'quaternion':quaternion or [0.,0.,0.,1.],
                 'profiles':['meta-quest-touch-plus'], 'buttons':buttons,
                 'axes':[0.,0.,0.,0.]}}}
    if both:
        import copy
        result['hands']['right'] = copy.deepcopy(result['hands']['left'])
        result['hands']['right']['buttons'][4] = {'value':0.,'pressed':False}
    return result


class ModelTests(unittest.TestCase):
    def test_coordinate_conversion(self):
        transform=converted_pose({'position':[1,2,3],'quaternion':[0,0,0,1]})
        np.testing.assert_allclose(transform[:3,3],[-3,-1,2])
        np.testing.assert_allclose(transform[:3,:3],np.eye(3))

    def test_inverse_kinematics_on_reachable_pose(self):
        arm=Arm()
        wanted=HOME+np.array([.1,.08,-.08,.04,.06,-.03])
        target=arm.fk(wanted)[0]
        solved=arm.solve(target,HOME,iterations=100)
        actual=arm.fk(solved)[0]
        self.assertLess(np.linalg.norm(actual[:3,3]-target[:3,3]),.001)
        self.assertTrue(np.all(solved>=arm.limits[:,0]))
        self.assertTrue(np.all(solved<=arm.limits[:,1]))

    def test_clutch_release_reanchor_and_timeout(self):
        sim=Simulator()
        sim.ingest(packet(0),now=.9)
        sim.ingest(packet(1,grip=1.),now=1.)
        sim.ingest(packet(2,position=(.03,1.02,-.34),grip=1.),now=1.01)
        for _ in range(15):sim.tick(now=1.1,dt=1/30)
        self.assertGreater(np.linalg.norm(sim.hands['left']['q']-HOME),.01)
        sim.ingest(packet(3,position=(.03,1.02,-.34),grip=0.),now=1.2)
        held=sim.hands['left']['q'].copy()
        sim.ingest(packet(4,position=(1.,1.,1.),grip=0.),now=1.3)
        sim.tick(now=1.3)
        np.testing.assert_allclose(sim.hands['left']['q'],held)
        sim.ingest(packet(5,position=(1.,1.,1.),grip=1.),now=1.4)
        sim.tick(now=1.4)
        np.testing.assert_allclose(sim.hands['left']['q'],held,atol=.001)
        sim.tick(now=2.)
        self.assertFalse(sim.hands['left']['grip'])
        np.testing.assert_allclose(sim.hands['left']['q'],held,atol=.001)

    def test_invalid_input_rejected(self):
        sim=Simulator()
        with self.assertRaises(ValueError):sim.ingest({'source':'synthetic'})
        data=packet(0);data['hands']['left']['quaternion']=[0.,0.,0.,0.]
        with self.assertRaises(ValueError):sim.ingest(data)

    def test_hand_tracking_cannot_drive_controller_simulation(self):
        sim=Simulator()
        data=packet(0,grip=1.)
        data['hands']['left']['profiles']=['meta-fixed-hand','generic-hand-select']
        sim.ingest(data,now=1.)
        sim.tick(now=1.1)
        self.assertEqual(sim.hands['left']['input_kind'],'hand_tracking')
        self.assertFalse(sim.hands['left']['valid'])
        self.assertFalse(sim.hands['left']['grip'])
        np.testing.assert_allclose(sim.hands['left']['q'],HOME)

    def test_calibration_maps_red_x_to_forward_for_both_arms(self):
        sim=Simulator()
        sim.ingest(packet(0,both=True,calibrate=True),now=1.)
        self.assertTrue(sim.calibration['calibrated'])
        self.assertAlmostEqual(sim.calibration['yaw_deg'],90.)
        sim.ingest(packet(1,both=True),now=1.01)
        sim.ingest(packet(2,both=True,grip=1.),now=1.02)
        origins={side:hand['desired'].copy() for side,hand in sim.hands.items()}
        sim.ingest(packet(3,position=(.06,1.,-.3),both=True,grip=1.),now=1.03)
        for side,hand in sim.hands.items():
            np.testing.assert_allclose(hand['desired'][:3,3]-origins[side][:3,3],[.03,0,0],atol=1e-10)
        # Rotation uses the same calibrated basis as translation.
        q=R.from_rotvec([.1,0,0]).as_quat().tolist()
        sim.ingest(packet(4,both=True,grip=1.,quaternion=q),now=1.04)
        for side,hand in sim.hands.items():
            rv=R.from_matrix(hand['desired'][:3,:3]@origins[side][:3,:3].T).as_rotvec()
            np.testing.assert_allclose(rv,[.07,0,0],atol=1e-10)

    def test_calibration_rejects_active_grip_and_vertical_axis(self):
        sim=Simulator()
        sim.ingest(packet(0,both=True),now=1.)
        sim.ingest(packet(1,both=True,calibrate=True,grip=1.),now=1.01)
        self.assertFalse(sim.calibration['calibrated'])
        self.assertIn('松开',sim.calibration['message'])
        sim.ingest(packet(2,both=True),now=1.02)
        q=R.from_euler('z',90,degrees=True).as_quat().tolist()
        sim.ingest(packet(3,both=True,calibrate=True,quaternion=q),now=1.03)
        self.assertFalse(sim.calibration['calibrated'])
        self.assertIn('竖直',sim.calibration['message'])
        for hand in sim.hands.values():np.testing.assert_allclose(hand['q'],HOME)

    def test_calibration_at_multiple_horizontal_headings(self):
        for heading in (-140.,-35.,60.,170.):
            with self.subTest(heading=heading):
                sim=Simulator()
                rotation=R.from_euler('y',heading,degrees=True)
                q=rotation.as_quat().tolist()
                sim.ingest(packet(0,both=True,calibrate=True,quaternion=q),now=1.)
                sim.ingest(packet(1,both=True,quaternion=q),now=1.01)
                sim.ingest(packet(2,both=True,grip=1.,quaternion=q),now=1.02)
                origins={s:h['desired'].copy() for s,h in sim.hands.items()}
                p=np.array([0.,1.,-.3])+.05*rotation.apply([1.,0.,0.])
                sim.ingest(packet(3,position=p.tolist(),both=True,grip=1.,quaternion=q),now=1.03)
                for side,hand in sim.hands.items():
                    np.testing.assert_allclose(hand['desired'][:3,3]-origins[side][:3,3],[.025,0,0],atol=1e-10)

    def test_calibration_rising_edge_and_reference_reset(self):
        sim=Simulator()
        sim.ingest(packet(0,both=True,calibrate=True),now=1.)
        sim.ingest(packet(1,both=True,calibrate=True),now=1.01)
        self.assertEqual(sim.calibration['count'],1)
        data=packet(2,both=True);data['reference_id']=1
        sim.ingest(data,now=1.02)
        self.assertFalse(sim.calibration['calibrated'])
        self.assertEqual(sim.yaw,0.)

    def test_filter_rejects_jitter_and_limits_cartesian_speed(self):
        current=np.eye(4);desired=np.eye(4)
        desired[:3,3]=[.001,0,0]
        desired[:3,:3]=R.from_euler('z',.5,degrees=True).as_matrix()
        np.testing.assert_allclose(filtered_target(current,desired,1/30),current)
        desired[:3,3]=[1,0,0]
        desired[:3,:3]=R.from_euler('z',90,degrees=True).as_matrix()
        result=filtered_target(current,desired,1/30)
        self.assertLessEqual(np.linalg.norm(result[:3,3]),.18/30+1e-10)
        self.assertLessEqual(np.linalg.norm(R.from_matrix(result[:3,:3]).as_rotvec()),1.2/30+1e-10)

    def test_filter_uses_rotation_shortest_path_across_pi(self):
        a=np.eye(4);b=np.eye(4)
        a[:3,:3]=R.from_euler('z',179,degrees=True).as_matrix()
        b[:3,:3]=R.from_euler('z',-179,degrees=True).as_matrix()
        result=filtered_target(a,b,1/30)
        step=R.from_matrix(result[:3,:3]@a[:3,:3].T).as_rotvec()
        self.assertGreater(step[2],0.)
        self.assertLess(np.linalg.norm(step),np.deg2rad(2.))

    def test_filter_time_normalization(self):
        current=np.eye(4);desired=np.eye(4);desired[0,3]=.01
        one=filtered_target(current,desired,1/30)
        two=filtered_target(filtered_target(current,desired,1/60),desired,1/60)
        np.testing.assert_allclose(one,two,atol=1e-10)

    def test_timeout_freezes_and_requires_release_before_resume(self):
        sim=Simulator()
        sim.ingest(packet(0,both=True),now=1.)
        sim.ingest(packet(1,both=True,grip=1.,trigger=1.),now=1.01)
        sim.ingest(packet(2,both=True,grip=1.,trigger=1.,position=(.03,1.,-.3)),now=1.02)
        sim.tick(now=1.03,dt=1/30)
        held=[(h['q'].copy(),h['opening']) for h in sim.hands.values()]
        sim.tick(now=2.,dt=1/30)
        self.assertEqual(sim.snapshot(now=2.)['hands']['left']['status'],'stale')
        sim.ingest(packet(3,both=True,grip=1.,position=(.5,1.,-.3)),now=2.01)
        sim.tick(now=2.01,dt=1/30)
        for (q,opening),hand in zip(held,sim.hands.values()):
            np.testing.assert_allclose(hand['q'],q)
            self.assertFalse(hand['grip'])
        self.assertEqual(sim.snapshot(now=2.01)['hands']['left']['status'],'release_required')
        sim.ingest(packet(4,both=True),now=2.02)
        self.assertEqual(sim.snapshot(now=2.02)['hands']['left']['status'],'ready')

    def test_status_distinguishes_hand_tracking_and_pose_loss(self):
        sim=Simulator()
        data=packet(0,both=True)
        data['hands']['left']['profiles']=['meta-fixed-hand']
        sim.ingest(data,now=1.)
        self.assertEqual(sim.snapshot(now=1.)['hands']['left']['status'],'hand_tracking')
        self.assertEqual(sim.snapshot(now=1.)['hands']['right']['status'],'ready')
        sim.ingest(packet(1,valid=False),now=1.01)
        self.assertFalse(sim.snapshot(now=1.01)['hands']['left']['valid'])

    def test_simulation_replay_cannot_enter_live_simulator(self):
        data=packet(0);data['source']='synthetic_regression'
        with self.assertRaises(ValueError):Simulator().ingest(data)
        sim=Simulator(expected_source='synthetic_regression')
        sim.ingest(data)
        self.assertEqual(sim.snapshot()['source'],'synthetic_regression')


if __name__=='__main__':
    unittest.main()
