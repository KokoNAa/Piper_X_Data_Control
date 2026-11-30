#!/usr/bin/env python3
"""Exercise ROS recording/export/replay using synthetic-only local topics."""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

source = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('--task', choices=['shell', 'rc3'], default='shell')
task = parser.parse_args().task
domain = '88' if task == 'rc3' else '87'
prefix = f'/{task}_mock/'
event_topic = f'/{task}_capture/events'
target = 'red' if task == 'rc3' else 'left'
layout_flags = ['--layout-colors', 'red', 'green', 'blue'] if task == 'rc3' else []
stamp = time.strftime('%Y%m%dT%H%M%S')
root = Path.home() / 'agx_arm_ws/logs' / f'{task}_capture_software_test_{stamp}'
root.mkdir(parents=True, exist_ok=False)
env = dict(os.environ, ROS_DOMAIN_ID=domain, ROS_LOCALHOST_ONLY='1', PYTHONDONTWRITEBYTECODE='1',
           PYTHONPATH=str(source) + os.pathsep + os.environ.get('PYTHONPATH', ''))
base = [sys.executable, '-B', '-m', 'piperx_shell_capture.' + ('rc3' if task == 'rc3' else 'cli')]
results = []


def run(name, args, expected=0, timeout=40):
    p = subprocess.run(args, env=env, text=True, capture_output=True, timeout=timeout)
    (root / (name + '.log')).write_text(p.stdout + '\nSTDERR:\n' + p.stderr)
    results.append({'name': name, 'code': p.returncode, 'expected': expected, 'passed': p.returncode == expected})
    print(name, p.returncode, flush=True)
    if p.returncode != expected:
        raise RuntimeError(f'{name}: {p.stdout[-2000:]} {p.stderr[-2000:]}')
    return p


mock = None
try:
    run('unit_tests', [sys.executable, '-B', '-m', 'pytest', '-q', '-p', 'no:cacheprovider', str(source/'test')])
    config = root/'mock.yaml'
    run('mock_config', base+['init-config', str(config), '--mock', '--output-root', str(root/'data')])
    cmd = base+['--config', str(config)]
    mocklog = (root/'mock_source.log').open('w')
    mock = subprocess.Popen(cmd+['mock', '--target', target], env=env, stdout=mocklog, stderr=subprocess.STDOUT)
    time.sleep(2)
    if mock.poll() is not None:
        raise RuntimeError('mock publisher failed')
    run('topic_preflight', cmd+['doctor', '--seconds', '2'])
    recording = cmd+['record']+layout_flags
    run('record', recording+['--layout', 'mock_layout', '--group', 'mock_group', '--target', target,
                      '--episode', 'synthetic_episode', '--operator', 'software_test', '--auto-mock'])
    episode = root/'data/synthetic_episode'
    run('inspect', base+['inspect', str(episode)])
    run('export', base+['export', str(episode)])
    run('replay_preview', cmd+['replay', str(episode), '--output', str(root/'replay_plan.json')])
    # This command talks ONLY to /shell_mock/ on domain 87. No physical driver exists here.
    run('mock_replay', cmd+['replay', str(episode), '--execute'])
    run('replay_event_id_required', cmd+['replay', str(episode), '--execute','--wait-for-execute'], expected=2)
    run('duplicate_episode_refused', recording+['--layout', 'mock_layout', '--group', 'mock_group',
                                        '--target', target, '--episode', 'duplicate', '--auto-mock'], expected=2)
    run('split_leakage_refused', recording+['--layout', 'mock_layout', '--group', 'new_group',
                                    '--target', target, '--split', 'test', '--auto-mock'], expected=2)
    if task == 'rc3':
        run('mapping_change_refused', cmd+['record','--layout-colors','blue','red','green',
            '--layout','mock_layout','--group','another_group','--target','blue','--auto-mock'],expected=2)
        plan_path = root/'plan.jsonl'
        run('collection_plan', base+['plan',str(plan_path),'--layouts','1'])
        run('record_plan', cmd+['record-plan',str(plan_path),'--trial','1',
                               '--episode','planned_episode','--auto-mock'])
        planned_meta=json.loads((root/'data/planned_episode/episode.json').read_text())
        assert planned_meta['collection_plan']['trial'] == 1
        assert planned_meta['task']=='PiperX-RC3-Touch-v1'
        run('native_replay_record', recording+['--layout','native_layout','--group','native_group',
            '--target',target,'--episode','native_episode','--mode','native_replay','--auto-mock'])
        native_episode=root/'data/native_episode'
        native_meta=json.loads((native_episode/'episode.json').read_text())
        native_quality=json.loads((native_episode/'quality.json').read_text())
        assert native_meta['execution_source']=='robot_teach_button_replay'
        assert native_meta['action_provenance']=='measured_trajectory'
        assert native_quality['data_quality_pass'] and not native_quality['training_candidate']
        assert native_quality['streams']['command']['messages']==0
        run('native_replay_export', base+['export',str(native_episode)])
        run('staged_record', recording+['--layout','staged_layout','--group','staged_group',
            '--target',target,'--episode','staged_episode','--mode','native_replay',
            '--teach-after-choices','--defer-contact-annotation','--auto-mock'])
        staged_episode=root/'data/staged_episode'
        staged_quality=json.loads((staged_episode/'quality.json').read_text())
        assert staged_quality['annotation_pending'] and not staged_quality['training_candidate']
        run('pending_export_refused',base+['export',str(staged_episode)],expected=2)
        sys.path.insert(0,str(source))
        from piperx_shell_capture.annotations import frame_index,frame_reference,save_review,load_episode_metadata
        from piperx_shell_capture.core import sha256
        staged_meta=load_episode_metadata(staged_episode)
        ev={e['event']:e['monotonic_ns'] for e in staged_meta['events']}
        frames=frame_index(staged_episode)['fixed_rgb']
        pick=lambda dt:frame_reference(next(r for r in frames if r['receive_monotonic_ns']>=ev['execute_start']+int(dt*1e9)))
        fingerprints={name:sha256(staged_episode/name) for name in ['episode.json','index.jsonl','checksums.json']}
        reviewed=save_review(staged_episode,dict(annotator='SYNTHETIC_SOFTWARE_TEST_ONLY',outcome='success',
            touched_target=target,both_views_reviewed=True,contact_and_hold_visible=True,no_other_contact=True,
            frames={'first_contact':pick(.4),'task_complete':pick(1.2)},synthetic_test_labels=True))
        assert reviewed['data_quality_pass'] and not reviewed['training_candidate']
        assert all(sha256(staged_episode/name)==digest for name,digest in fingerprints.items())
        run('staged_export',base+['export',str(staged_episode)])
        exported_frames=json.loads((staged_episode/'export_10hz_h4/frames.json').read_text())
        for view,items in exported_frames.items():
            assert any(ev['cue_start']<=r['receive_monotonic_ns']<ev['cue_end'] for r in items)
            assert not any(ev['teaching_start']<=r['receive_monotonic_ns']<ev['execute_ready'] for r in items)
        prep=[]
        for line in (staged_episode/'index.jsonl').open():
            row=json.loads(line)
            if row['stream']=='joints' and ev['teaching_start']<=row['receive_monotonic_ns']<ev['teaching_end']:
                prep.append(row['q'][0])
        assert max(prep)-min(prep)>.03, 'test must exercise real simulated preparation movement'
        results.append({'name':'staged_annotation_history_and_source_integrity','passed':True,
                        'simulated_only':True,'preparation_joint_span_rad':max(prep)-min(prep)})
    # Real rosbag2 reader must recover images and events from the closed bag.
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(episode/'raw'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    counts, events = {}, []
    topic_types={t.name:t.type for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        counts[topic] = counts.get(topic, 0)+1
        if topic_types[topic]=='sensor_msgs/msg/Image':
            msg = deserialize_message(data, Image)
            assert len(msg.data) == msg.height*msg.step
        elif topic_types[topic]=='sensor_msgs/msg/CompressedImage':
            from sensor_msgs.msg import CompressedImage
            import cv2,numpy as np
            msg=deserialize_message(data,CompressedImage)
            assert cv2.imdecode(np.frombuffer(msg.data,dtype=np.uint8),cv2.IMREAD_COLOR) is not None
        if topic == event_topic:
            events.append(json.loads(deserialize_message(data,String).data)['event'])
    captured_cfg = json.loads((episode/'episode.json').read_text())['config']
    assert all(counts[captured_cfg['streams'][k]['topic']] > 100 for k in captured_cfg['streams'] if k.endswith('_rgb'))
    assert events[0] == 'episode_start' and events[-1] == 'episode_end'
    assert counts.get(prefix+'command',0) == 0, 'drag capture must not require commands'
    if task == 'rc3':
        assert 'cue_removed' in events and 'choices_ready' in events and 'occlusion_complete' not in events
    results.append({'name':'raw_bag_readback', 'passed':True, 'counts':counts, 'events':events})
    meta=json.loads((episode/'episode.json').read_text())
    quality=json.loads((episode/'quality.json').read_text())
    assert meta['simulated'] and not quality['training_candidate']
    # Wrong-episode events must not release movement; matching end must stop it.
    os.environ['ROS_DOMAIN_ID']=domain; os.environ['ROS_LOCALHOST_ONLY']='1'
    import rclpy
    from sensor_msgs.msg import JointState
    rclpy.init()
    probe=rclpy.create_node(task+'_event_binding_test')
    event_pub=probe.create_publisher(String,event_topic,10)
    observed=[]
    probe.create_subscription(JointState,prefix+'command',lambda msg:observed.append(msg),10)
    waitlog=(root/'event_binding.log').open('w')
    waiter=subprocess.Popen(cmd+['replay',str(episode),'--execute','--wait-for-execute',
                                 '--event-episode','bound_episode'],env=env,stdout=waitlog,stderr=subprocess.STDOUT)
    def spin_for(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:rclpy.spin_once(probe,timeout_sec=.01)
    try:
        spin_for(1.5)
        event_pub.publish(String(data=json.dumps({'event':'execute_start','episode_id':'wrong_episode'})))
        spin_for(.4)
        assert not observed and waiter.poll() is None
        event_pub.publish(String(data=json.dumps({'event':'execute_start','episode_id':'bound_episode'})))
        spin_for(.5)
        assert observed, 'matching event did not release replay'
        event_pub.publish(String(data=json.dumps({'event':'episode_end','episode_id':'bound_episode'})))
        assert waiter.wait(timeout=5)==2
        spin_for(.2)
        count=len(observed);spin_for(.2);assert len(observed)==count
        results.append({'name':'replay_episode_binding_and_stop','passed':True,'commands_before_stop':count})
    finally:
        if waiter.poll() is None:waiter.terminate();waiter.wait(timeout=5)
        probe.destroy_node();rclpy.shutdown()
    interrupted_log = (root/'interrupted.log').open('w')
    interrupted = subprocess.Popen(recording+['--layout','interrupt_layout','--group','interrupt_group',
        '--target',target,'--episode','interrupted_episode'], env=env, stdin=subprocess.PIPE,
        stdout=interrupted_log, stderr=subprocess.STDOUT)
    deadline = time.monotonic()+10
    interrupted_meta = root/'data/interrupted_episode/episode.json'
    while not interrupted_meta.exists() and time.monotonic()<deadline and interrupted.poll() is None:
        time.sleep(.05)
    if not interrupted_meta.exists():
        interrupted.terminate(); interrupted.wait(timeout=5)
        raise RuntimeError('interrupted recording never started')
    time.sleep(.3)
    interrupted.send_signal(signal.SIGINT)
    code = interrupted.wait(timeout=10)
    assert code == 130, code
    imeta=json.loads(interrupted_meta.read_text())
    assert imeta['status']=='aborted' and imeta['outcome']=='aborted'
    assert (interrupted_meta.parent/'raw/metadata.yaml').is_file()
    assert not json.loads((interrupted_meta.parent/'quality.json').read_text())['training_candidate']
    results.append({'name':'interrupted_episode_preserved', 'passed':True})
    mock.send_signal(signal.SIGINT); mock.wait(timeout=5); mock=None
    run('missing_streams_refused', recording+['--layout','missing','--group','missing','--target',target,
                                      '--episode','must_not_exist','--timeout','1','--auto-mock'],expected=2)
    assert not (root/'data/must_not_exist').exists()
    results.append({'name':'synthetic_data_isolation', 'passed':True})
except BaseException as exc:
    results.append({'name':'failure','passed':False,'error':str(exc)})
    raise
finally:
    if mock is not None and mock.poll() is None:
        mock.send_signal(signal.SIGINT)
        try: mock.wait(timeout=5)
        except subprocess.TimeoutExpired: mock.terminate(); mock.wait(timeout=5)
    report={'schema':f'piperx.{task}.software-test.v1','passed':all(r['passed'] for r in results),
            'physical_driver_started':False,'CAN_opened':False,'ROS_DOMAIN_ID':int(domain),
            'robot_command_namespace':prefix+' only','results':results}
    (root/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('REPORT:',root/'result.json',flush=True)
