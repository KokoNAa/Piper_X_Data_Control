#!/usr/bin/env python3
"""Exercise UI buttons against isolated synthetic ROS topics, never a physical arm."""
import os
os.environ.update(ROS_DOMAIN_ID='88',ROS_LOCALHOST_ONLY='1',QT_QPA_PLATFORM='offscreen')
import bisect
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

from PyQt5 import QtWidgets as W
from piperx_shell_capture.core import load_config
from piperx_shell_capture.cli import parser,generate_plan
from piperx_shell_capture.mock import verify_mock
from piperx_shell_capture.platform_live import LiveStore,ROSReader
from piperx_shell_capture.platform_gui import PlatformWindow

source=Path(__file__).resolve().parents[1]
work=Path.home()/'agx_arm_ws/logs'/('platform_ui_test_'+time.strftime('%Y%m%dT%H%M%S'))
work.mkdir(parents=True,exist_ok=False)
cfg=load_config(source/'config/rc3_hardware.yaml');cfg['simulated']=True
cfg['image_storage']=dict(codec='jpeg',jpeg_quality=95,chroma_subsampling='444')
cfg['output_root']=str(work/'data');Path(cfg['output_root']).mkdir()
for key,spec in cfg['streams'].items():spec['topic']='/rc3_mock/'+key
cfg['replay']['topic']='/rc3_mock/command';cfg['tcp_frame']='rc3_mock/base_link'
verify_mock(cfg);config=work/'mock.yaml';config.write_text(yaml.safe_dump(cfg,sort_keys=False))
plan=work/'plan.jsonl';generate_plan(parser('rc3').parse_args(['plan',str(plan),'--split','train','--development-layouts','2']))
mock=None;reader=None;window=None;report={'schema':'piperx.collection-platform.ui-test.v1','simulated':True,'checks':[]}
app=W.QApplication([]);app.setQuitOnLastWindowClosed(False)


def pump_until(predicate,timeout=15):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        app.processEvents()
        modal=W.QApplication.activeModalWidget()
        if isinstance(modal,W.QMessageBox):
            print('Unexpected modal:',modal.text(),flush=True);modal.reject()
        if predicate():return
        time.sleep(.02)
    raise RuntimeError('UI wait timed out; '+(window.error.text() if window else 'startup'))


def check(name):
    report['checks'].append({'name':name,'passed':True});print(name,flush=True)


try:
    log=(work/'mock.log').open('w')
    mock=subprocess.Popen([sys.executable,'-u','-m','piperx_shell_capture.rc3','--config',str(config),'mock','--target','red'],stdout=log,stderr=subprocess.STDOUT)
    store=LiveStore();reader=ROSReader(cfg,store);window=PlatformWindow(config,cfg,store,str(plan));window.resize(1490,960);window.show()
    assert window.tabs.tabText(window.tabs.currentIndex()) == '通用采集'
    assert window.collection_strategies.currentItem().text().startswith('RC3')
    assert window.rc3_capture_page.isVisible()
    window.collection_strategies.setCurrentRow(1)
    assert not window.rc3_capture_page.isVisible()
    window.collection_strategies.setCurrentRow(0)
    assert window.rc3_capture_page.isVisible()
    check('one_collection_entry_switches_between_quest_and_rc3')
    window.operator.setText('SOFTWARE_UI_TEST_ONLY')
    pump_until(lambda:window.start_button.isEnabled() and all(window.live.get(k,{}).get('fresh') for k in ['fixed_rgb','right_rgb','joints']))
    check('live_two_camera_and_joint_readiness')
    window.start_button.click();pump_until(lambda:window.next_stage=='cue_start' and not window.waiting)
    assert not window.collection_strategies.isEnabled()
    window.send('execute_start');pump_until(lambda:'本步未执行' in window.error.text() and not window.waiting)
    assert window.next_stage=='cue_start';check('out_of_order_transition_rejected_without_stalling')
    stage_seen=None;entered=0;shot=False
    while window.running():
        app.processEvents();stage=window.next_stage
        if stage!=stage_seen:stage_seen=stage;entered=time.monotonic()
        pause={'teaching_end':2.0,'execute_ready':1.6,'first_contact':2.3}.get(stage,0)
        if stage=='teaching_end' and not shot:
            window.grab().save(str(work/'platform_recording.png'));shot=True
        if stage and time.monotonic()-entered>=pause and window.action_button.isEnabled():window.action_button.click()
        if time.monotonic()-entered>25:raise RuntimeError('Stuck at '+str(stage)+' '+window.error.text())
        time.sleep(.02)
    first=window.owned_path;check('buttons_record_both_passes_and_close_writer')
    stored=json.loads((Path(first)/'episode.json').read_text())
    assert stored['image_storage']['codec']=='jpeg'
    assert stored['config']['streams']['fixed_rgb']['type']=='sensor_msgs/msg/CompressedImage'
    assert stored['capture_config']['streams']['fixed_rgb']['type']=='sensor_msgs/msg/Image'
    check('jpeg_444_storage_keeps_raw_capture_contract')
    pump_until(lambda:window.review_widget is not None,timeout=25)
    assert window.collection_strategies.isEnabled()
    assert window.tabs.currentWidget() is window.collection_page
    assert window.rc3_tabs.currentWidget() is window.review_page
    assert window.review_widget.isVisible()
    review=window.review_widget;execute=review.events['execute_start'];view=review.master.currentData()
    review.clear_marks()
    for label,offset in [('first_contact',.4),('task_complete',1.3)]:
        review.slider.setValue(bisect.bisect_left(review.times[view],execute+int(offset*1e9)));review.mark(label)
    review.outcome.setCurrentIndex(review.outcome.findData('success'));review.touched.setCurrentIndex(review.touched.findData('red'))
    for checkbox in review.checks.values():checkbox.setChecked(True)
    review.save_button.click();pump_until(lambda:'已保存补标' in review.result.text(),timeout=25)
    pump_until(lambda:window.counts.get('accepted')==1,timeout=20)
    assert window.counts['pilot']==1 and window.counts['train']==0
    check('embedded_annotation_save_and_quality_based_counts')
    window.start_export(first);pump_until(lambda:(Path(first)/'export_10hz_h4/metadata.json').exists(),timeout=20)
    meta=json.loads((Path(first)/'episode.json').read_text());ev={e['event']:e['monotonic_ns'] for e in meta['events']}
    frames=json.loads((Path(first)/'export_10hz_h4/frames.json').read_text())
    assert all(not any(ev['teaching_start']<=r['receive_monotonic_ns']<ev['execute_ready'] for r in rows) for rows in frames.values())
    check('export_excludes_teaching_history')
    window.mode.setCurrentIndex(1);assert len(window.rows)==48
    window.collection_strategies.setCurrentRow(1)
    window.collection_strategies.setCurrentRow(0)
    assert window.mode.currentIndex()==1 and len(window.rows)==48
    assert '0 / 48' in window.progress.text();check('formal_plan_excludes_pilot_counts')
    window.mode.setCurrentIndex(0);window.choose_next();assert window.rows[window.selected]['target']=='blue'
    window.rc3_tabs.setCurrentWidget(window.rc3_capture_page)
    app.processEvents();window.grab().save(str(work/'platform_idle.png'))
    pump_until(lambda:window.start_button.isEnabled());window.start_button.click()
    pump_until(lambda:window.next_stage=='cue_start' and not window.waiting)
    aborted=window.owned_path;window.abort_button.click();pump_until(lambda:not window.running(),timeout=20)
    assert json.loads((Path(aborted)/'episode.json').read_text())['status']=='aborted'
    assert (Path(aborted)/'checksums.json').exists();check('abort_preserves_raw_data_and_finalizes')
    window.choose_next();pump_until(lambda:window.start_button.isEnabled());window.start_button.click()
    pump_until(lambda:window.next_stage=='cue_start' and not window.waiting)
    closing=window.owned_path
    original=W.QMessageBox.question;W.QMessageBox.question=lambda *args,**kwargs:W.QMessageBox.Yes
    window.close();pump_until(lambda:not window.running() and not window.isVisible(),timeout=25)
    W.QMessageBox.question=original
    assert json.loads((Path(closing)/'episode.json').read_text())['status']=='aborted'
    check('closing_window_waits_for_recording_to_finalize')
    assert reader.node.count_publishers('/right/control/joint_states')==0
    assert reader.node.count_publishers('/rc3_mock/command')==0
    report.update(passed=True,CAN_opened=False,robot_motion_commands_sent=0,ROS_DOMAIN_ID=88)
except Exception as exc:
    report.update(passed=False,error=f'{type(exc).__name__}: {exc}')
    if window:
        window.grab().save(str(work/'failure.png'))
        if window.running():
            window.send('abort')
            try:pump_until(lambda:not window.running(),timeout=20)
            except Exception:os.kill(int(window.proc.processId()),signal.SIGINT);pump_until(lambda:not window.running(),timeout=20)
    raise
finally:
    if window:
        window.close_requested=True
        try:pump_until(lambda:window.job is None and not window.queue,timeout=15)
        except Exception:pass
        window.close();app.processEvents()
    if reader:reader.close()
    if mock and mock.poll() is None:
        mock.send_signal(signal.SIGINT)
        try:mock.wait(timeout=5)
        except subprocess.TimeoutExpired:mock.terminate();mock.wait(timeout=5)
    (work/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('REPORT',work/'result.json',flush=True)
