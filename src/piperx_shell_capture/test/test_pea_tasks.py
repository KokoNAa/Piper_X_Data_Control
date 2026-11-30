import copy
import json
from pathlib import Path

import numpy as np
import pytest

from piperx_shell_capture.pea import PeaSession,balanced_plan,load_pea_config,validate_config,signature
from piperx_shell_capture.pea_tasks import (STACK,LEFT,LEFT_MANUAL_PROTOCOL,PROFILES,select_task,record_task,validate_region,check_success_evidence)


@pytest.fixture
def cfg(tmp_path):
    c=load_pea_config(Path(__file__).resolve().parents[1]/'config/pea_hardware.yaml')
    c.update(output_root=str(tmp_path/'data'),simulation_root=str(tmp_path/'simulation'),rc3_output_root=str(tmp_path/'rc3'))
    return c


def region(layout='layout_001'):
    return dict(coordinate_frame='fixed_rgb_image',xyxy_norm=[.3,.4,.5,.6],green_center_norm=[.75,.5],layout=layout)


def fields(**overrides):
    f=dict(purpose='demonstration',condition='nominal',method='baseline',layout='layout_001',
           pair='pair_001',repeat=1,operator='test')
    f.update(overrides);return f


def complete(session):
    for event,seconds in [('scene_ready',1),('execute_start',2),('release',3),('task_complete',6)]:
        session.event(event,int(seconds*1e9))
    return session


def test_task_switch_preserves_base_and_probe_signature(cfg):
    original=copy.deepcopy(cfg)
    left=select_task(cfg,LEFT);validate_config(left)
    assert cfg==original
    assert left['output_root']==str(Path(cfg['output_root']).with_name('data_left'))
    assert left['simulation_root']==str(Path(cfg['simulation_root']).with_name('simulation_left'))
    assert left['instruction']==PROFILES[LEFT]['instruction']
    assert signature(left)==signature(cfg)
    stack=select_task(left,STACK);validate_config(stack)
    assert stack['output_root']==cfg['output_root'] and stack['instruction']==cfg['instruction']


def test_legacy_records_default_to_stack_and_roots_are_guarded(cfg):
    assert record_task(dict(config=cfg))==STACK
    left=select_task(cfg,LEFT);left['output_root']=cfg['output_root']
    with pytest.raises(ValueError,match='root mismatch'):validate_config(left)
    wrong=copy.deepcopy(cfg);wrong['instruction']=PROFILES[LEFT]['instruction']
    with pytest.raises(ValueError,match='instruction'):validate_config(wrong)


@pytest.mark.parametrize('change',[
    dict(xyxy_norm=[.7,.4,.9,.6]),dict(xyxy_norm=[.1,.1,.6,.6]),
    dict(green_center_norm=[float('nan'),.5]),dict(xyxy_norm=[-.1,.2,.1,.4]),
])
def test_left_target_must_be_finite_small_and_left(change):
    r=region();r.update(change)
    with pytest.raises(ValueError):validate_region(r,'layout_001')


def test_layout_and_plan_cannot_leak_between_tasks(cfg):
    left=select_task(cfg,LEFT)
    session=PeaSession(left,fields(layout='layout_002'))
    assert session.meta['layout']=='layout_002' and 'placement_region' not in session.meta
    with pytest.raises(ValueError,match='another task'):
        PeaSession(left,fields(plan_row=balanced_plan()[0]))
    with pytest.raises(ValueError,match='differs'):
        PeaSession(left,fields(task_id=STACK))
    assert all(r['task_id']==LEFT for r in balanced_plan(task=LEFT))
    assert len(balanced_plan(task=LEFT))==60


def test_left_success_requires_each_operator_confirmation(cfg):
    left=select_task(cfg,LEFT);s=complete(PeaSession(left,fields()))
    with pytest.raises(ValueError,match='成功前请确认'):s.finish('success',int(7e9))
    assert s.meta['status']=='recording'
    evidence=dict(red_lifted=True,red_left_of_green=True,green_unchanged=False)
    with pytest.raises(ValueError,match='成功前请确认'):s.finish('success',int(7e9),success_evidence=evidence)
    evidence['green_unchanged']=True
    result=s.finish('success',int(7e9),success_evidence=evidence)
    assert result['task_id']==LEFT and result['instruction']==PROFILES[LEFT]['instruction']
    assert result['success_evidence']['green_unchanged'] and result['spatial_reference']=='fixed_rgb_image_left'


def test_left_timeout_stability_and_failure_keep_original_rules(cfg):
    c=select_task(cfg,LEFT);s=PeaSession(c,fields())
    for e,t in [('scene_ready',1),('execute_start',2),('release',3)]:s.event(e,int(t*1e9))
    with pytest.raises(ValueError,match='too short'):s.event('task_complete',int(4e9))
    with pytest.raises(ValueError,match='timeout'):s.event('task_complete',int(63e9))
    assert s.finish('failure',int(64e9))['outcome']=='failure'
    # Calibration is task-independent and does not need placement annotations.
    s=PeaSession(c,fields(purpose='calibration',placement_region=None))
    s.meta['probe']=dict(returned=True)
    assert s.finish('success',int(7e9))['outcome']=='success'


def test_stack_success_remains_compatible_without_new_evidence(cfg):
    s=complete(PeaSession(cfg,fields(placement_region=None)))
    assert s.finish('success',int(7e9))['outcome']=='success'


@pytest.mark.parametrize('legacy',[False,True])
def test_left_export_carries_instruction_and_preserves_source(cfg,tmp_path,legacy):
    from piperx_shell_capture.core import sha256
    from piperx_shell_capture.pea_export import export_demonstration
    c=select_task(cfg,LEFT);s=complete(PeaSession(c,fields()))
    evidence=dict(red_lifted=True,red_left_of_green=True,green_unchanged=True)
    meta=s.finish('success',int(7e9),success_evidence=evidence);meta['episode_id']='left_fixture'
    if legacy:
        meta.pop('success_protocol');meta['placement_region']=region()
        meta['success_evidence']=dict(red_lifted=True,red_in_left_target=True,green_unchanged=True)
        meta['success_definition']='Legacy left target region acceptance'
    root=tmp_path/'fixture';root.mkdir()
    (root/'episode.json').write_text(json.dumps(meta))
    rows=[]
    for t in range(0,7_000_000_000,10_000_000):
        rows.append(dict(stream='joints',receive_monotonic_ns=t,source_timestamp_ns=t,q=[.1]*6,gripper_width_m=.03))
        for k in ('fixed_rgb','right_rgb'):rows.append(dict(stream=k,receive_monotonic_ns=t,source_timestamp_ns=t,storage_topic='/'+k))
    (root/'index.jsonl').write_text('\n'.join(json.dumps(r) for r in rows))
    sums={n:sha256(root/n) for n in ('episode.json','index.jsonl')}
    (root/'checksums.json').write_text(json.dumps(sums))
    out=export_demonstration(root)
    exported=json.loads((out/'metadata.json').read_text())
    assert exported['task_id']==LEFT and exported['instruction']==PROFILES[LEFT]['instruction']
    assert ('placement_region' in exported['annotation_only_fields']) is legacy
    assert exported['success_protocol']==('left_target_region_v1' if legacy else LEFT_MANUAL_PROTOCOL)
    assert exported['success_definition']==meta['success_definition']
    assert all(sha256(root/n)==v for n,v in sums.items())
    with np.load(out/'samples.npz') as arrays:assert arrays['query_monotonic_ns'].min()==2_000_000_000


@pytest.mark.parametrize('purpose',['demonstration','evaluation','calibration'])
def test_left_recording_no_longer_requires_center_or_region(cfg,purpose):
    session=PeaSession(select_task(cfg,LEFT),fields(purpose=purpose))
    assert session.meta['status']=='recording' and 'placement_region' not in session.meta
    assert session.meta['success_protocol']==LEFT_MANUAL_PROTOCOL


def test_existing_region_based_success_keeps_its_original_requirements():
    meta=dict(task_id=LEFT,purpose='demonstration',layout='layout_001',placement_region=region())
    evidence=dict(red_lifted=True,red_in_left_target=True,green_unchanged=True)
    original=copy.deepcopy(meta)
    assert check_success_evidence(meta,evidence)==evidence and meta==original
    meta['placement_region']=None
    with pytest.raises(ValueError):check_success_evidence(meta,evidence)
