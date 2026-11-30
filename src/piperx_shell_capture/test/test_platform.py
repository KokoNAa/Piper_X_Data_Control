import copy
import json
from pathlib import Path

import pytest

from piperx_shell_capture.core import load_config
from piperx_shell_capture.platform_model import DatasetIndex,pilot_rows,row_status,read_plan,wait_remaining,ensure_export
from piperx_shell_capture.quality import inspect_episode
from piperx_shell_capture.cli import parser,generate_plan
from test_rc3 import make_episode


def data_episode(root,name,outcome='success',split='pilot'):
    path=root/name;path.mkdir(parents=True)
    cfg=load_config(Path(__file__).resolve().parents[1]/'config/rc3_hardware.yaml')
    cfg['output_root']=str(root)
    meta=make_episode(path,cfg)
    meta.update(episode_id=name,group_id='rc3_staged_pilot_layout_001_r01',layout_id='rc3_staged_pilot_layout_001',
                repeat=1,split=split,start_wall_time_ns=1,status='complete',outcome=outcome)
    (path/'episode.json').write_text(json.dumps(meta));inspect_episode(path)
    return path,meta,cfg


def test_statistics_use_quality_not_just_success_label(tmp_path):
    root=tmp_path/'data';good,_,_=data_episode(root,'good')
    bad,meta,_=data_episode(root,'bad')
    lines=[json.loads(line) for line in (bad/'index.jsonl').read_text().splitlines()]
    (bad/'index.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in lines if r['stream']!='right_rgb'))
    data_episode(root,'failed','failure')
    pending,meta,_=data_episode(root,'pending');meta.update(status='pending_annotation',outcome='unreviewed')
    (pending/'episode.json').write_text(json.dumps(meta))
    index=DatasetIndex(root);snapshot=index.scan()
    assert snapshot['counts']==dict(accepted=1,pending=1,issue=1,unsuccessful=1,recording=0,total=4,pilot=1,train=0,development=0)
    assert index.scan()['counts']==snapshot['counts']


def test_statistics_distinguish_pilot_from_formal_and_detect_metadata_change(tmp_path):
    root=tmp_path/'data';data_episode(root,'pilot');path,meta,_=data_episode(root,'train',split='train')
    index=DatasetIndex(root);assert index.scan()['counts']['train']==1
    meta.update(status='aborted',outcome='aborted');(path/'episode.json').write_text(json.dumps(meta))
    snap=index.scan();assert snap['counts']['train']==0 and snap['counts']['pilot']==1
    assert snap['counts']['unsuccessful']==1


def test_plan_identity_uses_group_target_repeat():
    rows=pilot_rows();episodes=[dict(rows[0],state='accepted'),dict(rows[1],state='unsuccessful')]
    assert row_status(rows[0],episodes)=='accepted'
    assert row_status(rows[1],episodes)=='retry'
    assert row_status(rows[2],episodes)=='todo'
    assert row_status(dict(rows[0],repeat=2),episodes)=='todo'


def test_plan_validation_and_waiting(tmp_path):
    cfg=load_config(Path(__file__).resolve().parents[1]/'config/rc3_hardware.yaml');p=tmp_path/'plan.jsonl'
    generate_plan(parser('rc3').parse_args(['plan',str(p),'--split','train','--development-layouts','2']))
    rows=read_plan(p,cfg);assert len(rows)==48 and sum(r['split']=='development' for r in rows)==6
    events=[dict(event='execute_ready',monotonic_ns=1_000_000_000)]
    assert wait_remaining(cfg,'execute_start',events,1_400_000_000)==pytest.approx(.4)
    assert wait_remaining(cfg,'execute_start',events,2_000_000_000)==0
    rows[0]['target_position']='wrong';p.write_text('\n'.join(json.dumps(r) for r in rows))
    with pytest.raises(ValueError,match='位置'):read_plan(p,cfg)


def test_failed_episode_export_is_blocked(tmp_path):
    path,_,_=data_episode(tmp_path/'data','failure',outcome='failure')
    with pytest.raises(ValueError,match='成功'):ensure_export(path)
