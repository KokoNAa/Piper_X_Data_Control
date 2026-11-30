"""Desktop platform data model, independent of ROS and Qt."""
import json
import fcntl
import time
from pathlib import Path

from .annotations import load_episode_metadata
from .core import safe_id, sha256
from .quality import inspect_episode
from .tasks import profile, timing_rules

PILOT_GROUP = 'rc3_staged_pilot_layout_001_r01'
COLORS_ZH = {'red':'红色', 'blue':'蓝色', 'green':'绿色'}
POSITIONS_ZH = {'left':'左边', 'center':'中间', 'right':'右边'}
STAGES = ('cue_start','cue_end','cue_removed','choices_ready','teaching_start',
          'teaching_end','execute_ready','execute_start','first_contact')
STEP_NAMES = ('展示提示','结束展示','提示已移除','候选已摆准','开始手动示教',
              '示教结束','正式回放准备','标记正式开始','正式回放录制')


def pilot_rows():
    return [dict(trial=i+1, layout_id='rc3_staged_pilot_layout_001', group_id=PILOT_GROUP,
                 target=color, repeat=1, split='pilot', layout_colors_left_to_right=['blue','red','green'])
            for i,color in enumerate(('red','blue','green'))]


def read_plan(path, cfg):
    rows = [json.loads(line) for line in Path(path).read_text().splitlines() if line.strip()]
    seen=set(); groups={}; layouts={}
    for i,row in enumerate(rows):
        if row.get('trial') != i+1 or row.get('task') != profile(cfg)['name']:
            raise ValueError('计划行号或任务类型不匹配')
        for key in ('layout_id','group_id'):safe_id(row[key])
        if row.get('split') not in ('pilot','train','development','test') or not isinstance(row.get('repeat'),int) or row['repeat']<1:
            raise ValueError('计划 split/repeat 无效')
        mapping=row.get('layout_colors_left_to_right',[])
        if sorted(mapping)!=['blue','green','red'] or row.get('target') not in mapping:
            raise ValueError('计划颜色映射无效')
        position=('left','center','right')[mapping.index(row['target'])]
        if row.get('target_position')!=position:raise ValueError('计划目标位置不匹配')
        identity=(row['group_id'],row['target'],row['repeat'])
        if identity in seen:raise ValueError('计划含重复目标')
        seen.add(identity)
        group=(row['layout_id'],row['split'],tuple(mapping))
        if row['group_id'] in groups and groups[row['group_id']]!=group:raise ValueError('同组布局/划分不一致')
        if row['layout_id'] in layouts and layouts[row['layout_id']]!=(row['split'],tuple(mapping)):raise ValueError('同布局映射/划分不一致')
        groups[row['group_id']]=group;layouts[row['layout_id']]=(row['split'],tuple(mapping))
    if not rows:raise ValueError('计划为空')
    return rows


def identity(row):
    return (row.get('group_id'),row.get('target'),row.get('repeat'))


def row_status(row, episodes):
    matches=[e for e in episodes if identity(e)==identity(row)]
    for state in ('accepted','recording','pending','issue'):
        if any(e['state']==state for e in matches):return state
    return 'retry' if matches else 'todo'


def wait_remaining(cfg, stage, events, now_ns):
    times={e['event']:e['monotonic_ns'] for e in events}
    remaining=0.0
    for end,start,threshold in timing_rules(dict(cfg,workflow='rc3_teach_then_replay')):
        if end==stage and start in times:
            remaining=max(remaining,cfg['quality'][threshold]-(now_ns-times[start])/1e9)
    return max(0.0,remaining)


class DatasetIndex:
    def __init__(self, root, simulated=False):
        self.root=Path(root);self.simulated=simulated;self.cache={}
        from . import quality
        self.checker=sha256(Path(quality.__file__))

    def signature(self, path):
        files=[path/'episode.json',path/'index.jsonl',path/'checksums.json',path/'quality.json',path/'annotations/active.json']
        return tuple((p.stat().st_mtime_ns,p.stat().st_size) if p.exists() else None for p in files)

    def scan(self):
        episodes=[]
        for file in sorted(self.root.glob('*/episode.json'),reverse=True):
            path=file.parent;signature=self.signature(path)
            if path in self.cache and self.cache[path][0]==signature:
                episodes.append(self.cache[path][1]);continue
            raw=json.loads(file.read_text())
            item=dict(path=str(path),episode_id=raw.get('episode_id',path.name),target=raw.get('target'),
                      group_id=raw.get('group_id'),layout_id=raw.get('layout_id'),repeat=raw.get('repeat'),
                      split=raw.get('split'),start_wall_time_ns=raw.get('start_wall_time_ns',0),
                      start_monotonic_ns=raw.get('start_monotonic_ns',0),events=raw.get('events',[]),
                      config=raw.get('config',{}),raw_status=raw.get('status'),state='issue',error='')
            try:
                if bool(raw.get('simulated'))!=self.simulated:raise ValueError('数据模式与当前配置不一致')
                if raw['status']=='recording':
                    item.update(state='recording',outcome=None)
                else:
                    meta=load_episode_metadata(path)
                    item.update(outcome=meta.get('outcome'),annotation_revision=meta.get('annotation_revision'))
                    if meta['status']=='pending_annotation':item['state']='pending'
                    elif meta.get('outcome')=='success':
                        qpath=path/'quality.json';q=json.loads(qpath.read_text()) if qpath.exists() else {}
                        qtime=qpath.stat().st_mtime_ns if qpath.exists() else 0
                        newer=any(p.exists() and p.stat().st_mtime_ns>qtime for p in
                                  (path/'episode.json',path/'index.jsonl',path/'checksums.json',path/'annotations/active.json'))
                        if newer or q.get('annotation_revision')!=meta.get('annotation_revision') or q.get('quality_checker_sha256')!=self.checker:
                            with (self.root/'.capture.lock').open('a') as lock:
                                fcntl.flock(lock.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
                                q=inspect_episode(path)
                        item.update(state='accepted' if q['data_quality_pass'] else 'issue',quality=q,
                                    error='；'.join(q.get('errors',[])))
                    elif meta.get('outcome') in ('failure','uncertain','aborted'):item['state']='unsuccessful'
                    else:item['error']='未完成的结果'
            except Exception as exc:item.update(state='issue',error=str(exc))
            # Active files may be replaced by the recorder while scanning.
            if item['state']!='recording' and 'temporarily unavailable' not in item.get('error','').lower():
                self.cache[path]=(self.signature(path),item)
            episodes.append(item)
        counts={state:sum(e['state']==state for e in episodes) for state in
                ('accepted','pending','issue','unsuccessful','recording')}
        counts['total']=len(episodes)
        counts['pilot']=sum(e['state']=='accepted' and e['split']=='pilot' for e in episodes)
        counts['train']=sum(e['state']=='accepted' and e['split']=='train' for e in episodes)
        counts['development']=sum(e['state']=='accepted' and e['split']=='development' for e in episodes)
        return dict(episodes=episodes,counts=counts,scanned_at=time.time())


def ensure_export(directory):
    directory=Path(directory);meta=load_episode_metadata(directory)
    report=inspect_episode(directory)
    if meta.get('outcome')!='success' or not report['data_quality_pass']:
        raise ValueError('仅能导出已补标成功且质量检查通过的数据')
    output=directory/'export_10hz_h4'
    if output.exists():
        old=json.loads((output/'metadata.json').read_text())
        if old.get('annotation_revision')==meta.get('annotation_revision'):return str(output)
        # Preserve exports generated from previous labels instead of overwriting.
        output.rename(directory/(output.name+'_previous_'+str(time.time_ns())))
    from .export import export_episode
    return str(export_episode(directory))
