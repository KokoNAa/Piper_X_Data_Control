"""Import task protocols and record Quest demonstrations."""
from collections import deque
import copy
import fcntl
import json
import math
import os
from pathlib import Path
import re
import shutil
import tempfile
import time
import uuid


ROOT = Path.home() / 'agx_arm_ws/quest_collection'
SCHEMA = 'piperx.quest.collection.strategy.v1'
CAMERAS = ('fixed_rgb', 'right_rgb')
DEFAULT = {
    'schema': SCHEMA, 'id': 'motion', 'name': '动作采集',
    'instruction': '通过 Quest 遥操录制一条完整动作。',
    'cameras': [], 'min_seconds': 1, 'max_seconds': 120,
    'stages': [{'name': '执行动作', 'prompt': '执行任务，完成后松开右握键并保存。'}],
}
BUILTINS = (DEFAULT, {**DEFAULT, 'id': 'two_view', 'name': '双视角动作采集', 'cameras': list(CAMERAS)})
BUILTIN_IDS = {item['id'] for item in BUILTINS}


def strategy(data):
    def clean_text(value, length):
        if not isinstance(value, str) or not 0 < len(value.strip()) <= length:
            raise ValueError(f'请填写文本（最多 {length} 字符）')
        return value.strip()

    def seconds(value, low, high):
        if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f'录制时间必须在 {low}–{high} 秒之间')
        return value

    allowed = {'schema', 'id', 'name', 'instruction', 'cameras', 'min_seconds', 'max_seconds', 'stages',
               'arm', 'training_episodes'}
    if not isinstance(data, dict) or data.keys() - allowed or data.get('schema') != SCHEMA:
        raise ValueError('采集策略版本或字段错误')
    identifier = data.get('id')
    if not isinstance(identifier, str) or not re.fullmatch(r'[a-z0-9][a-z0-9_-]{0,47}', identifier):
        raise ValueError('策略 ID 仅允许小写英文字母、数字、下划线和连字符')
    cameras = data.get('cameras', [])
    if (not isinstance(cameras, list) or any(x not in CAMERAS for x in cameras) or
            len(cameras) != len(set(cameras))):
        raise ValueError('相机仅可选择 fixed_rgb 和 right_rgb')
    stages = data.get('stages')
    if not isinstance(stages, list) or not 1 <= len(stages) <= 16:
        raise ValueError('请设置 1–16 个录制阶段')
    normalized = []
    for stage in stages:
        if not isinstance(stage, dict) or stage.keys() - {'name', 'prompt', 'min_seconds'}:
            raise ValueError('阶段格式错误')
        normalized.append({'name': clean_text(stage.get('name'), 36),
                           'prompt': clean_text(stage.get('prompt'), 160),
                           'min_seconds': seconds(stage.get('min_seconds', 0), 0, 120)})
    minimum = seconds(data.get('min_seconds', 1), .5, 300)
    maximum = seconds(data.get('max_seconds', 120), 1, 300)
    if minimum > maximum or sum(s['min_seconds'] for s in normalized) > maximum:
        raise ValueError('阶段或最短录制时间超过单条最长时间')
    result = {'schema': SCHEMA, 'id': identifier, 'name': clean_text(data.get('name'), 48),
              'instruction': clean_text(data.get('instruction'), 320), 'cameras': cameras,
              'min_seconds': minimum, 'max_seconds': maximum, 'stages': normalized}
    if 'arm' in data:
        if data['arm'] not in ('right', 'dual'):
            raise ValueError('采集模式须为 right 或 dual')
        result['arm'] = data['arm']
    if 'training_episodes' in data:
        target = data['training_episodes']
        if type(target) is not int or not 1 <= target <= 10000:
            raise ValueError('训练条数须为 1 至 10000 的整数')
        result['training_episodes'] = target
    return result


def read_strategy(path):
    source = Path(path)
    if source.stat().st_size > 65536:
        raise ValueError('策略文件不能超过 64 KB')
    return strategy(json.loads(source.read_text(encoding='utf-8')))


def strategies(root=ROOT, *, arm=None):
    choices = [strategy(item) for item in BUILTINS]
    for path in sorted((Path(root) / 'strategies').glob('*.json')):
        try:
            value = read_strategy(path)
            if path.stem == value['id'] and value['id'] not in BUILTIN_IDS:
                choices.append(value)
        except (OSError, ValueError):
            continue
    return [choice for choice in choices if arm is None or choice.get('arm', 'right') == arm]


def training_count(root, strategy_id):
    count = 0
    for path in (Path(root) / 'episodes').glob('*/episode.json'):
        try:
            meta = json.loads(path.read_text())
            if (meta.get('schema') == 'piperx.quest.collection.episode.v1' and
                    meta['strategy']['id'] == strategy_id and meta.get('status') == 'complete' and
                    meta.get('simulated') is False and meta.get('training_eligible') is True and
                    not meta.get('fatal') and not meta.get('quality_issues')):
                count += 1
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
    return count


def import_strategy(path, root=ROOT):
    value = read_strategy(path)
    if value['id'] in BUILTIN_IDS:
        raise ValueError('此 ID 已用于内置策略')
    directory = Path(root) / 'strategies'
    directory.mkdir(parents=True, exist_ok=True)
    destination = directory / (value['id'] + '.json')
    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory, delete=False) as handle:
        json.dump(value, handle, ensure_ascii=False, indent=2)
        temp = Path(handle.name)
    try:
        os.link(temp, destination)
    except FileExistsError as exc:
        raise ValueError(f"策略 ID 已存在（{value['id']}），请为新版策略使用新 ID") from exc
    finally:
        temp.unlink(missing_ok=True)
    return value


def latest_episode(root, strategy_id):
    for path in sorted((Path(root) / 'episodes').glob('*/episode.json'), reverse=True):
        try:
            meta = json.loads(path.read_text())
            if (meta.get('schema') == 'piperx.quest.collection.episode.v1' and
                    meta['strategy']['id'] == strategy_id and meta['status'] == 'complete' and
                    meta.get('fatal') is None and not meta.get('quality_issues')):
                return path.parent
        except (OSError, ValueError, KeyError, TypeError):
            continue
    return None


def trash_episode(directory, root, move_to_trash):
    """Move one inactive Quest recording to the desktop Trash."""
    root = (Path(root) / 'episodes').resolve()
    directory = Path(directory)
    if directory.is_symlink() or directory.resolve().parent != root:
        raise ValueError('只能删除通用采集目录里的录制')
    with (directory / '.replay.lock').open('ab') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('此录制已在 Quest 中选作回放，请先退出回放') from exc
        meta = json.loads((directory / 'episode.json').read_text())
        if (meta.get('schema') != 'piperx.quest.collection.episode.v1' or
                meta.get('episode_id') != directory.name):
            raise ValueError('所选目录不是通用采集录制')
        if meta.get('status') not in ('complete', 'aborted'):
            raise ValueError('录制或保存完成后才可删除')
        moved, _ = move_to_trash(str(directory))
        if not moved:
            raise OSError('Ubuntu 无法将这条录制移入回收站')


def save_replay_start(directory, cfg):
    """Make the measured start available to the existing hold-to-return panel."""
    from piperx_shell_capture.robot_control import check_joint_test_target, rig_fingerprint, save_pose

    directory = Path(directory)
    meta = json.loads((directory/'episode.json').read_text())
    capture_cfg = meta['capture_config']
    if (meta.get('schema') != 'piperx.quest.collection.episode.v1' or
            meta.get('simulated') is not False or meta.get('arm') != 'right' or
            meta.get('status') != 'complete' or meta.get('fatal') or meta.get('quality_issues') or
            capture_cfg['tcp_frame'] != cfg['tcp_frame'] or capture_cfg['joint_names'] != cfg['joint_names']):
        raise ValueError('只允许添加反馈完整、坐标系和关节名称一致的右臂录制')
    fingerprint = rig_fingerprint(cfg)
    for item in Path(cfg['pose_root']).glob('pose_*.json'):
        try:
            saved = json.loads(item.read_text())
            if (saved.get('rig_fingerprint') == fingerprint and
                    saved.get('snapshot', {}).get('quest_episode') == meta['episode_id']):
                return item
        except (OSError, ValueError):
            continue

    first_joint = first_tcp = None
    with (directory/'index.jsonl').open() as rows:
        for line in rows:
            item = json.loads(line)
            if item.get('error'):
                continue
            if first_joint is None and item.get('stream') == 'joints' and 'q' in item:
                first_joint = item
            if first_tcp is None and item.get('stream') == 'tcp' and item.get('frame_id') == cfg['tcp_frame']:
                first_tcp = item
            if first_joint is not None and first_tcp is not None:
                break
    if (first_joint is None or first_tcp is None or
            abs(first_joint['receive_monotonic_ns']-first_tcp['receive_monotonic_ns']) > 100_000_000):
        raise ValueError('录制起始关节与法兰反馈未能对齐')
    check_joint_test_target(cfg, first_joint['q'])
    snapshot = dict(joints_rad=first_joint['q'], tcp_xyz_xyzw=first_tcp['tcp_xyz_xyzw'],
                    gripper_width_m=first_joint.get('gripper_width_m'), frame_id=cfg['tcp_frame'],
                    frame_verified=True, joint_source_timestamp_ns=first_joint['source_timestamp_ns'],
                    tcp_source_timestamp_ns=first_tcp['source_timestamp_ns'], quest_episode=meta['episode_id'],
                    saved_wall_time_ns=time.time_ns())
    return save_pose(cfg, 'Quest 录制起点 · '+meta['episode_id'], snapshot)


class QuestCollection:
    def __init__(self, root=ROOT, hardware=None, *, firmware_percent=None, arm='right'):
        from piperx_shell_capture.core import load_config

        self.root = Path(root)
        self.hardware = load_config(hardware or ROOT.parent / 'rc3_capture_config/hardware.yaml')
        self.arm = arm
        self.selected = strategies(self.root, arm=arm)[0]
        self.collected = 0
        self.firmware_percent = firmware_percent
        self.capture = self.executor = self.thread = None
        self.episode = self.replay = None
        self.replay_lock = None
        self.frames = []
        self.stage = 0
        self.message = ''
        self.previous_buttons = None
        self.pending_controls = deque(maxlen=64)
        self.last_quality_at = 0.
        self._prepare()

    def _stop_recorder(self):
        if self.capture is not None:
            self.executor.shutdown()
            self.thread.join()
            self.capture.destroy_node()
            self.capture = self.executor = self.thread = None

    def _prepare(self):
        from piperx_shell_capture.recorder import Capture, start_spin
        from std_msgs.msg import String

        self._stop_recorder()
        cfg = copy.deepcopy(self.hardware)
        # Keep RC3's storage codec and configured topic names.
        keys = {'joints', 'tcp', 'arm_status', 'gripper_status', 'command'}
        for camera in self.selected['cameras']:
            keys.update((camera, camera.replace('_rgb', '_info')))
        cfg['streams'] = {k: v for k, v in cfg['streams'].items() if k in keys}
        if self.arm == 'dual':
            cfg['arm'] = 'dual'
            cfg['streams']['command']['topic'] = '/right/control/move_j'
            for stream in ('joints', 'tcp', 'arm_status', 'gripper_status', 'command'):
                right = cfg['streams'][stream]
                cfg['streams']['left_' + stream] = dict(right, topic=right['topic'].replace('/right/', '/left/', 1))
        else:
            cfg['streams']['command']['topic'] = '/quest_collection/commands'
        if 'training_episodes' in self.selected:
            self.collected = training_count(self.root, self.selected['id'])
        self.capture = Capture(cfg)
        self.capture.destroy_publisher(self.capture.event_pub)
        self.capture.event_topic = '/quest_collection/events'
        self.capture.event_pub = self.capture.create_publisher(String, self.capture.event_topic, 10)
        self.capture.create_timer(1/30, self._record_tick)
        self.executor, self.thread = start_spin(self.capture)

    def _missing(self):
        node = self.capture
        missing = node.missing()
        if self.arm == 'dual':
            for stream in ('joints', 'left_joints'):
                if node.latest.get(stream, {}).get('gripper_width_m') is None:
                    missing.append(f'{stream}: missing gripper feedback')
        return missing

    def _start(self):
        import rosbag2_py
        from piperx_shell_capture.core import atomic_json

        if self.capture is None:
            self._prepare()
        node = self.capture
        try:
            with node.lock:
                missing = self._missing()
                if missing:
                    self.message = '等待采集流，连接后按右 B：' + '、'.join(x.split(':', 1)[0] for x in missing)
                    return
                root = self.root / 'episodes'
                root.mkdir(parents=True, exist_ok=True)
                if shutil.disk_usage(root).free < 1024**3:
                    raise ValueError('可用磁盘不足 1 GiB')
                node.dataset_lock = (root / '.capture.lock').open('a')
                fcntl.flock(node.dataset_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
                target = self.selected.get('training_episodes')
                if target is not None:
                    self.collected = training_count(self.root, self.selected['id'])
                    if self.collected >= target:
                        node.dataset_lock.close()
                        node.dataset_lock = None
                        self.message = f'训练采集已完成 {self.collected}/{target} 条'
                        return
                episode_id = time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '_' + uuid.uuid4().hex[:8]
                node.directory = root / episode_id
                node.directory.mkdir()
                node.fatal = None
                stamp = time.monotonic_ns()
                node.meta = {'schema': 'piperx.quest.collection.episode.v1', 'episode_id': episode_id,
                             'strategy': self.selected, 'status': 'recording', 'events': [],
                             'teleop_firmware_percent_at_start': self.firmware_percent,
                             'start_monotonic_ns': stamp, 'start_wall_time_ns': time.time_ns(),
                             'config': node.storage_cfg, 'capture_config': node.cfg,
                             'arm': node.cfg['arm'], 'simulated': node.cfg['simulated'],
                             'units': {'joints': 'rad', 'gripper': 'm'},
                             'start_joints_deg': [math.degrees(angle) for angle in node.latest['joints']['q']],
                             'start_gripper_mm': (node.latest['joints']['gripper_width_m'] * 1000.
                                                  if node.latest['joints']['gripper_width_m'] is not None else None)}
                if self.arm == 'dual':
                    start = node.latest['left_joints']
                    node.meta['left_start_joints_deg'] = [math.degrees(angle) for angle in start['q']]
                    node.meta['left_start_gripper_mm'] = start['gripper_width_m'] * 1000.
                    self.command_counts_at_start = {key: node.received_counts.get(key, 0)
                                                    for key in ('command', 'left_command')}
                atomic_json(node.directory / 'episode.json', node.meta)
                node.index = (node.directory / 'index.jsonl').open('x', buffering=1)
                node.writer = rosbag2_py.SequentialWriter()
                node.writer.open(rosbag2_py.StorageOptions(uri=str(node.directory / 'raw'), storage_id='sqlite3'),
                                 rosbag2_py.ConverterOptions('', ''))
                topics = [*node.storage_cfg['streams'].values(),
                          {'topic': node.event_topic, 'type': 'std_msgs/msg/String'},
                          {'topic': '/quest_collection/controller', 'type': 'std_msgs/msg/String'}]
                for spec in topics:
                    node.writer.create_topic(rosbag2_py.TopicMetadata(
                        name=spec['topic'], type=spec['type'], serialization_format='cdr'))
                node._write_event({'event': 'episode_start', 'monotonic_ns': stamp,
                                   'stage': self.selected['stages'][0]['name']})
                self.episode = node.directory
                self.stage = 0
                self.stage_started = stamp
                self.pending_controls.clear()
                self.last_quality_at = time.monotonic()
                self.message = ''
        except Exception:
            self._stop_recorder()
            raise

    def _finish(self, reason='saved'):
        node = self.capture
        with node.lock:
            if self.episode is None:
                return
            try:
                node.meta['end_reason'] = reason
                node.meta['ended_monotonic_ns'] = time.monotonic_ns()
                issues = node.meta.get('quality_issues', []) + self._missing()
                target = self.selected.get('training_episodes')
                if self.arm == 'dual' and reason == 'saved':
                    for key, initial in self.command_counts_at_start.items():
                        if node.received_counts.get(key, 0) <= initial:
                            issues.append(f'{key}: no commands during demonstration')
                node.meta['quality_issues'] = sorted(set(issues))
                if target is not None:
                    node.meta['training_eligible'] = (reason == 'saved' and not issues and not node.fatal
                                                      and node.meta['simulated'] is False)
                node.finish('unreviewed' if reason in ('saved', 'time_limit') else 'aborted')
            finally:
                self.episode = None
                node.writer = None
                if node.index is not None:
                    node.index.close()
                    node.index = None
                node.dataset_lock.close()
                node.dataset_lock = None
        if target is not None:
            self.collected = training_count(self.root, self.selected['id'])
            self.message = (f'已计入训练 {self.collected}/{target}' if node.meta.get('training_eligible')
                            else '本条已保留 · 未计入训练')
            return
        self.message = ('已保存' + ('' if self.arm == 'dual' else '，可按右摇杆回放') if node.meta['status'] == 'complete' and
                        not node.meta['quality_issues'] and not node.meta.get('fatal')
                        else '本条已保留 · 录制不完整')

    def receive_controls(self, packet):
        if self.episode is not None:
            self.pending_controls.append((time.monotonic_ns(), packet))

    def _record_controls(self):
        from rclpy.serialization import serialize_message
        from std_msgs.msg import String

        node = self.capture
        if node is None or not self.episode or not self.pending_controls:
            return
        with node.lock:
            if self.episode is None or node.writer is None or not self.pending_controls:
                return
            try:
                stamp, packet = self.pending_controls.pop()
                self.pending_controls.clear()
                packet = {k: v for k, v in packet.items() if k not in ('right_j1_trial', 'recover_tracking')}
                row = {'receive_monotonic_ns': stamp, 'packet': packet}
                node.writer.write('/quest_collection/controller',
                                  serialize_message(String(data=json.dumps(row, allow_nan=False))),
                                  node.get_clock().now().nanoseconds)
            except Exception as exc:
                node.fatal = f'controller capture: {exc}'

    def _record_tick(self):
        if self.episode is None:
            return
        node = self.capture
        try:
            now_ns = time.monotonic_ns()
            if node.fatal:
                self._finish('storage_error')
            elif now_ns - node.meta['start_monotonic_ns'] >= self.selected['max_seconds'] * 1e9:
                complete = (self.stage == len(self.selected['stages']) - 1 and
                            now_ns - self.stage_started >= self.selected['stages'][self.stage]['min_seconds'] * 1e9)
                self._finish('time_limit' if complete and 'training_episodes' not in self.selected
                             else 'incomplete_timeout')
            else:
                self._check_health()
                self._record_controls()
        except Exception as exc:
            self.message = '录制保存失败：' + str(exc)
            print('QUEST_COLLECTION', self.message, flush=True)

    def _check_health(self):
        now = time.monotonic()
        if self.episode is None or now-self.last_quality_at < .25:
            return
        self.last_quality_at = now
        node = self.capture
        with node.lock:
            issues = node.meta.setdefault('quality_issues', [])
            issues.extend(item for item in self._missing() if item not in issues)

    def _begin_replay(self):
        from piperx_shell_capture.core import joint_samples

        if self.arm == 'dual':
            raise ValueError('双臂录制用于训练，当前实机回放仅支持右臂')
        directory = latest_episode(self.root, self.selected['id'])
        if directory is None:
            raise ValueError('这个策略还没有可回放的录制')
        lock = (directory / '.replay.lock').open('ab')
        try:
            fcntl.flock(lock, fcntl.LOCK_SH | fcntl.LOCK_NB)
            meta = json.loads((directory / 'episode.json').read_text())
            samples = joint_samples(directory, meta['capture_config'])
            if len(samples) < 2:
                raise ValueError('本条实测轨迹不足两个关节帧')
            first = samples[0]['receive_monotonic_ns']
            unique = {}
            for sample in samples:
                elapsed = (sample['receive_monotonic_ns'] - first) / 1e9
                q = sample['q']
                if len(q) != 6 or not all(math.isfinite(angle) for angle in q):
                    raise ValueError('本条实测关节轨迹有坏帧')
                unique[elapsed] = sample
            if meta.get('simulated') is not False or meta.get('arm') != 'right':
                raise ValueError('真机回放仅接受右臂实测录制')
        except Exception:
            lock.close()
            raise
        self.replay_lock = lock
        self.frames = sorted(unique.items())
        self.replay = {'started': False, 'elapsed': 0., 'duration': self.frames[-1][0]}
        self.message = '回到录制起点后，按住右握键播放'

    def exit_replay(self):
        self.replay = None
        self.frames = []
        if self.replay_lock is not None:
            self.replay_lock.close()
            self.replay_lock = None

    def set_firmware_percent(self, percent):
        if self.episode is not None:
            node = self.capture
            with node.lock:
                if self.episode is not None:
                    node._write_event({'event': 'teleop_firmware_selected', 'percent': percent,
                                       'monotonic_ns': time.monotonic_ns()})
        self.firmware_percent = percent

    def update(self, incoming, both_released, idle, *, new_frame):
        try:
            now_ns = time.monotonic_ns()
            if not new_frame:
                if incoming is None:
                    self.previous_buttons = None
                return
            hands = incoming[1].get('hands', {})
            right = hands.get('right', {}).get('buttons', [])
            left = hands.get('left', {}).get('buttons', [])
            if min(len(right), len(left)) < 6:
                self.previous_buttons = None
                return
            pressed = tuple(b.get('pressed') is True for b in (right[4], right[5], left[5], right[3], left[3]))
            previous, self.previous_buttons = self.previous_buttons, pressed
            if previous is None or not (idle and both_released):
                return
            choose, save, stage, replay, speed = [current and not before for current, before in zip(pressed, previous)]
            if sum((choose, save, stage, replay, speed)) != 1:
                return
            if self.replay is not None:
                if replay:
                    self.exit_replay()
                    self.message = '已退出回放 · 重新握住可接管'
                return
            if speed:
                return True
            if choose and self.episode and 'training_episodes' in self.selected:
                self._finish('operator_rejected')
                self.message = '已放弃本条 · 未计入训练'
            elif choose and not self.episode:
                choices = strategies(self.root, arm=self.arm)
                if not choices:
                    raise ValueError('当前没有适用于双臂的采集策略')
                index = next((i for i, item in enumerate(choices) if item['id'] == self.selected['id']), -1)
                self.selected = choices[(index + 1) % len(choices)]
                self._prepare()
                self.message = '策略已选择'
            elif save and not self.episode:
                self._start()
            elif self.episode and (save or stage):
                stages = self.selected['stages']
                if now_ns - self.stage_started < stages[self.stage]['min_seconds'] * 1e9:
                    raise ValueError('本阶段时间不足')
                if stage and self.stage < len(stages) - 1:
                    with self.capture.lock:
                        if self.episode is None:
                            return
                        self.stage += 1
                        self.stage_started = now_ns
                        self.capture._write_event({'event': 'stage_enter', 'index': self.stage,
                                                   'name': stages[self.stage]['name'], 'monotonic_ns': now_ns})
                elif save:
                    if self.stage != len(stages) - 1:
                        raise ValueError('请先用左 Y 完成剩余阶段')
                    if now_ns - self.capture.meta['start_monotonic_ns'] < self.selected['min_seconds'] * 1e9:
                        raise ValueError('本条未达到最短录制时间')
                    self._finish()
            elif replay and not self.episode:
                self._begin_replay()
        except Exception as exc:
            self.message = str(exc)
            print('QUEST_COLLECTION', self.message, flush=True)

    def state(self):
        stage = self.selected['stages'][self.stage if self.episode else 0]
        state = {'strategy': self.selected['name'], 'instruction': self.selected['instruction'],
                 'stage': stage['name'], 'prompt': stage['prompt'],
                 'recording': self.episode is not None, 'message': self.message,
                 'episode': self.episode.name if self.episode else None, 'dual': self.arm == 'dual'}
        if 'training_episodes' in self.selected:
            state['progress'] = f"{self.collected}/{self.selected['training_episodes']}"
        if self.replay is not None:
            state['replay'] = self.replay.copy()
        return state

    def close(self):
        self.exit_replay()
        if self.episode:
            try:
                self._finish('session_ended')
            finally:
                self._stop_recorder()
        else:
            self._stop_recorder()
