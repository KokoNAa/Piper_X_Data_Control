"""Task semantics and annotation checks, independent of ROS and robot control."""
from itertools import permutations

POSITIONS = ('left', 'center', 'right')
COLORS = ('red', 'green', 'blue')
PROFILES = {
    'shell': {
        'name': 'PiperX-Shell-Touch-v1', 'targets': POSITIONS,
        'stages': ('cue_start', 'cue_end', 'occlusion_complete', 'scene_clear',
                   'execute_start', 'first_contact', 'task_complete'),
        'instruction': '记住球的位置，遮挡后触碰盖住球的杯子。',
        'hints': {
            'cue_start': '球已可见、手退出、机械臂在统一起点；标记后保持展示',
            'cue_end': '展示结束，现在开始罩杯',
            'occlusion_complete': '三杯均落位，球完全遮住',
        },
    },
    'rc3': {
        'name': 'PiperX-RC3-Touch-v1', 'targets': COLORS,
        'stages': ('cue_start', 'cue_end', 'cue_removed', 'choices_ready',
                   'scene_clear', 'execute_start', 'first_contact', 'task_complete'),
        'instruction': '记住展示物的颜色，提示移除后触碰同色方块。',
        'hints': {
            'cue_start': '中央提示色块已可见、手退出；三个候选方块仍遮挡，机械臂在统一起点',
            'cue_end': '展示结束，现在开始移除提示物',
            'cue_removed': '提示物已离开所有相机，候选仍遮挡；开始空白等待',
            'choices_ready': '空白等待完成，三个彩色候选已全部显露且位置与映射一致',
        },
    },
}
COMMON_HINTS = {
    'scene_clear': '摆放人员与工具退出，标记后保持等待',
    'execute_start': '标记后才允许开始拖动',
    'first_contact': '人确认末端首次接触候选物',
    'task_complete': '接触保持达到规定时长，人确认完成',
}


def task_key(cfg):
    schema = cfg.get('schema')
    for task in PROFILES:
        if schema == f'piperx.{task}.config.v1':
            return task
    raise ValueError('unsupported configuration schema')


def profile(cfg):
    base = PROFILES[task_key(cfg)]
    if cfg.get('workflow') == 'rc3_teach_then_replay':
        if task_key(cfg) != 'rc3':
            raise ValueError('teach-then-replay is an RC3 workflow')
        return dict(base, stages=('cue_start', 'cue_end', 'cue_removed', 'choices_ready',
                                 'teaching_start', 'teaching_end', 'execute_ready',
                                 'execute_start', 'first_contact', 'task_complete'))
    return base


def staged_replay(cfg):
    return cfg.get('workflow') == 'rc3_teach_then_replay'


def history_ranges(meta):
    events = {e['event']: e['monotonic_ns'] for e in meta['events']}
    if staged_replay(meta['config']):
        return [(events['cue_start'], events['teaching_start']),
                (events['execute_ready'], events['task_complete']+1)]
    return None


def event_topic(cfg):
    return f'/{task_key(cfg)}_capture/events'


def capture_mode_metadata(mode):
    if mode == 'drag':
        return {'action_provenance': 'measured_trajectory', 'execution_source': 'human_drag'}
    if mode == 'replay':
        return {'action_provenance': 'recorded_command_and_feedback',
                'execution_source': 'external_joint_command_replay'}
    if mode == 'native_replay':
        return {'action_provenance': 'measured_trajectory',
                'execution_source': 'robot_teach_button_replay'}
    raise ValueError(f'unknown capture mode: {mode}')


def stage_hint(cfg, stage, mode=None):
    if staged_replay(cfg):
        hints = {
            'teaching_start': '候选已摆准；先回车标记准备段，然后才开始本体手拖示教，期间不用按键',
            'teaching_end': '结束并保存本体示教，回到电脑输入 done；这一遍不作正式动作监督',
            'execute_ready': '手和工具退出、候选按标记复原、机械臂已停稳；回车进入正式回放准备',
            'execute_start': '静止等待至少规定时长后回车；成功进入正式录制提示后，再现场按按钮回放',
        }
        if stage in hints:
            return hints[stage]
    if mode == 'native_replay':
        if stage == 'scene_clear':
            return '手与挡板退出画面，机械臂保持本条起点静止；此时尚不触发本体回放'
        if stage == 'execute_start':
            return '静止等待已满后标记；看到下一步 first_contact 后，才现场触发本体回放'
    return profile(cfg)['hints'].get(stage, COMMON_HINTS.get(stage, ''))


def timing_rules(cfg):
    rules = [('cue_end', 'cue_start', 'min_cue_seconds'),
             ('execute_start', 'scene_clear', 'min_clear_delay_seconds'),
             ('task_complete', 'first_contact', 'min_hold_seconds')]
    if task_key(cfg) == 'rc3':
        rules.append(('choices_ready', 'cue_removed', 'min_blank_seconds'))
    if staged_replay(cfg):
        rules = [r for r in rules if r[1] != 'scene_clear']
        rules.extend([('execute_ready', 'teaching_end', 'min_clear_delay_seconds'),
                      ('execute_start', 'execute_ready', 'min_clear_delay_seconds')])
    return rules


def episode_annotations(cfg, args):
    task = task_key(cfg)
    if args.target not in profile(cfg)['targets']:
        raise ValueError(f'{task}: invalid target {args.target}')
    if task == 'shell':
        return {}
    colors = getattr(args, 'layout_colors', None)
    if colors is None or sorted(colors) != sorted(COLORS):
        raise ValueError('RC3 requires --layout-colors with red green blue each exactly once (left to right)')
    return {
        'target_color': args.target,
        'target_position': POSITIONS[colors.index(args.target)],
        'layout_colors_left_to_right': list(colors),
        'position_frame': 'fixed_camera_image_left_to_right',
        'cue_kind': 'physical_color_sample_at_common_central_location',
        'success_definition': 'operator confirmed touching only the matching-color block and holding',
        'annotation_only_fields': ['target', 'target_color', 'target_position',
                                   'layout_colors_left_to_right', 'layout_id', 'group_id'],
        'benchmark_equivalent': False,
    }


def check_existing_episode(old, cfg, args, annotations):
    """Keep every layout/group in one split and reject silent remapping."""
    if old.get('task') != profile(cfg)['name']:
        raise ValueError('dataset contains another task; use a separate output_root')
    if bool(old.get('simulated')) != cfg['simulated']:
        raise ValueError('dataset contains a different simulation/hardware mode')
    if old['layout_id'] == args.layout:
        if old['split'] != args.split:
            raise ValueError('layout already belongs to another split')
        if task_key(cfg) == 'rc3' and old.get('layout_colors_left_to_right') != annotations['layout_colors_left_to_right']:
            raise ValueError('layout color mapping changed; use a new layout ID')
    if old['group_id'] == args.group:
        if old['layout_id'] != args.layout or old['split'] != args.split:
            raise ValueError('group already belongs to another layout/split')
    if (old['group_id'], old['target'], old['repeat']) == (args.group, args.target, args.repeat) and old.get('outcome') == 'success':
        raise ValueError('successful group/target/repeat already exists; choose a new repeat')


def balanced_color_layouts(count, rng):
    """Cycle all six permutations, balancing each color's spatial positions."""
    result = []
    while len(result) < count:
        cycle = list(permutations(COLORS))
        rng.shuffle(cycle)
        result.extend(cycle)
    return result[:count]
