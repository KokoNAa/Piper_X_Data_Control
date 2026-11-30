"""Versioned PEA task profiles. Legacy records remain stacking records without migration."""
import copy
import math
from pathlib import Path

STACK = 'stack_red_on_green'
LEFT = 'place_red_left_green'
LEFT_MANUAL_PROTOCOL = 'left_relation_manual_v2'
LEGACY_LEFT_EVIDENCE = ('red_lifted', 'red_in_left_target', 'green_unchanged')
PROFILES = {
    STACK: dict(label='把红块放到绿块上', instruction='把红方块放到绿方块上，然后松开夹爪。',
                success_definition='红块稳定停在绿块上，夹爪释放后保持规定时长，并在任务超时内完成。',
                spatial_reference='physical stacking', evidence=()),
    LEFT: dict(label='把红块放到绿块左边', instruction='抓起红方块，放到绿方块左边，然后松开夹爪。',
               success_definition='抓起红块后独立放在桌面，位于固定全局相机画面中绿块的左侧且不与绿块重叠；绿块保持原位，夹爪释放后稳定保持规定时长，并在任务超时内完成。',
               spatial_reference='fixed_rgb_image_left', evidence=('red_lifted', 'red_left_of_green', 'green_unchanged')),
}
EVIDENCE_LABELS = dict(red_lifted='已确认红块先被抓起离开桌面',
                       red_left_of_green='已确认红块独立放在桌面，位于绿块左侧且不与绿块重叠',
                       green_unchanged='已确认绿块保持原位')


def task_id(cfg):
    value = cfg.get('task_profile', STACK)
    if value not in PROFILES:
        raise ValueError('unknown PEA task profile: ' + str(value))
    return value


def profile(cfg):
    return PROFILES[task_id(cfg)]


def record_task(meta):
    value = meta.get('task_id', meta.get('config', {}).get('task_profile', STACK))
    if value not in PROFILES:
        raise ValueError('unknown recorded PEA task')
    return value


def select_task(cfg, value):
    if value not in PROFILES:
        raise ValueError('unknown PEA task')
    result = copy.deepcopy(cfg)
    if task_id(cfg) == LEFT and ('base_output_root' not in cfg or 'base_simulation_root' not in cfg):
        raise ValueError('left task needs explicit base data roots')
    base = Path(cfg.get('base_output_root', cfg['output_root'])).expanduser().resolve()
    sim = Path(cfg.get('base_simulation_root', cfg['simulation_root'])).expanduser().resolve()
    result.update(task_profile=value, instruction=PROFILES[value]['instruction'],
                  base_output_root=str(base), base_simulation_root=str(sim),
                  output_root=str(base if value == STACK else base.with_name(base.name + '_left')),
                  simulation_root=str(sim if value == STACK else sim.with_name(sim.name + '_left')))
    return result


def validate_task_config(cfg):
    value = task_id(cfg)
    if cfg.get('instruction') != PROFILES[value]['instruction']:
        raise ValueError('task instruction does not match selected PEA task')
    if value == LEFT or 'base_output_root' in cfg:
        expected = select_task(cfg, value)
        for key in ('output_root', 'simulation_root'):
            if Path(cfg[key]).expanduser().resolve() != Path(expected[key]):
                raise ValueError('task data root mismatch; tasks must use separate directories')


def validate_region(region, layout=None):
    if not isinstance(region, dict) or region.get('coordinate_frame') != 'fixed_rgb_image':
        raise ValueError('左侧任务需要先在固定相机画面中标记绿块中心与目标区')
    xyxy = region.get('xyxy_norm', [])
    green = region.get('green_center_norm', [])
    if len(xyxy) != 4 or len(green) != 2 or any(not isinstance(x, (int, float)) or not math.isfinite(x) for x in [*xyxy, *green]):
        raise ValueError('invalid normalized placement region')
    x0, y0, x1, y1 = xyxy
    if not (0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1 and all(0 <= x <= 1 for x in green)):
        raise ValueError('target region is outside the fixed camera image')
    if x1 >= green[0]:
        raise ValueError('目标区必须完整位于所标记绿块中心的左侧')
    if x1 - x0 > .35 or y1 - y0 > .35:
        raise ValueError('目标区过大；请限定红块中心的最终放置区域')
    if layout is not None and region.get('layout') != layout:
        raise ValueError('摆法已变化，请重新标记当前摆法的目标区')
    return region


def check_success_evidence(meta, evidence):
    if record_task(meta) == LEFT and meta.get('purpose') != 'calibration':
        protocol=meta.get('success_protocol')
        if protocol==LEFT_MANUAL_PROTOCOL:
            keys=PROFILES[LEFT]['evidence']
        elif protocol is None:
            # Retain the original acceptance rules when reading existing records.
            validate_region(meta.get('placement_region'), meta['layout'])
            keys=LEGACY_LEFT_EVIDENCE
        else:
            raise ValueError('unknown left-placement success protocol')
        if not isinstance(evidence, dict) or any(evidence.get(k) is not True for k in keys):
            raise ValueError('成功前请确认：红块被抓起、独立放在绿块左侧且不重叠、绿块保持原位')
    return copy.deepcopy(evidence or {})


def event_labels(cfg):
    if task_id(cfg) == LEFT:
        return ('确认红绿块摆放并清场', '标记红块抓取开始', '红块已放到绿块左侧并松爪', '确认稳定放置完成')
    return ('确认摆放并清场', '标记任务开始', '标记夹爪已释放', '确认稳定保持完成')
