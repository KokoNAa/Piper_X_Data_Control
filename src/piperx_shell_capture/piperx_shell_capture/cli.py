import argparse
import copy
import json
import os
from pathlib import Path
import random
import select
import signal
import sys
import time

import yaml

from .core import atomic_json, load_config, replay_plan, safe_id, sha256
from .tasks import PROFILES, task_key, profile, stage_hint, timing_rules, balanced_color_layouts, episode_annotations


def default_config(task='shell'):
    filename = 'rc3_hardware.yaml' if task == 'rc3' else 'hardware.yaml'
    local = Path(__file__).resolve().parent.parent / 'config' / filename
    if local.exists():
        return str(local)
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory('piperx_shell_capture')) / 'config' / filename)


def parser(task='shell'):
    p = argparse.ArgumentParser(description=f'{task.upper()} 拖动示教采集；record/doctor 不发送任何机器人控制命令')
    p.set_defaults(task_key=task)
    p.add_argument('--config', default=None)
    sub = p.add_subparsers(dest='cmd', required=True)
    init = sub.add_parser('init-config', help='copy editable hardware or isolated mock configuration')
    init.add_argument('output'); init.add_argument('--mock', action='store_true')
    init.add_argument('--output-root')
    doctor = sub.add_parser('doctor', help='observe topics without recording or moving')
    doctor.add_argument('--seconds', type=float, default=5)
    plan = sub.add_parser('plan', help='generate balanced randomized three-target collection plan')
    plan.add_argument('output'); plan.add_argument('--layouts', type=int, default=16 if task == 'rc3' else 6)
    plan.add_argument('--repeats', type=int, default=1 if task == 'rc3' else 2); plan.add_argument('--seed', type=int, default=7)
    plan.add_argument('--split', choices=['pilot', 'train', 'development', 'test'], default='pilot')
    plan.add_argument('--development-layouts', type=int, default=0,
                      help='RC3 only: reserve final layouts for development; requires --split train')
    rec = sub.add_parser('record', help='interactive phase-guided recording')
    rec.add_argument('--layout', required=True); rec.add_argument('--group', required=True)
    rec.add_argument('--target', choices=PROFILES[task]['targets'], required=True)
    if task == 'rc3':
        rec.add_argument('--layout-colors', nargs=3, required=True, metavar='COLOR',
                         help='three colors at left/center/right, e.g. red green blue')
    rec.add_argument('--repeat', type=int, default=1); rec.add_argument('--operator', default='unspecified')
    rec.add_argument('--mode', choices=['drag', 'replay', 'native_replay'], default='drag',
                     help='native_replay: observe robot-button playback; no computer motion commands')
    rec.add_argument('--split', choices=['pilot', 'train', 'development', 'test'], default='pilot')
    rec.add_argument('--episode'); rec.add_argument('--timeout', type=float, default=10)
    rec.add_argument('--auto-mock', action='store_true', help='synthetic state machine test only')
    rec.add_argument('--defer-contact-annotation', action='store_true', help='RC3 drag: stop with done, annotate contact/completion from video later')
    rec.add_argument('--teach-after-choices', action='store_true', help='RC3 native replay: record an excluded teaching pass after choices_ready')
    rec.add_argument('--gui-events', action='store_true', help='emit machine-readable recorder state for the desktop platform')
    planned = sub.add_parser('record-plan', help='record one 1-based row from a collection plan')
    planned.add_argument('plan'); planned.add_argument('--trial', type=int, required=True)
    planned.add_argument('--operator', default='unspecified'); planned.add_argument('--episode')
    planned.add_argument('--mode', choices=['drag', 'replay', 'native_replay'], default='drag')
    planned.add_argument('--timeout', type=float, default=10)
    planned.add_argument('--auto-mock', action='store_true')
    planned.add_argument('--defer-contact-annotation', action='store_true')
    planned.add_argument('--teach-after-choices', action='store_true')
    planned.add_argument('--gui-events', action='store_true')
    annotate = sub.add_parser('annotate', help='offline two-camera contact/completion review; never controls the arm')
    annotate.add_argument('episode'); annotate.add_argument('--annotator', default='operator01')
    ins = sub.add_parser('inspect'); ins.add_argument('episode')
    exp = sub.add_parser('export'); exp.add_argument('episode')
    exp.add_argument('--hz', type=float, default=10); exp.add_argument('--horizon', type=int, default=4)
    mock = sub.add_parser('mock'); mock.add_argument('--target', choices=PROFILES[task]['targets'], default=PROFILES[task]['targets'][0])
    replay = sub.add_parser('replay', help='default: offline preview; --execute publishes joint targets')
    replay.add_argument('episode'); replay.add_argument('--speed-scale', type=float)
    replay.add_argument('--execute', action='store_true')
    replay.add_argument('--wait-for-execute', action='store_true', help='wait for recorder execute_start event')
    replay.add_argument('--event-episode', help='episode ID of the NEW recording that releases replay')
    replay.add_argument('--output', help='save offline replay plan as JSON')
    return p


def generate_plan(args):
    if args.layouts < 1 or args.repeats < 1:
        raise ValueError('positive layouts/repeats required')
    rng = random.Random(args.seed)
    task = args.task_key
    if args.development_layouts < 0 or args.development_layouts >= args.layouts:
        raise ValueError('development-layouts must be nonnegative and smaller than layouts')
    if args.development_layouts and (task != 'rc3' or args.split != 'train'):
        raise ValueError('development-layouts requires RC3 --split train')
    color_layouts = balanced_color_layouts(args.layouts, rng) if task == 'rc3' else None
    rows = []
    for layout in range(args.layouts):
        split = 'development' if args.development_layouts and layout >= args.layouts-args.development_layouts else args.split
        lid = f'{args.split}_layout_{layout:03d}' if task == 'shell' else f'rc3_{args.split}_layout_{layout:03d}'
        for repeat in range(1, args.repeats+1):
            targets = list(PROFILES[task]['targets']); rng.shuffle(targets)
            for target in targets:
                row = {'layout_id': lid, 'group_id': f'{lid}_r{repeat:02d}',
                       'repeat': repeat, 'target': target, 'split': split,
                       'task': PROFILES[task]['name'], 'trial': len(rows)+1}
                if color_layouts is not None:
                    colors = color_layouts[layout]
                    row.update(episode_annotations({'schema': 'piperx.rc3.config.v1'},
                               argparse.Namespace(target=target, layout_colors=colors)))
                rows.append(row)
    with Path(args.output).open('x') as f:
        for row in rows:
            f.write(json.dumps(row) + '\n')
    return {'path': args.output, 'trajectories': len(rows), 'seed': args.seed}


def resolve_plan(cfg, args):
    rows = [json.loads(line) for line in Path(args.plan).read_text().splitlines() if line.strip()]
    if not 1 <= args.trial <= len(rows):
        raise ValueError(f'trial must be in 1..{len(rows)}')
    row = rows[args.trial-1]
    if row.get('task') != profile(cfg)['name']:
        raise ValueError('plan task does not match collector')
    if row['split'] not in ('pilot', 'train', 'development', 'test'):
        raise ValueError('invalid plan split')
    args.layout, args.group = safe_id(row['layout_id']), safe_id(row['group_id'])
    args.target, args.repeat, args.split = row['target'], row['repeat'], row['split']
    if not isinstance(args.repeat, int) or args.repeat < 1:
        raise ValueError('plan repeat must be a positive integer')
    args.layout_colors = row.get('layout_colors_left_to_right')
    annotations = episode_annotations(cfg, args)
    if task_key(cfg) == 'rc3' and any(row.get(k) != annotations[k] for k in ('target_color', 'target_position')):
        raise ValueError('plan target color/position mismatch')
    args.plan_provenance = {'file': str(Path(args.plan).resolve()), 'sha256': sha256(args.plan), 'trial': args.trial}
    return args


def record(cfg, args):
    def gui_event(kind, **data):
        if getattr(args, 'gui_events', False):
            print('\n@capture '+json.dumps(dict(type=kind, **data), ensure_ascii=False), flush=True)
    deferred = getattr(args, 'defer_contact_annotation', False)
    staged = getattr(args, 'teach_after_choices', False)
    if staged:
        if task_key(cfg) != 'rc3' or args.mode != 'native_replay':
            raise ValueError('--teach-after-choices requires RC3 --mode native_replay')
        cfg = copy.deepcopy(cfg); cfg['workflow'] = 'rc3_teach_then_replay'
    if deferred and (task_key(cfg) != 'rc3' or not (args.mode == 'drag' or staged)):
        raise ValueError('deferred annotation requires RC3 drag or staged native replay')
    annotations = episode_annotations(cfg, args)
    print(json.dumps({'task': profile(cfg)['name'], 'target': args.target,
                      'layout': args.layout, 'group': args.group, 'split': args.split,
                      **annotations}, ensure_ascii=False, indent=2), flush=True)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from .recorder import Capture, start_spin
    from .quality import inspect_episode, seal
    if args.auto_mock:
        from .mock import verify_mock
        verify_mock(cfg)
    # Python handles Ctrl-C/SIGTERM; persist the episode before shutting ROS down.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Capture(cfg)
    executor, thread = start_spin(node)
    finished = False
    directory = None
    try:
        deadline = time.monotonic()+args.timeout
        while node.missing() and time.monotonic() < deadline:
            time.sleep(0.05)
        directory = node.begin(args)
        print(f'开始记录: {directory}', flush=True)
        if args.auto_mock:
            waits = {end: cfg['quality'][key]+0.2 for end, _, key in timing_rules(cfg)}
            waits['first_contact'] = 2.0
            if staged:
                waits.update(teaching_end=2.0, execute_ready=1.5)
            for stage in profile(cfg)['stages'][:-2] if deferred else profile(cfg)['stages']:
                delay = waits.get(stage, 0.3)
                time.sleep(delay)
                if node.fatal:
                    raise RuntimeError(node.fatal)
                node.event(stage)
                print(stage, flush=True)
            # Tail interval ensures final event has recorded feedback on both sides.
            time.sleep(2.0 if deferred else 0.1)
            node.finish('pending_annotation' if deferred else 'success', args.target,
                        note='SYNTHETIC SOFTWARE TEST; no task/robot validated')
            finished = True
        else:
            print('Enter：标记下一阶段；status：查看输入；fail/uncertain/abort：结束。', flush=True)
            print('每次按键标记当前已发生的事件；请先读提示再操作。接触和完成均由人确认。', flush=True)
            if deferred:
                print(('两遍采集：choices_ready 后进入 teaching_start 手拖示教，结束后输入 done；'
                       'execute_ready 后标记 execute_start，再手动回放。回放结束并停稳后再次输入 done，补标正式回放的接触和完成时间。'
                       if staged else '单人拖动：choices_ready 后清场，再标记 execute_start，之后开始手拖示教。'
                       '拖动期间不用按键；完成并停稳后回电脑输入 done，接触/完成时间从录像补标。'), flush=True)
            if args.mode == 'native_replay':
                print('本体按钮回放：电脑只采集反馈，不触发运动。先确认回放保留起点停顿，'
                      '首次运动必须晚于 execute_start；接触事件仍须本人观察标记。', flush=True)
            prompt_shown = False
            while not finished:
                if node.fatal:
                    raise RuntimeError(node.fatal)
                if not prompt_shown:
                    stage = node.protocol.next_stage
                    prompt = (f'{stage}（{stage_hint(cfg, stage, args.mode)}）' if stage else
                              f'输入 success {args.target} 确认只触碰正确目标；或 fail/uncertain')
                    if deferred and stage == 'first_contact':
                        prompt = ('正式录制已开始；现在现场按按钮回放。回放结束并停稳后输入 done，再补标正式接触/完成'
                                  if staged else '现在可以开始手拖示教；持续记录中。完成并停稳后输入 done，稍后看录像补标')
                    print(f'下一步: {prompt} > ', end='', flush=True)
                    gui_event('state', episode=str(directory), next_stage=stage,
                              events=list(node.protocol.events), prefix_drift_rad=node.prefix_drift,
                              ready_drift_rad=node.ready_drift)
                    prompt_shown = True
                if not select.select([sys.stdin], [], [], 0.2)[0]:
                    continue
                raw = sys.stdin.readline()
                if not raw:
                    raise EOFError('input closed')
                value = raw.strip()
                prompt_shown = False
                try:
                    if value == 'status':
                        print(json.dumps({'missing': node.missing(), 'prefix_drift_rad': node.prefix_drift}, ensure_ascii=False))
                    elif value in ('fail', 'uncertain', 'abort'):
                        node.finish({'fail': 'failure', 'abort': 'aborted'}.get(value, value), note='operator ended episode')
                        finished = True
                    elif staged and value == 'done' and node.protocol.next_stage == 'teaching_end':
                        node.event('teaching_end')
                    elif deferred and value == 'done':
                        node.finish('pending_annotation', note='Contact/completion await offline visual annotation')
                        finished = True
                    elif deferred and (value.startswith('success') or node.protocol.next_stage == 'first_contact'):
                        print('本模式不实时标接触/完成，也不直接标成功；拖动结束并停稳后输入 done。', flush=True)
                    elif value.startswith('success '):
                        node.finish('success', value.split()[1], non_target_contacts=0)
                        finished = True
                    elif not value and node.protocol.next_stage is None:
                        print(f'所有阶段已标记。请完整输入 success {args.target} 确认成功，'
                              '或输入 fail / uncertain；只按 Enter 不会保存成功。', flush=True)
                    else:
                        node.event(value or node.protocol.next_stage)
                except ValueError as exc:
                    print(f'未执行：{exc}', flush=True)
                    gui_event('rejected', message=str(exc))
    except BaseException as exc:
        if directory is not None and not finished and node.writer is not None:
            node.finish('aborted', note=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        node.destroy_node()
        rclpy.try_shutdown()
        if directory is not None:
            print('电脑录制已结束，正在检查数据并生成原始文件校验；完成后可打开补标。', flush=True)
            report = inspect_episode(directory)
            seal(directory)
            gui_event('saved', episode=str(directory), report=report)
            print(json.dumps({'episode': str(directory), 'data_quality_pass': report['data_quality_pass'],
                              'errors': report['errors'], 'warnings': report['warnings']}, ensure_ascii=False), flush=True)
    return {'episode': str(directory), 'data_quality_pass': report['data_quality_pass'],
            'annotation_pending': report.get('annotation_pending', False)}


def doctor(cfg, args):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from .recorder import Capture, start_spin
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Capture(cfg)
    executor, thread = start_spin(node)
    try:
        time.sleep(max(0.1, min(args.seconds, 30)))
        return {'simulated': cfg['simulated'], 'missing': node.missing(),
                'received_counts': node.received_counts, 'visible_topics': node.get_topic_names_and_types(),
                'robot_control_commands_sent': 0}
    finally:
        executor.shutdown(timeout_sec=3); thread.join(timeout=3)
        node.destroy_node(); rclpy.try_shutdown()


def main(argv=None, task='shell'):
    args = parser(task).parse_args(argv)
    # SIGTERM must finalize an incomplete episode, just like Ctrl-C.
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        if args.cmd == 'init-config':
            cfg = load_config(args.config or default_config(task))
            if task_key(cfg) != task:
                raise ValueError('configuration task does not match executable')
            if args.mock:
                cfg['simulated'] = True
                cfg['output_root'] = f'~/piperx_{task}_synthetic'
                cfg['tcp_frame'] = f'{task}_mock/base_link'
                for key, spec in cfg['streams'].items():
                    spec['topic'] = f'/{task}_mock/' + key
                cfg['replay']['topic'] = f'/{task}_mock/command'
            if args.output_root:
                cfg['output_root'] = args.output_root
            with Path(args.output).open('x') as f:
                yaml.safe_dump(cfg, f, allow_unicode=True, sort_keys=False)
            result = {'config': args.output, 'simulated': cfg['simulated']}
        elif args.cmd == 'plan':
            result = generate_plan(args)
        elif args.cmd == 'inspect':
            from .quality import inspect_episode
            result = inspect_episode(args.episode)
        elif args.cmd == 'annotate':
            from .annotation_gui import run_review
            return run_review(args.episode, args.annotator)
        elif args.cmd == 'export':
            from .export import export_episode
            result = {'export': str(export_episode(args.episode, args.hz, args.horizon))}
        else:
            cfg = load_config(args.config or default_config(task))
            if task_key(cfg) != task:
                raise ValueError('configuration task does not match executable')
            if args.cmd == 'doctor':
                result = doctor(cfg, args)
            elif args.cmd in ('record', 'record-plan'):
                if args.cmd == 'record-plan':
                    args = resolve_plan(cfg, args)
                result = record(cfg, args)
            elif args.cmd == 'mock':
                from .mock import run_mock
                run_mock(cfg, args.target); result = {'mock': 'stopped'}
            elif args.cmd == 'replay':
                plan = replay_plan(args.episode, cfg, args.speed_scale)
                if args.output:
                    if Path(args.output).exists():
                        raise ValueError('output exists')
                    atomic_json(args.output, plan)
                if args.execute:
                    from .replay import execute_plan
                    result = execute_plan(plan, cfg, args.wait_for_execute, args.event_episode)
                else:
                    result = {k: v for k, v in plan.items() if k not in ('positions_rad', 'time_seconds')}
                    result.update(duration_seconds=plan['time_seconds'][-1], points=len(plan['time_seconds']),
                                  robot_control_commands_sent=0, mode='offline preview')
        print(json.dumps(result, ensure_ascii=False, indent=2))
        if args.cmd in ('record', 'record-plan', 'inspect') and not result.get('data_quality_pass', True) and not result.get('annotation_pending', False):
            return 2
        if args.cmd == 'doctor' and result['missing']:
            return 2
        return 0
    except (ValueError, FileNotFoundError, FileExistsError, RuntimeError, EOFError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print('Interrupted; recording marked aborted if it had started.', file=sys.stderr)
        return 130


def rc3_main(argv=None):
    return main(argv, task='rc3')


if __name__ == '__main__':
    raise SystemExit(main())
