"""PEA tooling. Preview/simulate/calibrate/identify/export do not import ROS."""
import argparse
import json
from pathlib import Path
import queue
import signal
import sys
import threading
import time

from .pea import (PeaSession, balanced_plan, calibrate, exclusive_json, identify,
                  load_pea_config, preview, simulate_probe)
from .pea_tasks import PROFILES,select_task,task_id


def default_config():
    path = Path.home() / 'agx_arm_ws/pea_capture_config/hardware.yaml'
    if path.exists():
        return path
    return Path(__file__).resolve().parents[1] / 'config/pea_hardware.yaml'


def emit(kind, **values):
    print('@pea ' + json.dumps(dict(type=kind, **values), ensure_ascii=False, allow_nan=False), flush=True)


def inside(path, root):
    path = Path(path).expanduser().resolve(); root = Path(root).expanduser().resolve()
    if root not in path.parents:
        raise ValueError('output must be inside ' + str(root))
    return path


def record(cfg, fields):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from .recorder import start_spin
    from .pea_capture import PeaCapture
    # Validate task fields before subscribing or creating a directory.
    PeaSession(cfg, fields)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PeaCapture(cfg); executor, thread = start_spin(node)
    stop = threading.Event(); inbox = queue.Queue(); finished = False
    node.policy_sink = lambda message: inbox.put(json.dumps(message))
    def reader():
        for line in sys.stdin:
            inbox.put(line)
        inbox.put(None)
    threading.Thread(target=reader, daemon=True).start()
    old_signals = {s: signal.signal(s, lambda *_: stop.set()) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        deadline = time.monotonic() + 6
        while node.missing() and time.monotonic() < deadline and not stop.is_set():
            time.sleep(.1)
        if stop.is_set():
            return 130
        path = node.begin(fields)
        emit('state', path=str(path), meta=node.session.meta)
        while not stop.is_set():
            from .robot_control import StopLatch
            stop_state = StopLatch().read()
            if stop_state.get('latched') and stop_state.get('wall_time_ns', 0) > node.session.meta['started_wall_time_ns']:
                stop.set(); break
            if node.fatal or node.missing():
                emit('error', message=node.fatal or '; '.join(node.missing()))
                stop.set(); break
            times = {e['event']: e['monotonic_ns'] for e in node.session.meta['events']}
            if 'execute_start' in times and (time.monotonic_ns() - times['execute_start']) / 1e9 > cfg['task']['timeout_seconds']:
                node.finish('failure', 'task timeout'); finished = True
                emit('saved', path=str(path), outcome='failure'); break
            try:
                line = inbox.get(timeout=.1)
            except queue.Empty:
                continue
            if line is None:
                stop.set(); break
            try:
                message = json.loads(line)
                if message['action'] == 'event':
                    node.event(message['event'])
                elif message['action'] == 'probe':
                    emit('busy', message='探针运行中；中止后需现场确认停止')
                    node.probe(stop.is_set)
                elif message['action'] == 'policy_chunk':
                    if message.get('episode_id') != node.session.meta['episode_id']:
                        raise ValueError('policy episode ID mismatch')
                    if 'received_monotonic_ns' in message and time.monotonic_ns() - message['received_monotonic_ns'] > 500_000_000:
                        raise ValueError('policy packet expired in queue')
                    node.policy_chunk(message['actions'], message.get('sequence'), stop.is_set)
                elif message['action'] == 'finish':
                    node.finish(message['outcome'], message.get('note', ''),message.get('success_evidence')); finished = True
                    emit('saved', path=str(path), outcome=message['outcome']); break
                else:
                    raise ValueError('unknown PEA operation')
                emit('state', path=str(path), meta=node.session.meta)
            except Exception as exc:
                emit('rejected', message=str(exc))
                if (path / 'probe.json').exists() and not node.session.meta.get('probe'):
                    stop.set()
        if node.session and not finished:
            node.finish('aborted', 'operator stop, input EOF, stream loss or probe failure'); finished = True
            emit('saved', path=str(node.directory), outcome='aborted')
        return 0
    finally:
        if node.session and node.writer is not None and not finished:
            try:
                node.finish('aborted', 'unexpected recorder exit')
            except Exception as exc:
                emit('error', message='finalization failed: ' + str(exc))
        executor.shutdown(timeout_sec=2); thread.join(timeout=3)
        node.destroy_node(); rclpy.try_shutdown()
        for s, handler in old_signals.items():
            signal.signal(s, handler)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', default=str(default_config()))
    p.add_argument('--task',choices=tuple(PROFILES))
    sub = p.add_subparsers(dest='command', required=True)
    a = sub.add_parser('preview'); a.add_argument('--output')
    a = sub.add_parser('simulate'); a.add_argument('--gain', type=float, nargs=6, default=[1.] * 6)
    a.add_argument('--delay', type=int, default=0); a.add_argument('--seed', type=int, default=0); a.add_argument('--output', required=True)
    a = sub.add_parser('calibrate'); a.add_argument('traces', nargs='+'); a.add_argument('--output', required=True)
    a.add_argument('--drift-response-scale', nargs=6, type=float)
    a = sub.add_parser('identify'); a.add_argument('trace'); a.add_argument('reference')
    a = sub.add_parser('plan'); a.add_argument('--layouts', type=int, default=10); a.add_argument('--seed', type=int, default=0)
    a.add_argument('--output', required=True)
    a = sub.add_parser('record'); a.add_argument('--fields', required=True)
    a = sub.add_parser('export'); a.add_argument('episode'); a.add_argument('--hz', type=int, default=10); a.add_argument('--horizon', type=int, default=16)
    args = p.parse_args(argv); cfg = load_pea_config(args.config)
    cfg=select_task(cfg,args.task or task_id(cfg))
    if args.command == 'record':
        return record(cfg, json.loads(args.fields))
    if args.command == 'preview':
        report = preview(cfg)
        if args.output:
            exclusive_json(inside(args.output, cfg['simulation_root']), report)
    elif args.command == 'simulate':
        report = simulate_probe(cfg, args.gain, args.delay, seed=args.seed)
        exclusive_json(inside(args.output, cfg['simulation_root']), report)
    elif args.command == 'calibrate':
        traces = [json.loads(Path(x).expanduser().read_text()) for x in args.traces]
        report = calibrate(traces, cfg, args.drift_response_scale)
        root = cfg['simulation_root'] if report['simulated'] else cfg['output_root']
        exclusive_json(inside(args.output, root), report)
    elif args.command == 'identify':
        report = identify(json.loads(Path(args.trace).expanduser().read_text()), json.loads(Path(args.reference).expanduser().read_text()))
    elif args.command == 'plan':
        path = inside(args.output, cfg['output_root'])
        path.parent.mkdir(parents=True, exist_ok=True)
        rows = balanced_plan(args.layouts, args.seed,task_id(cfg))
        with path.open('x') as f:
            for row in rows:
                f.write(json.dumps(row) + '\n')
        report = dict(trials=len(rows), plan=str(path))
    else:
        from .pea_export import export_demonstration
        report = dict(export=str(export_demonstration(inside(args.episode, cfg['output_root']), args.hz, args.horizon)))
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
