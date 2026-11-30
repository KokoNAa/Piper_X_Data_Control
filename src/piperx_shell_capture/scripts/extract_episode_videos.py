#!/usr/bin/env python3
"""Export closed ROS capture images to viewing MP4s without changing source data."""
import argparse
import bisect
import csv
import hashlib
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np

from piperx_shell_capture.annotations import frame_index
from piperx_shell_capture.annotation_gui import BagImages


def sha(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for part in iter(lambda: stream.read(8 * 1024 * 1024), b''):
            value.update(part)
    return value.hexdigest()


def write_json(path, data):
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    temporary.replace(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('episode', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--fps', type=float, default=30.0)
    parser.add_argument('--show-time', action='store_true', help='Overlay elapsed time; off by default')
    parser.add_argument('--combined-only', action='store_true', help='Export only the paired viewing MP4')
    args = parser.parse_args()
    assert 1 <= args.fps <= 60
    source = args.episode.expanduser().resolve()
    output = args.output.expanduser().resolve()
    assert output != source and source not in output.parents
    meta = json.loads((source / 'episode.json').read_text())
    assert meta['status'] != 'recording', 'Source capture must be closed'
    assert (source / 'checksums.json').exists(), 'Source capture sealing is not complete'
    output.mkdir(parents=True, exist_ok=False)
    progress_path = output / 'progress.json'
    started = time.monotonic()

    def progress(stage, **extra):
        value = dict(stage=stage, episode_id=meta['episode_id'], **extra)
        write_json(progress_path, value)
        print(json.dumps(value), flush=True)

    progress('verifying_source')
    source_files = [source / name for name in ('episode.json', 'index.jsonl', 'checksums.json')]
    source_files += sorted(path for path in (source / 'raw').iterdir() if path.is_file())
    before = {str(path.relative_to(source)): sha(path) for path in source_files}
    rows = frame_index(source, meta)
    views = ('fixed_rgb', 'right_rgb')
    assert set(rows) == set(views) and all(rows[view] for view in views)
    for view in views:
        assert not any(row.get('error') for row in rows[view]), f'Invalid source frames: {view}'
        rows[view].sort(key=lambda row: row['receive_monotonic_ns'])
    times = {view: [row['receive_monotonic_ns'] for row in rows[view]] for view in views}
    begin = min(times[view][0] for view in views)
    end = max(times[view][-1] for view in views)
    count = math.floor((end - begin) / 1e9 * args.fps) + 1
    relative_start = (begin - meta['start_monotonic_ns']) / 1e9
    cv2.setNumThreads(2)
    bags = BagImages(source, meta['config'])
    writers = {}
    mapping_file = None
    try:
        example = {view: bags.image(rows[view][0]) for view in views}
        dimensions = {view: (image.shape[1], image.shape[0]) for view, image in example.items()}
        assert dimensions['fixed_rgb'] == dimensions['right_rgb'], 'Combined view requires matching dimensions'
        width, height = dimensions['fixed_rgb']
        filenames = {'fixed_rgb': 'fixed_camera.mp4', 'right_rgb': 'wrist_camera.mp4',
                     'side_by_side': 'side_by_side.mp4'}
        if args.combined_only:
            filenames = {'side_by_side': 'side_by_side.mp4'}
        for name, filename in filenames.items():
            size = (width * 2, height) if name == 'side_by_side' else (width, height)
            writers[name] = cv2.VideoWriter(str(output / filename),
                                            cv2.VideoWriter_fourcc(*'avc1'), args.fps, size)
            assert writers[name].isOpened(), f'H.264 encoder unavailable: {name}'
        for view in views:
            with (output / f'{view}_source_timestamps.csv').open('w', newline='') as stream:
                csv_writer = csv.writer(stream)
                csv_writer.writerow(['source_frame_index', 'receive_monotonic_ns', 'receive_ros_ns', 'source_timestamp_ns'])
                for index, row in enumerate(rows[view]):
                    csv_writer.writerow([index] + [row[key] for key in
                        ('receive_monotonic_ns', 'receive_ros_ns', 'source_timestamp_ns')])
        mapping_file = (output / 'video_frame_mapping.csv').open('w', newline='')
        mapping = csv.writer(mapping_file)
        mapping.writerow(['video_frame_index', 'relative_to_recording_seconds',
                          'fixed_source_frame_index', 'wrist_source_frame_index'])
        cached = {}
        bad_intervals = {view: 0 for view in views}
        for frame in range(count):
            stamp = begin + round(frame * 1e9 / args.fps)
            pictures = {}
            used = []
            for view in views:
                index = bisect.bisect_right(times[view], stamp) - 1
                if index < 0 or (stamp - times[view][index]) / 1e9 > meta['config']['quality']['stale_seconds']:
                    image = np.zeros((height, width, 3), dtype=np.uint8)
                    cv2.putText(image, 'No timely source frame', (20, height // 2),
                                cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 1)
                    used.append(-1)
                    bad_intervals[view] += 1
                else:
                    if cached.get(view, (None,))[0] != index:
                        rgb = bags.image(rows[view][index])
                        assert rgb.shape == (height, width, 3)
                        cached[view] = (index, cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                    image = cached[view][1]
                    used.append(index)
                pictures[view] = image
                if view in writers:
                    writers[view].write(image)
            joined = np.hstack([pictures[view] for view in views])
            cv2.rectangle(joined, (0, 0), (width * 2, 29), (15, 15, 15), -1)
            seconds = relative_start + frame / args.fps
            label = f'Fixed D435 | t={seconds:.2f}s' if args.show_time else 'Fixed D435'
            cv2.putText(joined, label, (10, 21),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
            cv2.putText(joined, 'Wrist D405', (width + 10, 21),
                        cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
            writers['side_by_side'].write(joined)
            if frame == count // 2:
                assert cv2.imwrite(str(output / 'preview.jpg'), joined)
            mapping.writerow([frame, f'{seconds:.9f}', *used])
            if frame % 300 == 0:
                progress('encoding', frames_written=frame + 1, total_frames=count,
                         elapsed_seconds=round(time.monotonic() - started, 1))
        progress('finalizing', frames_written=count, total_frames=count)
    finally:
        if mapping_file:
            mapping_file.close()
        for writer in writers.values():
            writer.release()
        bags.close()
    progress('verifying_videos', frames_written=count, total_frames=count)
    videos = {}
    for name, filename in filenames.items():
        path = output / filename
        video = cv2.VideoCapture(str(path))
        assert video.isOpened(), f'Cannot open exported video: {path}'
        fps = video.get(cv2.CAP_PROP_FPS)
        size = [int(video.get(key)) for key in (cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT)]
        decoded = 0
        while True:
            ok, picture = video.read()
            if not ok:
                break
            decoded += 1
        video.release()
        assert decoded == count, (filename, decoded, count)
        assert abs(fps - args.fps) < .001
        videos[name] = dict(path=str(path), sha256=sha(path), bytes=path.stat().st_size,
                            width=size[0], height=size[1], fps=fps,
                            decoded_frames=decoded, duration_seconds=decoded / fps)
    after = {str(path.relative_to(source)): sha(path) for path in source_files}
    assert before == after, 'Source fingerprint changed during export'
    report = dict(status='verified', source=str(source), episode_id=meta['episode_id'],
                  source_status=meta['status'], source_unchanged=True,
                  source_sha256=before, source_frame_counts={view: len(rows[view]) for view in views},
                  output=str(output), videos=videos, video_codec='H.264/MP4',
                  visible_time_overlay=args.show_time,
                  timeline='30 Hz common receipt-time grid; latest preceding source frame; no source mutation',
                  frames_without_timely_source=bad_intervals,
                  timestamp_sidecars=['fixed_rgb_source_timestamps.csv', 'right_rgb_source_timestamps.csv',
                                      'video_frame_mapping.csv'],
                  elapsed_seconds=time.monotonic() - started, robot_commands_sent=0)
    write_json(output / 'report.json', report)
    notes = ['Source episode: ' + meta['episode_id'],
             'side_by_side.mp4: fixed D435 on left, wrist D405 on right.',
             'Visible elapsed time: ' + ('shown' if args.show_time else 'hidden'),
             'Viewing copies use a common receipt-time grid. Source timestamps are in CSV files.',
             'Original capture is unchanged and still marked aborted.']
    if not args.combined_only:
        notes.append('fixed_camera.mp4 / wrist_camera.mp4: individual views.')
    (output / 'README.txt').write_text('\n'.join(notes) + '\n')
    progress('completed', report=str(output / 'report.json'), videos=videos)


if __name__ == '__main__':
    main()
