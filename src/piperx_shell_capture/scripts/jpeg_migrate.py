#!/usr/bin/env python3
"""Verified replacement of closed RAW episodes. No ROS nodes or arm commands.

Without --apply this only inventories the dataset. With --apply, each original
bag is removed only after the replacement is read back, metadata/labels/exports
are verified, and the original metadata and hashes are durably archived.
Run with the desktop collection platform closed.
"""
import argparse
import copy
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import time

from jpeg_convert_test import main as convert_main
from piperx_shell_capture.annotations import base_fingerprints, load_episode_metadata, validate_review, frame_index
from piperx_shell_capture.core import atomic_json, sha256
from piperx_shell_capture.image_codec import CAMERAS
from piperx_shell_capture.quality import inspect_episode, seal


def size(path):
    return sum(p.stat().st_size for p in path.rglob('*') if p.is_file())


def durable(path):
    """Flush every new output file before allowing the old bag to be removed."""
    for p in path.rglob('*'):
        if p.is_file():
            with p.open('rb') as f:
                os.fsync(f.fileno())
    for p in [path]+[x for x in path.rglob('*') if x.is_dir()]:
        fd = os.open(p, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)


def snapshot(source):
    return {str(p.relative_to(source)): (p.stat().st_size, p.stat().st_mtime_ns)
            for p in source.rglob('*') if p.is_file()}


def migrate(source, stage, audit):
    before = snapshot(source)
    original_size = size(source)
    old = load_episode_metadata(source)
    old_quality = inspect_episode(source, write=False)
    original = json.loads((source/'episode.json').read_text())
    assert original['status'] != 'recording'
    assert all(original['config']['streams'][k]['type'] == 'sensor_msgs/msg/Image'
               for k in CAMERAS if k in original['config']['streams'])
    audit.mkdir(exist_ok=False)
    # Preserve every non-bag original, including annotation revision history and
    # export arrays. The original checksums retain the original bag hashes.
    for p in source.iterdir():
        if p.name == 'raw':
            continue
        if p.is_dir():
            shutil.copytree(p, audit/p.name)
        else:
            shutil.copy2(p, audit/p.name)
    print('VERIFY_SOURCE', source.name, flush=True)
    manifest = json.loads((source/'checksums.json').read_text())
    for relative, expected in manifest.items():
        p = source/relative
        assert p.is_file() and sha256(p) == expected, 'Source checksum mismatch: '+str(p)
    sys.argv = ['jpeg_convert_test.py', str(source), str(stage), '--quality', '95']
    convert_main()  # Converts and reads back EVERY image and non-image packet.
    conversion_report = json.loads((stage.parent/'conversion_report.json').read_text())
    assert conversion_report['images_verified'] > 0
    assert conversion_report['non_image_message_bytes_identical']
    assert conversion_report['headers_and_timestamps_preserved']
    # The sample converter produces a new review. Restore the complete original
    # revision history instead, rebinding only its immutable-base fingerprints.
    if (stage/'annotations').exists():
        shutil.rmtree(stage/'annotations')
    meta = json.loads((stage/'episode.json').read_text())
    meta['config']['output_root'] = str(source.parent)
    meta['capture_config'] = copy.deepcopy(original.get('capture_config', original['config']))
    meta['storage_derivation'].update(
        source=str(source), original_metadata_archive=str(audit),
        note='In-place storage migration of the same demonstration; original timestamps and human labels retained',
        migration_script_sha256=sha256(Path(__file__)))
    atomic_json(stage/'episode.json', meta)
    # Seal the immutable bag/index/base before reattaching mutable label overlays.
    seal(stage)
    fingerprints = base_fingerprints(stage)
    frames = frame_index(stage, meta)
    original_annotations = source/'annotations'
    if original_annotations.exists():
        (stage/'annotations').mkdir()
        for p in original_annotations.glob('*.json'):
            if p.name == 'active.json':
                continue
            review = json.loads(p.read_text())
            original_review = copy.deepcopy(review)
            review['base_sha256'] = fingerprints
            review['storage_migration'] = dict(original_annotation_sha256=sha256(p),
                original_base_sha256=original_review['base_sha256'], original_metadata_archive=str(audit))
            validate_review(meta, review, frames)
            for key, value in original_review.items():
                if key != 'base_sha256':
                    assert review[key] == value, key
            atomic_json(stage/'annotations'/p.name, review)
        active = json.loads((original_annotations/'active.json').read_text())
        active['sha256'] = sha256(stage/'annotations'/active['revision'])
        atomic_json(stage/'annotations/active.json', active)
    # Copy old exports without changing action/state arrays or any frame index.
    export_checks = []
    for p in source.iterdir():
        if not p.name.startswith('export_') or not p.is_dir():
            continue
        dest = stage/p.name
        shutil.copytree(p, dest)
        fm = json.loads((dest/'frames.json').read_text())
        for key, rows in fm.items():
            for row in rows:
                row.update(storage_topic=meta['config']['streams'][key]['topic'],
                           storage_type=meta['config']['streams'][key]['type'])
        atomic_json(dest/'frames.json', fm)
        em = json.loads((dest/'metadata.json').read_text())
        em['image_storage'] = meta['image_storage']
        atomic_json(dest/'metadata.json', em)
        assert sha256(p/'samples.npz') == sha256(dest/'samples.npz')
        old_frames = json.loads((p/'frames.json').read_text())
        for key, rows in old_frames.items():
            assert len(rows) == len(fm[key])
            for a, b in zip(rows, fm[key]):
                assert {k:v for k,v in a.items() if k not in ('storage_topic','storage_type')} == {
                    k:v for k,v in b.items() if k not in ('storage_topic','storage_type')}
        export_checks.append(p.name)
    known = {'raw','episode.json','index.jsonl','checksums.json','quality.json','annotations','calibration.yaml'}
    for p in source.iterdir():
        if p.name in known or p.name.startswith('export_'):
            continue
        if p.is_dir():
            shutil.copytree(p, stage/p.name)
        else:
            shutil.copy2(p, stage/p.name)
    new = load_episode_metadata(stage)
    for key, value in old.items():
        if key in ('config','capture_config','image_storage','storage_derivation','offline_review'):
            continue
        assert new[key] == value, 'Changed metadata: '+key
    if 'offline_review' in old:
        for key, value in old['offline_review'].items():
            if key != 'base_sha256':
                assert new['offline_review'][key] == value, 'Changed review: '+key
    quality = inspect_episode(stage)
    assert quality['data_quality_pass'] == old_quality['data_quality_pass']
    assert quality['errors'] == old_quality['errors'], (old_quality['errors'], quality['errors'])
    for key, old_stream in old_quality['streams'].items():
        for field in ['messages','unique_source_stamps','duplicate_stamps','source_regressions','invalid_messages']:
            assert old_stream[field] == quality['streams'][key][field], (key, field)
    assert snapshot(source) == before, 'Source modified during conversion'
    assert stage.name == source.name
    atomic_json(audit/'installed_base_sha256.json', base_fingerprints(stage))
    durable(stage)
    durable(audit)
    report = dict(conversion_report, source=str(source), output=str(source),
        original_bytes=original_size, converted_bytes=size(stage),
        original_metadata_archive=str(audit), all_annotation_revisions_preserved=True,
        human_labels_and_event_times_unchanged=True, export_arrays_identical=export_checks,
        original_checksums_verified=True, quality_status_unchanged=True,
        annotation_revision=new.get('annotation_revision'), migration_script_sha256=sha256(Path(__file__)))
    atomic_json(audit/'verification.json', report)
    durable(audit)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root')
    parser.add_argument('--audit-root')
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    root = Path(args.root).expanduser().resolve()
    audit_root = Path(args.audit_root).expanduser().resolve() if args.audit_root else None
    assert root.is_dir()
    episodes = []
    for p in root.glob('*/episode.json'):
        meta = json.loads(p.read_text())
        if meta.get('image_storage', {}).get('codec', 'raw') == 'jpeg':
            continue  # Never recompress an existing JPEG episode.
        assert meta['status'] != 'recording', 'Active recorder: '+str(p)
        episodes.append((size(p.parent), p.parent))
    episodes.sort()
    print(json.dumps(dict(episodes=len(episodes), original_GiB=sum(n for n,_ in episodes)/1024**3,
                          apply=args.apply)), flush=True)
    if not args.apply:
        return
    assert audit_root and not audit_root.exists()
    ui = Path.home()/'agx_arm_ws/logs/collection_platform/latest.json'
    if ui.exists():
        pid = json.loads(ui.read_text())['pid']
        assert not (Path('/proc')/str(pid)).exists(), 'Close the collection platform before migration'
    audit_root.mkdir(parents=True)
    scratch = root.parent/('.'+root.name+'_jpeg_migration_'+time.strftime('%Y%m%dT%H%M%S'))
    scratch.mkdir(exist_ok=False)
    state = dict(schema='piperx.jpeg.dataset-migration.v1', started_wall_ns=time.time_ns(),
        root=str(root), audit_root=str(audit_root), total=len(episodes), completed=0,
        original_bytes=sum(n for n,_ in episodes), converted_bytes=0, robot_motion_commands_sent=0,
        status='running', results=[])
    atomic_json(audit_root/'state.json', state)
    with (root/'.capture.lock').open('a') as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        for n, source in episodes:
            state.update(current=source.name, phase='converting')
            atomic_json(audit_root/'state.json', state)
            assert shutil.disk_usage(root).free > n*.25+1024**3, 'Insufficient conversion workspace'
            stage = scratch/source.name
            report = migrate(source, stage, audit_root/source.name)
            backup = scratch/(source.name+'.original')
            state['phase'] = 'installing_verified_copy'
            atomic_json(audit_root/'state.json', state)
            source.rename(backup)
            try:
                stage.rename(source)
                assert base_fingerprints(source) == base_fingerprints_from_archive(report)
                load_episode_metadata(source)
                for directory in [root, scratch]:
                    fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY)
                    try:
                        os.fsync(fd)
                    finally:
                        os.close(fd)
            except BaseException:
                if source.exists():
                    source.rename(stage)
                backup.rename(source)
                raise
            # The fully verified JPEG bag is installed. Original metadata/hashes
            # are retained in audit_root; free the old uncompressed bag now.
            shutil.rmtree(backup)
            state['results'].append(report)
            state['completed'] += 1
            state['converted_bytes'] += report['converted_bytes']
            state['phase'] = 'verified_and_replaced'
            atomic_json(audit_root/'state.json', state)
            print('COMPLETE', state['completed'], '/', state['total'], source.name,
                  round(n/1024**3,3), '->', round(report['converted_bytes']/1024**3,3), 'GiB', flush=True)
    state.update(status='complete', finished_wall_ns=time.time_ns(), current=None,
                 free_GiB=shutil.disk_usage(root).free/1024**3)
    atomic_json(audit_root/'state.json', state)
    # A small test-converter report can remain in scratch; no original bags do.
    print('REPORT', str(audit_root/'state.json'), flush=True)


def base_fingerprints_from_archive(report):
    # Freshly computed immutable-base hashes are saved separately before rename.
    return json.loads((Path(report['original_metadata_archive'])/'installed_base_sha256.json').read_text())


if __name__ == '__main__':
    main()
