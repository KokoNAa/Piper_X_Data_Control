#!/usr/bin/env python3
"""Convert one existing episode into a separate validation tree, preserving source."""
import argparse,copy,hashlib,json,struct,time
from pathlib import Path
import cv2,numpy as np
import rosbag2_py
from rclpy.serialization import serialize_message,deserialize_message
from rosidl_runtime_py.utilities import get_message
from piperx_shell_capture.annotations import load_episode_metadata,save_review
from piperx_shell_capture.core import atomic_json,sha256
from piperx_shell_capture.image_codec import storage_config,storage_message,CAMERAS
from piperx_shell_capture.quality import seal,inspect_episode


def digest_add(digest,topic,timestamp,data):
    name=topic.encode();digest.update(struct.pack('>IQI',len(name),timestamp,len(data)));digest.update(name);digest.update(data)


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('source');parser.add_argument('output');parser.add_argument('--quality',type=int,default=95)
    args=parser.parse_args();source=Path(args.source).expanduser().resolve();out=Path(args.output).expanduser().resolve()
    if out==source or source in out.parents or source.name!=out.name:raise ValueError('Use a separate output tree with the same episode folder name')
    raw=json.loads((source/'episode.json').read_text());effective=load_episode_metadata(source)
    if raw['status']=='recording':raise ValueError('Source episode is still recording')
    fingerprints={name:sha256(source/name) for name in ['episode.json','index.jsonl','checksums.json']}
    raw_stats={str(p.relative_to(source)):(p.stat().st_size,p.stat().st_mtime_ns) for p in (source/'raw').glob('*') if p.is_file()}
    capture_cfg=copy.deepcopy(raw['config']);capture_cfg['output_root']=str(out.parent)
    capture_cfg['image_storage']=dict(codec='jpeg',jpeg_quality=args.quality,chroma_subsampling='444')
    stored=storage_config(capture_cfg)
    mapping={spec['topic']:key for key,spec in capture_cfg['streams'].items()}
    out.mkdir(parents=True,exist_ok=False)
    reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(source/'raw'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    topics=reader.get_all_topics_and_types();writer=rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(out/'raw'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    topic_types={t.name:t.type for t in topics}
    for topic in topics:
        key=mapping.get(topic.name);spec=stored['streams'][key] if key in CAMERAS else {'topic':topic.name,'type':topic.type}
        writer.create_topic(rosbag2_py.TopicMetadata(name=spec['topic'],type=spec['type'],serialization_format='cdr'))
    source_digest=hashlib.sha256();camera={};original_bytes=0;compressed_bytes=0;encode_ms=[];message_counts={}
    begin=time.monotonic()
    while reader.has_next():
        topic,data,timestamp=reader.read_next();key=mapping.get(topic);message_counts[topic]=message_counts.get(topic,0)+1
        if key in CAMERAS:
            msg=deserialize_message(data,get_message(topic_types[topic]));packet,info=storage_message(key,msg,capture_cfg)
            destination=stored['streams'][key]['topic'];writer.write(destination,serialize_message(packet),timestamp)
            assert packet.header==msg.header
            camera[(topic,timestamp)]=dict(info,stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec,
                                          frame_id=msg.header.frame_id,height=msg.height,width=msg.width)
            original_bytes+=len(msg.data);compressed_bytes+=len(packet.data);encode_ms.append(info['jpeg_encode_ms'])
        else:
            writer.write(topic,data,timestamp);digest_add(source_digest,topic,timestamp,data)
    writer=None;reader=None
    with (out/'index.jsonl').open('x') as output:
        for line in (source/'index.jsonl').open():
            row=json.loads(line);key=row['stream']
            if key in CAMERAS:
                original=capture_cfg['streams'][key]['topic'];info=camera[(original,row['receive_ros_ns'])]
                assert info['stamp']==row['source_timestamp_ns'] and info['frame_id']==row['frame_id']
                row.update({k:v for k,v in info.items() if k not in ['stamp','frame_id','height','width']},
                           storage_topic=stored['streams'][key]['topic'],storage_type=stored['streams'][key]['type'])
                output.write(json.dumps(row,ensure_ascii=False)+'\n')
            else:output.write(line)  # exactly preserve non-image index rows
    meta=copy.deepcopy(raw);meta.update(config=stored,capture_config=capture_cfg,image_storage=stored['image_storage'],
        storage_derivation=dict(source=str(source),source_sha256=fingerprints,codec_source_sha256=sha256(Path(__file__).resolve().parents[1]/'piperx_shell_capture/image_codec.py'),
                                converter_sha256=sha256(Path(__file__)),note='Validation copy, not an independent demonstration; original headers and receipt timestamps retained'))
    atomic_json(out/'episode.json',meta)
    if (source/'calibration.yaml').exists():(out/'calibration.yaml').write_bytes((source/'calibration.yaml').read_bytes())
    # Read back every stored message rather than relying on the write path.
    check=rosbag2_py.SequentialReader();check.open(rosbag2_py.StorageOptions(uri=str(out/'raw'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    reverse={spec['topic']:key for key,spec in stored['streams'].items()};destination_digest=hashlib.sha256();read_images=0
    while check.has_next():
        topic,data,timestamp=check.read_next();key=reverse.get(topic)
        if key in CAMERAS:
            packet=deserialize_message(data,get_message('sensor_msgs/msg/CompressedImage'))
            original=capture_cfg['streams'][key]['topic'];info=camera[(original,timestamp)]
            assert packet.header.stamp.sec*1_000_000_000+packet.header.stamp.nanosec==info['stamp']
            assert packet.header.frame_id==info['frame_id']
            decoded=cv2.imdecode(np.frombuffer(packet.data,dtype=np.uint8),cv2.IMREAD_COLOR)
            assert decoded.shape[:2]==(info['height'],info['width']);read_images+=1
        else:digest_add(destination_digest,topic,timestamp,data)
    check=None
    assert source_digest.digest()==destination_digest.digest()
    assert read_images==len(camera)
    seal(out)
    if effective.get('offline_review'):
        review=copy.deepcopy(effective['offline_review'])
        review['annotator']='storage_conversion_from:'+review['annotator']
        review['copied_visual_annotation']=dict(source_annotation_revision=effective['annotation_revision'],
            source=str(source),note='Original human labels transferred unchanged; not a new human annotation')
        q=save_review(out,review)
    else:q=inspect_episode(out)
    assert all(sha256(source/name)==digest for name,digest in fingerprints.items())
    assert raw_stats=={str(p.relative_to(source)):(p.stat().st_size,p.stat().st_mtime_ns) for p in (source/'raw').glob('*') if p.is_file()}
    original_total=sum(p.stat().st_size for p in source.rglob('*') if p.is_file())
    converted_total=sum(p.stat().st_size for p in out.rglob('*') if p.is_file())
    report=dict(source=str(source),output=str(out),jpeg_quality=args.quality,chroma_subsampling='444',
        original_GiB=original_total/1024**3,converted_GiB=converted_total/1024**3,reduction_factor=original_total/converted_total,
        original_image_bytes=original_bytes,jpeg_image_bytes=compressed_bytes,images_verified=read_images,
        non_image_message_bytes_identical=True,headers_and_timestamps_preserved=True,non_image_digest=source_digest.hexdigest(),
        original_files_unchanged=True,encode_ms_p95=float(np.percentile(encode_ms,95)),elapsed_s=time.monotonic()-begin,
        data_quality_pass=q['data_quality_pass'],errors=q['errors'])
    atomic_json(out.parent/'conversion_report.json',report);print(json.dumps(report,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
