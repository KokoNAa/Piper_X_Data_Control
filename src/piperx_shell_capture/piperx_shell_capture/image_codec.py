"""Frame-local JPEG storage; source headers and receipt times are preserved."""
import copy
import io
import time

CAMERAS=('fixed_rgb','left_rgb','right_rgb')


def storage_settings(cfg):
    settings=cfg.get('image_storage',{'codec':'raw'})
    if not isinstance(settings,dict) or settings.get('codec','raw') not in ('raw','jpeg'):
        raise ValueError('image_storage.codec must be raw or jpeg')
    if settings.get('codec','raw')=='raw':return {'codec':'raw'}
    quality=settings.get('jpeg_quality',95)
    if type(quality) is not int or not 1<=quality<=100:raise ValueError('JPEG quality must be an integer in 1..100')
    if settings.get('chroma_subsampling','444')!='444':raise ValueError('High-quality JPEG storage requires 4:4:4 color sampling')
    return dict(codec='jpeg',jpeg_quality=quality,chroma_subsampling='444',encoder='Pillow/libjpeg')


def storage_config(cfg):
    result=copy.deepcopy(cfg);settings=storage_settings(cfg);result['image_storage']=settings
    if settings['codec']=='jpeg':
        for key in CAMERAS:
            if key not in result['streams']:continue
            spec=result['streams'][key]
            if spec['type']!='sensor_msgs/msg/Image':raise ValueError('JPEG encoding requires an uncompressed source Image; double encoding is not allowed')
            spec.update(capture_topic=spec['topic'],capture_type=spec['type'],
                        topic=spec['topic']+'/jpeg',type='sensor_msgs/msg/CompressedImage')
        topics=[s['topic'] for s in result['streams'].values()]
        if len(topics)!=len(set(topics)):raise ValueError('JPEG storage topic collides with another stream')
    return result


def encode_rgb(pixels,quality=95):
    from PIL import Image
    import numpy as np
    if pixels.dtype!=np.uint8 or pixels.ndim!=3 or pixels.shape[2]!=3:raise ValueError('JPEG input must be uint8 RGB')
    output=io.BytesIO()
    Image.fromarray(pixels,'RGB').save(output,format='JPEG',quality=quality,subsampling=0,optimize=False)
    return output.getvalue()


def image_rgb(msg):
    import numpy as np
    if msg.encoding not in ('rgb8','bgr8'):raise ValueError('JPEG supports rgb8/bgr8 source images only')
    if msg.height<=0 or msg.width<=0 or msg.step<msg.width*3 or len(msg.data)!=msg.height*msg.step:
        raise ValueError('Invalid image dimensions, stride or payload')
    pixels=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
    return pixels if msg.encoding=='rgb8' else pixels[:,:,::-1].copy()


def storage_message(key,msg,cfg):
    settings=storage_settings(cfg)
    if key not in CAMERAS or settings['codec']=='raw':return msg,{}
    from sensor_msgs.msg import CompressedImage
    start=time.perf_counter();encoded=encode_rgb(image_rgb(msg),settings['jpeg_quality'])
    compressed=CompressedImage();compressed.header=copy.deepcopy(msg.header)
    compressed.format='rgb8; jpeg compressed bgr8';compressed.data=encoded
    return compressed,dict(storage_codec='jpeg',jpeg_quality=settings['jpeg_quality'],chroma_subsampling='444',
        uncompressed_payload_bytes=len(msg.data),payload_bytes=len(encoded),
        jpeg_encode_ms=(time.perf_counter()-start)*1000)
