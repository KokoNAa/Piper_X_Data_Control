import copy
import io
from types import SimpleNamespace
import numpy as np
import pytest

from piperx_shell_capture.image_codec import storage_settings,storage_config,storage_message,image_rgb,encode_rgb


def cfg():
    return {'image_storage':{'codec':'jpeg','jpeg_quality':95,'chroma_subsampling':'444'},
            'streams':{'fixed_rgb':{'topic':'/fixed/color','type':'sensor_msgs/msg/Image'},
                       'right_rgb':{'topic':'/wrist/color','type':'sensor_msgs/msg/Image'},
                       'joints':{'topic':'/joints','type':'sensor_msgs/msg/JointState'}}}


@pytest.mark.parametrize('settings',[{'codec':'h264'},{'codec':'jpeg','jpeg_quality':0},
    {'codec':'jpeg','jpeg_quality':True},{'codec':'jpeg','jpeg_quality':101},
    {'codec':'jpeg','chroma_subsampling':'420'}])
def test_invalid_storage_settings_rejected(settings):
    with pytest.raises(ValueError):storage_settings({'image_storage':settings})


def test_storage_topic_contract_preserves_capture_config_and_joints():
    capture=cfg();original=copy.deepcopy(capture);stored=storage_config(capture)
    assert capture==original
    assert stored['streams']['fixed_rgb']['topic']=='/fixed/color/jpeg'
    assert stored['streams']['right_rgb']['type']=='sensor_msgs/msg/CompressedImage'
    assert stored['streams']['fixed_rgb']['capture_topic']=='/fixed/color'
    assert stored['streams']['joints']==capture['streams']['joints']
    message=object();assert storage_message('joints',message,capture)==(message,{})
    assert storage_settings({})=={'codec':'raw'}


def test_double_jpeg_encoding_is_rejected():
    capture=cfg();capture['streams']['fixed_rgb']['type']='sensor_msgs/msg/CompressedImage'
    with pytest.raises(ValueError,match='double'):storage_config(capture)


def test_image_stride_and_bgr_order():
    data=np.array([[[10,20,30],[40,50,60]]],dtype=np.uint8)
    msg=SimpleNamespace(height=1,width=2,step=8,encoding='bgr8',data=data.tobytes()+b'xx')
    assert image_rgb(msg).tolist()==[[[30,20,10],[60,50,40]]]
    msg.step=5
    with pytest.raises(ValueError):image_rgb(msg)


def test_jpeg_444_roundtrip():
    Image=pytest.importorskip('PIL.Image');plugin=pytest.importorskip('PIL.JpegImagePlugin')
    pixels=np.zeros((48,64,3),np.uint8);pixels[:,:32]=[230,20,15];pixels[:,32:]=[20,210,45]
    jpeg=encode_rgb(pixels,95);decoded=Image.open(io.BytesIO(jpeg))
    assert decoded.size==(64,48) and plugin.get_sampling(decoded)==0
    assert np.mean(np.abs(np.asarray(decoded).astype(float)-pixels))<3
    assert len(jpeg)<pixels.nbytes


def test_ros_header_and_original_message_unchanged():
    sensor=pytest.importorskip('sensor_msgs.msg');serialization=pytest.importorskip('rclpy.serialization')
    msg=sensor.Image();msg.header.stamp.sec=123;msg.header.stamp.nanosec=987654321;msg.header.frame_id='camera_frame'
    msg.height=48;msg.width=64;msg.step=192;msg.encoding='rgb8';msg.data=bytes([220,30,20])*64*48
    original=serialization.serialize_message(msg)
    packet,info=storage_message('fixed_rgb',msg,cfg())
    assert isinstance(packet,sensor.CompressedImage) and packet.header==msg.header
    # CDR alignment padding is not canonical; compare all deserialized fields and pixels.
    assert serialization.deserialize_message(serialization.serialize_message(msg),sensor.Image)==serialization.deserialize_message(original,sensor.Image)
    assert info['uncompressed_payload_bytes']==64*48*3 and info['payload_bytes']==len(packet.data)
