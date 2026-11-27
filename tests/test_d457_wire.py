from types import SimpleNamespace as Obj
import json
import struct
import zlib
import numpy as np
import pytest
from d457_camera.wire import Decoder, packet, unpack_zlib, image_array, cloud_array

def test_arbitrary_packet_boundaries_and_truncation():
    raw=packet({"type":"state"},b"abc")+packet({"type":"image"},bytes(range(255)))
    decoder=Decoder();out=[]
    for b in raw:out+=decoder.feed(bytes([b]))
    decoder.finish()
    assert out==[({"type":"state"},b"abc"),({"type":"image"},bytes(range(255)))]
    decoder.feed(raw[:-1])
    with pytest.raises(ValueError):decoder.finish()
    with pytest.raises(ValueError):Decoder().feed(struct.pack("!4sII",b"D457",100000,0))

def test_compression_limits():
    assert unpack_zlib(zlib.compress(b"sensor"))==b"sensor"
    with pytest.raises(ValueError):unpack_zlib(zlib.compress(b"x"*200),100)
    with pytest.raises(ValueError):unpack_zlib(zlib.compress(b"x")[:-2])

def test_depth_big_endian_padded_rows():
    message=Obj(width=2,height=2,step=6,is_bigendian=True,encoding="16UC1",
                data=struct.pack(">HHHHHH",1000,2500,999,3000,0,999))
    assert image_array(message).tolist()==[[1000,2500],[3000,0]]

@pytest.mark.parametrize("big",[False,True])
def test_cloud_field_layout_padding_nan_and_colour(big):
    order=">" if big else "<"
    fields=[Obj(name=n,offset=o,datatype=d) for n,o,d in [("z",0,7),("rgb",4,7),("x",8,7),("y",12,7)]]
    one=struct.pack(order+"fIff",2.,0x12ABEF,1.,-.5)
    invalid=struct.pack(order+"fIff",float("nan"),0,2.,3.)
    msg=Obj(height=2,width=1,point_step=16,row_step=20,is_bigendian=big,fields=fields,data=one+b"pad!"+invalid+b"pad!")
    got=cloud_array(msg)
    assert got.shape==(1,6)
    assert got[0].tolist()==[1.,-.5,2.,18.,171.,239.]
