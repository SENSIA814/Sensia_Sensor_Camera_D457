"""Bounded binary framing over authenticated SSH; no pickle or code execution."""
import json
import struct
import zlib
import numpy as np

PREFIX = struct.Struct("!4sII")
MAGIC = b"D457"
MAX_HEADER, MAX_PAYLOAD = 65536, 16 * 1024 * 1024

def packet(header, payload=b""):
    raw = json.dumps(header, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    if len(raw) > MAX_HEADER or len(payload) > MAX_PAYLOAD:
        raise ValueError("Remote packet exceeds size limit")
    return PREFIX.pack(MAGIC, len(raw), len(payload)) + raw + payload

class Decoder:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while len(self.buffer) >= PREFIX.size:
            magic, nh, npayload = PREFIX.unpack_from(self.buffer)
            if magic != MAGIC or nh > MAX_HEADER or npayload > MAX_PAYLOAD:
                raise ValueError("Invalid D457 transport header")
            total = PREFIX.size + nh + npayload
            if len(self.buffer) < total:
                break
            header = json.loads(self.buffer[PREFIX.size:PREFIX.size + nh])
            payload = bytes(self.buffer[PREFIX.size + nh:total])
            del self.buffer[:total]
            result.append((header, payload))
        return result

    def finish(self):
        if self.buffer:
            raise ValueError("Truncated D457 packet")

def unpack_zlib(data, limit=MAX_PAYLOAD):
    decoder = zlib.decompressobj()
    result = decoder.decompress(data, limit + 1)
    if len(result) > limit or not decoder.eof or decoder.unused_data:
        raise ValueError("Invalid or oversized compressed packet")
    return result

def image_array(msg):
    """Respect ROS row padding and byte order; returns a view into the message."""
    encoding = msg.encoding.lower()
    if encoding in ("rgb8", "bgr8", "8uc3"):
        return np.ndarray((msg.height, msg.width, 3), np.uint8, buffer=msg.data,
                          strides=(msg.step, 3, 1))
    if encoding in ("mono8", "8uc1"):
        return np.ndarray((msg.height, msg.width), np.uint8, buffer=msg.data,
                          strides=(msg.step, 1))
    if encoding in ("16uc1", "mono16"):
        return np.ndarray((msg.height, msg.width), ">u2" if msg.is_bigendian else "<u2",
                          buffer=msg.data, strides=(msg.step, 2))
    raise ValueError("Unsupported image encoding: " + msg.encoding)

def cloud_array(msg, limit=18000):
    """Decode actual PointCloud2 offsets, padding, endianness and packed RGB."""
    endian = ">" if msg.is_bigendian else "<"
    types = {1:"i1", 2:"u1", 3:"i2", 4:"u2", 5:"i4", 6:"u4", 7:"f4", 8:"f8"}
    fields = {f.name: f for f in msg.fields}
    names = [n for n in ("x", "y", "z", "rgb", "rgba") if n in fields]
    if not all(n in fields for n in ("x", "y", "z")):
        raise ValueError("PointCloud2 has no XYZ fields")
    dtype = np.dtype({"names":names, "formats":[endian+types[fields[n].datatype] for n in names],
                      "offsets":[fields[n].offset for n in names], "itemsize":msg.point_step})
    a = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                   strides=(msg.row_step, msg.point_step)).reshape(-1)
    a = a[::max(1, (len(a)+limit-1)//limit)]
    xyz = np.column_stack([a[n] for n in ("x", "y", "z")]).astype(np.float32)
    valid = np.isfinite(xyz).all(axis=1) & (xyz[:, 2] > 0)
    rgb = np.full((len(a), 3), (70, 190, 230), dtype=np.float32)
    name = "rgb" if "rgb" in fields else "rgba" if "rgba" in fields else None
    if name:
        bits = a[name].view(endian+"u4")
        rgb = np.column_stack(((bits >> 16)&255, (bits >> 8)&255, bits&255))
    return np.column_stack((xyz[valid], rgb[valid])).astype("<f4")
