#!/usr/bin/env python3
"""Build a minimal ROS1 bag v2.0 containing one sensor_msgs/Image and one
sensor_msgs/CompressedImage message, for exercising the OpenCV path."""

import struct
import sys
import numpy as np
import cv2

MAGIC = b"#ROSBAG V2.0\n"
FILE_HEADER_PADDED_LEN = 4096


def bfield(name, value):
    n = name.encode() if isinstance(name, str) else name
    v = value if isinstance(value, bytes) else value.encode()
    return struct.pack("<I", len(n) + 1 + len(v)) + n + b"=" + v


def pack_time(sec, nsec):
    return struct.pack("<II", sec, nsec)


def make_record(header_fields, data=b""):
    header = b"".join(bfield(k, v) for k, v in header_fields)
    return struct.pack("<I", len(header)) + header + struct.pack("<I", len(data)) + data


def make_conn_rec(topic, conn_id, conn_data_fields):
    header_fields = [("op", b"\x07"), ("topic", topic), ("conn", struct.pack("<I", conn_id))]
    return make_record(header_fields, b"".join(conn_data_fields))


def make_msg_rec(conn_id, sec, nsec, payload):
    header_fields = [("op", b"\x02"), ("conn", struct.pack("<I", conn_id)),
                     ("time", pack_time(sec, nsec))]
    return make_record(header_fields, payload)


def make_index_rec(conn_id, entries):
    header = b"".join(bfield(k, v) for k, v in [
        ("op", b"\x04"),
        ("conn", struct.pack("<I", conn_id)),
        ("ver", struct.pack("<I", 1)),
        ("count", struct.pack("<I", len(entries))),
    ])
    data = b"".join(pack_time(*t) + struct.pack("<I", off) for t, off in entries)
    return struct.pack("<I", len(header)) + header + struct.pack("<I", len(data)) + data


HEADER_DEF = "uint32 seq\ntime stamp\nstring frame_id\n"
IMAGE_DEF = (
    "std_msgs/Header header\n"
    "uint32 height\n"
    "uint32 width\n"
    "string encoding\n"
    "uint8 is_bigendian\n"
    "uint32 step\n"
    "uint8[] data\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n" + HEADER_DEF
)
COMPRESSED_DEF = (
    "std_msgs/Header header\n"
    "string format\n"
    "uint8[] data\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n" + HEADER_DEF
)


def build_image_msg(w, h, encoding, pixel_fn):
    img = pixel_fn(w, h)
    step = img.strides[0]
    payload = bytearray()
    payload += struct.pack("<I", 1)          # header.seq
    payload += struct.pack("<II", 0, 0)      # header.stamp
    fid = b""
    payload += struct.pack("<I", len(fid)) + fid
    payload += struct.pack("<I", h)
    payload += struct.pack("<I", w)
    enc = encoding.encode()
    payload += struct.pack("<I", len(enc)) + enc
    payload += struct.pack("<B", 0)          # is_bigendian
    payload += struct.pack("<I", step)
    payload += struct.pack("<I", img.nbytes) + img.tobytes()
    return bytes(payload)


def build_compressed_msg():
    img = np.zeros((96, 128, 3), np.uint8)
    img[:, :, 0] = 220
    img[:, :, 1] = 180
    cv2.putText(img, "bag_reader", (10, 50), cv2.FONT_HERSHEY_SIMPLEX,
                1.0, (255, 255, 255), 2, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    payload = bytearray()
    payload += struct.pack("<I", 1)
    payload += struct.pack("<II", 0, 0)
    fid = b""
    payload += struct.pack("<I", len(fid)) + fid
    fmt = b"jpeg"
    payload += struct.pack("<I", len(fmt)) + fmt
    payload += struct.pack("<I", len(buf)) + buf.tobytes()
    return bytes(payload)


def gradient(w, h):
    g = np.zeros((h, w, 3), np.uint8)
    for y in range(h):
        for x in range(w):
            g[y, x] = (x * 255 // max(w - 1, 1), y * 255 // max(h - 1, 1), 128)
    return np.ascontiguousarray(g)


RAW_PAYLOAD = build_image_msg(64, 48, "bgr8", gradient)
COMPRESSED_PAYLOAD = build_compressed_msg()

TOPICS = [("/image_raw", "sensor_msgs/Image", IMAGE_DEF),
          ("/image_compressed", "sensor_msgs/CompressedImage", COMPRESSED_DEF)]
CONN_IDS = [0, 1]
MSGS = [((CONN_IDS[0], (1, 0), RAW_PAYLOAD)),
        ((CONN_IDS[1], (2, 0), COMPRESSED_PAYLOAD))]

chunk_data = bytearray()
offsets = []
for conn_id, (sec, nsec), payload in MSGS:
    offsets.append((conn_id, sec, nsec, len(chunk_data)))
    chunk_data += make_msg_rec(conn_id, sec, nsec, payload)

conn_recs = {}
for topic, mtype, mdef in TOPICS:
    conn_recs[topic] = make_conn_rec(topic, CONN_IDS[TOPICS.index((topic, mtype, mdef))],
                                     [bfield("type", mtype),
                                      bfield("md5sum", "0"),
                                      bfield("message_definition", mdef),
                                      bfield("callerid", "gen"),
                                      bfield("latching", "0")])
    chunk_data += conn_recs[topic]

chunk_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x05"),
    ("compression", "none"),
    ("size", struct.pack("<I", len(chunk_data))),
])
chunk_rec = struct.pack("<I", len(chunk_hdr)) + chunk_hdr + struct.pack("<I", len(chunk_data)) + bytes(chunk_data)

index_by_conn = {cid: [((s, n), off)] for cid, s, n, off in offsets}
index_recs = b"".join(make_index_rec(cid, index_by_conn[cid]) for cid in CONN_IDS)

fh_record_len = FILE_HEADER_PADDED_LEN + 8
chunk_pos = len(MAGIC) + fh_record_len

index_area = bytearray()
for topic, mtype, mdef in TOPICS:
    index_area += conn_recs[topic]
chunk_info_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x06"),
    ("ver", struct.pack("<I", 1)),
    ("chunk_pos", struct.pack("<Q", chunk_pos)),
    ("start_time", pack_time(1, 0)),
    ("end_time", pack_time(2, 0)),
    ("count", struct.pack("<I", 2)),
])
chunk_info_data = b"".join(struct.pack("<II", cid, 1) for cid in CONN_IDS)
chunk_info_rec = struct.pack("<I", len(chunk_info_hdr)) + chunk_info_hdr \
    + struct.pack("<I", len(chunk_info_data)) + chunk_info_data
index_area += chunk_info_rec

index_pos = chunk_pos + len(chunk_rec) + len(index_recs)

fh_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x03"),
    ("index_pos", struct.pack("<Q", index_pos)),
    ("conn_count", struct.pack("<I", 2)),
    ("chunk_count", struct.pack("<I", 1)),
])
fh_data_len = FILE_HEADER_PADDED_LEN - len(fh_hdr)
fh_rec = struct.pack("<I", len(fh_hdr)) + fh_hdr + struct.pack("<I", fh_data_len) \
    + b" " * fh_data_len
assert len(fh_rec) == FILE_HEADER_PADDED_LEN + 8

out = MAGIC + fh_rec + chunk_rec + index_recs + bytes(index_area)
assert len(out) == index_pos + len(index_area), (len(out), index_pos + len(index_area))

path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/img.bag"
with open(path, "wb") as f:
    f.write(out)
print("wrote %s (%d bytes)" % (path, len(out)))
print("raw payload=%d bytes  compressed payload=%d bytes  chunk_pos=%d index_pos=%d"
      % (len(RAW_PAYLOAD), len(COMPRESSED_PAYLOAD), chunk_pos, index_pos))