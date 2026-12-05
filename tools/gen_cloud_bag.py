#!/usr/bin/env python3
"""Generate a minimal ROS1 bag v2.0 with a single sensor_msgs/PointCloud2
topic (default /points_raw), at the byte level. Temporary validation fixture.

Options:
  --topic <name>   set the point cloud topic name
  --nan            make every 3rd point invalid (NaN xyz)
  <path>           output bag file (default /tmp/cloud_test.bag)
"""

import struct
import sys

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
    return make_record(header_fields, conn_data_fields)


def make_msg_rec(conn_id, sec, nsec, payload):
    header_fields = [("op", b"\x02"), ("conn", struct.pack("<I", conn_id)),
                     ("time", pack_time(sec, nsec))]
    return make_record(header_fields, payload)


def make_index_rec(conn_id, entries):
    header = b"".join(bfield(k, v) for k, v in [
        ("op", b"\x04"), ("conn", struct.pack("<I", conn_id)),
        ("ver", struct.pack("<I", 1)), ("count", struct.pack("<I", len(entries))),
    ])
    data = b"".join(pack_time(*t) + struct.pack("<I", off) for t, off in entries)
    return struct.pack("<I", len(header)) + header + struct.pack("<I", len(data)) + data


MSG_TYPE = "sensor_msgs/PointCloud2"
MD5SUM = "1158d486dd51d683ce2f1be655c3c181"
CALLERID = "bag_reader"
MSG_DEF = (
    "std_msgs/Header header\n"
    "uint32 height\n"
    "uint32 width\n"
    "sensor_msgs/PointField[] fields\n"
    "bool is_bigendian\n"
    "uint32 point_step\n"
    "uint32 row_step\n"
    "uint8[] data\n"
    "bool is_dense\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "uint32 seq\n"
    "time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: sensor_msgs/PointField\n"
    "string name\n"
    "uint32 offset\n"
    "uint8 datatype\n"
    "uint32 count\n"
)

TOPIC = "/points_raw"
CONN_ID = 0


def pack_str(s):
    b = s.encode()
    return struct.pack("<I", len(b)) + b


def build_cloud(seq, n, t, nan_every=0):
    """n points on an x/y fan with fixed z, points as float32 xyz;
    nan_every>0 makes every nan_every-th point invalid (NaN xyz)."""
    fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7)]
    point_step = 12
    raw = bytearray()
    for i in range(n):
        if nan_every and i % nan_every == 0:
            x = y = z = float("nan")
        else:
            x = float(i - n // 2) * 0.1
            y = float(i) * 0.05
            z = float(t)
        for _name, off, _dt in fields:
            val = {"x": x, "y": y, "z": z}[_name]
            raw += struct.pack("<f", val)
    payload = bytearray()
    # header
    payload += struct.pack("<I", seq)       # seq
    payload += struct.pack("<ii", t, 0)     # stamp sec/nsec
    payload += pack_str("map")              # frame_id
    # body
    payload += struct.pack("<I", 1)                       # height
    payload += struct.pack("<I", n)                       # width
    payload += struct.pack("<I", len(fields))             # fields count
    for name, off, dt in fields:
        payload += pack_str(name) + struct.pack("<IBI", off, dt, 1)
    payload += struct.pack("<B", 0)          # is_bigendian
    payload += struct.pack("<I", point_step) # point_step
    payload += struct.pack("<I", point_step * n)  # row_step
    payload += struct.pack("<I", len(raw)) + bytes(raw)  # data
    payload += struct.pack("<B", 1)          # is_dense
    return bytes(payload)


if "--topic" in sys.argv:
    TOPIC = sys.argv[sys.argv.index("--topic") + 1]
nan_mode = "--nan" in sys.argv

msgs = [
    ((1, 0), build_cloud(1, 50, 1, nan_every=3 if nan_mode else 0)),
    ((2, 0), build_cloud(2, 100, 2, nan_every=3 if nan_mode else 0)),
    ((3, 0), build_cloud(3, 200, 3, nan_every=3 if nan_mode else 0)),
]

chunk_conn_rec = make_conn_rec(TOPIC, CONN_ID, b"".join([
    bfield("type", MSG_TYPE),
    bfield("md5sum", MD5SUM),
    bfield("message_definition", MSG_DEF),
    bfield("callerid", CALLERID),
]))

chunk_data = bytearray()
chunk_data += chunk_conn_rec
offsets = []
for (sec, nsec), payload in msgs:
    offsets.append((sec, nsec, len(chunk_data)))
    chunk_data += make_msg_rec(CONN_ID, sec, nsec, payload)

chunk_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x05"), ("compression", "none"),
    ("size", struct.pack("<I", len(chunk_data))),
])
chunk_rec = struct.pack("<I", len(chunk_hdr)) + chunk_hdr + struct.pack("<I", len(chunk_data)) + bytes(chunk_data)

index_rec = make_index_rec(CONN_ID, [((s, n), off) for s, n, off in offsets])

fh_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x03"), ("index_pos", struct.pack("<Q", 0)),
    ("conn_count", struct.pack("<I", 1)), ("chunk_count", struct.pack("<I", 1)),
])
fh_data_len = FILE_HEADER_PADDED_LEN - len(fh_hdr)
fh_rec = struct.pack("<I", len(fh_hdr)) + fh_hdr + struct.pack("<I", fh_data_len) + b" " * fh_data_len

chunk_pos = len(MAGIC) + len(fh_rec)

index_area = bytearray()
index_area += make_conn_rec(TOPIC, CONN_ID, b"".join([
    bfield("type", MSG_TYPE),
    bfield("md5sum", MD5SUM),
    bfield("message_definition", MSG_DEF),
    bfield("callerid", CALLERID),
    bfield("latching", "0"),
]))
chunk_info_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x06"), ("ver", struct.pack("<I", 1)),
    ("chunk_pos", struct.pack("<Q", chunk_pos)),
    ("start_time", pack_time(1, 0)), ("end_time", pack_time(3, 0)),
    ("count", struct.pack("<I", 1)),
])
chunk_info_data = struct.pack("<II", CONN_ID, len(msgs))
chunk_info_rec = struct.pack("<I", len(chunk_info_hdr)) + chunk_info_hdr + struct.pack("<I", len(chunk_info_data)) + chunk_info_data
index_area += chunk_info_rec

index_pos = chunk_pos + len(chunk_rec) + len(index_rec)

fh_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x03"), ("index_pos", struct.pack("<Q", index_pos)),
    ("conn_count", struct.pack("<I", 1)), ("chunk_count", struct.pack("<I", 1)),
])
fh_data_len = FILE_HEADER_PADDED_LEN - len(fh_hdr)
fh_rec = struct.pack("<I", len(fh_hdr)) + fh_hdr + struct.pack("<I", fh_data_len) + b" " * fh_data_len
assert len(fh_rec) == FILE_HEADER_PADDED_LEN + 8, len(fh_rec)

out = MAGIC + fh_rec + chunk_rec + index_rec + bytes(index_area)
assert len(out) == index_pos + len(index_area), (len(out), index_pos + len(index_area))

path = next((a for a in sys.argv[1:] if not a.startswith("--") and a != TOPIC), "/tmp/cloud_test.bag")
with open(path, "wb") as f:
    f.write(out)
print("wrote %s (%d bytes)" % (path, len(out)))