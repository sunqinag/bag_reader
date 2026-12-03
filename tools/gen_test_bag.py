#!/usr/bin/env python3
"""Generate a minimal valid ROS1 bag v2.0 directly at the byte level,
matching exactly what bag_rdr expects (data blocks must be non-empty)."""

import struct
import sys

MAGIC = b"#ROSBAG V2.0\n"
FILE_HEADER_PADDED_LEN = 4096


def bfield(name, value):
    # field: uint32 len("name=value") + "name=value"
    n = name.encode() if isinstance(name, str) else name
    v = value if isinstance(value, bytes) else value.encode()
    return struct.pack("<I", len(n) + 1 + len(v)) + n + b"=" + v


def pack_time(sec, nsec):
    return struct.pack("<II", sec, nsec)


def make_record(header_fields, data=b""):
    # record: uint32 len(header) + header + uint32 len(data) + data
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
        ("op", b"\x04"),
        ("conn", struct.pack("<I", conn_id)),
        ("ver", struct.pack("<I", 1)),
        ("count", struct.pack("<I", len(entries))),
    ])
    data = b"".join(pack_time(*t) + struct.pack("<I", off) for t, off in entries)
    return struct.pack("<I", len(header)) + header + struct.pack("<I", len(data)) + data


# -----------------------------------------------------------------------------
# Message definition (what will be deserialised by bag_reader)
# -----------------------------------------------------------------------------
MSG_TYPE = "test_msgs/Sample"
MD5SUM = "0f5f5a2a6b4c8d9e1a2b3c4d5e6f708090"
CALLERID = "bag_reader"
MSG_DEF = (
    "int32 seq\n"
    "float64 temperature\n"
    "string label\n"
    "int32[3] triple\n"
    "int32[] list\n"
    "uint8[] raw\n"
)

TOPIC = "/sample"
CONN_ID = 0


def build_payload(seq, temp, label, list_vals, raw_bytes):
    out = bytearray()
    out += struct.pack("<i", seq)
    out += struct.pack("<d", temp)
    b64 = label.encode()
    out += struct.pack("<I", len(b64)) + b64
    out += struct.pack("<iii", 1, 2, 3)
    out += struct.pack("<I", len(list_vals))
    out += struct.pack("<" + "i" * len(list_vals), *list_vals)
    out += struct.pack("<I", len(raw_bytes)) + raw_bytes
    return bytes(out)


# Three messages at t=1.0, t=2.5, t=3.0 seconds
msgs = [
    ((1, 0), build_payload(1, 21.5, "hello", [1, 2, -3, 4], bytes([0x00, 0x01, 0x02, 0xff]))),
    ((2, 500000000), build_payload(2, -3.25, "world", [10, 20], bytes([0xaa, 0xbb]))),
    ((3, 0), build_payload(3, 0.125, "bag_rdr", [], b"")),
]

# -----------------------------------------------------------------------------
# Build file
# -----------------------------------------------------------------------------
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

# Note the chunk header carries open=0x05 / compression / size (uncompressed size)
chunk_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x05"),
    ("compression", "none"),
    ("size", struct.pack("<I", len(chunk_data))),
])
chunk_rec = struct.pack("<I", len(chunk_hdr)) + chunk_hdr + struct.pack("<I", len(chunk_data)) + bytes(chunk_data)

index_rec = make_index_rec(CONN_ID, [((s, n), off) for s, n, off in offsets])

# splash the real file header record first so we know its exact length:
# padded_size=4096 pads header+data content (excluding the two uint32 length
# prefixes) with spaces, so the full record is 4096 + 8 bytes.
fh_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x03"),
    ("index_pos", struct.pack("<Q", 0)),   # placeholder, patched below
    ("conn_count", struct.pack("<I", 1)),
    ("chunk_count", struct.pack("<I", 1)),
])
fh_data_len = FILE_HEADER_PADDED_LEN - len(fh_hdr)
fh_rec = struct.pack("<I", len(fh_hdr)) + fh_hdr + struct.pack("<I", fh_data_len) \
    + b" " * fh_data_len

# chunk starts right after the file header record
chunk_pos = len(MAGIC) + len(fh_rec)

# --- The index area (start of it is the value stored in the file header) ----
index_area = bytearray()
index_area += make_conn_rec(TOPIC, CONN_ID, b"".join([
    bfield("type", MSG_TYPE),
    bfield("md5sum", MD5SUM),
    bfield("message_definition", MSG_DEF),
    bfield("callerid", CALLERID),
    bfield("latching", "0"),
]))

# chunk info record: op=0x06, ver, chunk_pos (byte offset of chunk record),
# start_time, end_time, count (number of connections in chunk) + data
chunk_info_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x06"),
    ("ver", struct.pack("<I", 1)),
    ("chunk_pos", struct.pack("<Q", chunk_pos)),
    ("start_time", pack_time(1, 0)),
    ("end_time", pack_time(3, 0)),
    ("count", struct.pack("<I", 1)),
])
chunk_info_data = struct.pack("<II", CONN_ID, len(msgs))
chunk_info_rec = struct.pack("<I", len(chunk_info_hdr)) + chunk_info_hdr \
    + struct.pack("<I", len(chunk_info_data)) + chunk_info_data
index_area += chunk_info_rec

index_pos = chunk_pos + len(chunk_rec) + len(index_rec)

# --- File header record: op=0x03, index_pos, conn_count, chunk_count ---
# Rebuild with the real index_pos (the placeholder built above had index_pos=0).
fh_hdr = b"".join(bfield(k, v) for k, v in [
    ("op", b"\x03"),
    ("index_pos", struct.pack("<Q", index_pos)),
    ("conn_count", struct.pack("<I", 1)),
    ("chunk_count", struct.pack("<I", 1)),
])
fh_data_len = FILE_HEADER_PADDED_LEN - len(fh_hdr)
fh_rec = struct.pack("<I", len(fh_hdr)) + fh_hdr + struct.pack("<I", fh_data_len) \
    + b" " * fh_data_len

# Safety: 4096 padded content + two u32 length prefixes
assert len(fh_rec) == FILE_HEADER_PADDED_LEN + 8, len(fh_rec)

out = MAGIC + fh_rec + chunk_rec + index_rec + bytes(index_area)
assert len(out) == index_pos + len(index_area), (len(out), index_pos + len(index_area))

path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/test.bag"
with open(path, "wb") as f:
    f.write(out)

print("wrote %s (%d bytes)" % (path, len(out)))
print("chunk_pos=%d index_pos=%d chunk_data=%d bytes" % (chunk_pos, index_pos, len(chunk_data)))