#!/usr/bin/env python3
"""Split a ROS1 bag into N equal-time parts and save them as new bags."""

from __future__ import annotations

import os
import sys
from contextlib import ExitStack

from rosbags.rosbag1 import Reader, Writer

bag_file = '/Volumes/孙强3/data/UrbanNav-HK-Deep-Urban-1/UrbanNav-HK_Whampoa-20210521_sensors/UrbanNav-HK_Whampoa-20210521_sensors.bag'

N_PARTS = 4


def main() -> int:
    src = sys.argv[1] if len(sys.argv) > 1 else bag_file
    if not os.path.exists(src):
        print(f'bag not found: {src}', file=sys.stderr)
        return 1

    stem = os.path.splitext(os.path.basename(src))[0]
    out_dir = os.path.join(os.path.dirname(src) or '.', f'{stem}_split{N_PARTS}')
    print(f'out_dir: {out_dir}')
    os.makedirs(out_dir, exist_ok=True)
    out_paths = [os.path.join(out_dir, f'{stem}_part{i + 1}.bag') for i in range(N_PARTS)]

    print(f'source bag : {src}')
    print(f'output dir : {out_dir}')
    print('reading metadata ...')

    with Reader(src) as reader:
        connections = list(reader.connections)
        start_time = reader.start_time
        end_time = reader.end_time
        total = reader.message_count
        topics = reader.topics

        print(f'time range  : {start_time / 1e9:.3f}s -> {end_time / 1e9:.3f}s '
              f'(span {reader.duration / 1e9:.3f}s)')
        print(f'messages    : {total}')
        print(f'connections : {len(connections)}')
        print(f'topics      : {len(topics)}')
        for topic in sorted(topics):
            info = topics[topic]
            print(f'  {topic}  [{info.msgtype}]  n={info.msgcount}')

        if not connections or start_time > end_time or total == 0:
            print('bag is empty, nothing to split', file=sys.stderr)
            return 1

        span = end_time - start_time
        # boundaries[i]: minimum timestamp (ns) of part i, integer arithmetic
        boundaries = [start_time + span * i // N_PARTS for i in range(N_PARTS)] + [end_time]

        print('split boundaries (relative to start):')
        for i in range(N_PARTS):
            lo = (boundaries[i] - start_time) / 1e9
            hi = (boundaries[i + 1] - start_time) / 1e9
            print(f'  part {i + 1}: [{lo:10.3f}s -> {hi:10.3f}s)')

        print(f'copying messages to {N_PARTS} parts ...')
        with ExitStack() as stack:
            writers = [stack.enter_context(Writer(p)) for p in out_paths]
            part_conns = []
            for w in writers:
                part_conns.append({
                    c.id: w.add_connection(
                        c.topic,
                        c.msgtype,
                        msgdef=c.msgdef.data,
                        md5sum=c.digest,
                        callerid=c.ext.callerid,
                        latching=c.ext.latching,
                    )
                    for c in connections
                })

            counts = [0] * N_PARTS
            last = N_PARTS - 1
            for n, (conn, ts, raw) in enumerate(reader.messages(), 1):
                if span > 0:
                    part = max(0, min(last, (ts - start_time) * N_PARTS // span))
                else:
                    part = 0
                writers[part].write(part_conns[part][conn.id], ts, raw)
                counts[part] += 1
                if n % 500_000 == 0:
                    print(f'  progress: {n:,} / {total:,} '
                          f'({100.0 * n / total:.1f}%)', flush=True)

        print('split finished:')
        for i, path in enumerate(out_paths):
            size = os.path.getsize(path) / 1e9
            print(f'  part {i + 1}: {path} messages={counts[i]:,} size={size:.2f} GB')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())