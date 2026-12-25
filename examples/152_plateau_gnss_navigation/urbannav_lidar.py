#!/usr/bin/env python3
"""Beams of the real VLP-32C scans along the UrbanNav Tokyo Shinjuku drive.

Reads the drive's lidar.bag (/velodyne_packets; UrbanNav, IPNL, PolyU; MIT
licence) with the `rosbags` package (pip install rosbags; no ROS needed)
and writes one scan per `--every` seconds: per scan the header

    f64 time (the scan's header stamp, Unix seconds), u32 n

then n beams of f32 azimuth (rad, counter-clockwise from x forward), f32
elevation (rad) and f32 range (m, 0 when there was no return), from every
`--stride`th firing column. The vertical angles and azimuth corrections are
Velodyne's VLP-32C defaults (the dataset publishes no calibration):

    python3 examples/152_plateau_gnss_navigation/urbannav_lidar.py \\
        Tokyo_Data/Shinjuku/lidar.bag target/urbannav/shinjuku_scans.bin

`--start S --every 0.1 --stride 1 --limit N` takes N consecutive revolutions
in full instead, for `urbannav_lidar_flight.py`.

Example 152's `--urbannav-lidar` then places each scan on the drive and
casts its beams through the PLATEAU model of the same streets.
"""
import argparse, math, struct, sys
from pathlib import Path
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

VERT = [-25, -1, -1.667, -15.639, -11.31, 0, -0.667, -8.843, -7.254, 0.333, -0.333, -6.148,
        -5.333, 1.333, 0.667, -4, -4.667, 1.667, 1, -3.667, -3.333, 3.333, 2.333, -2.667, -3,
        7, 4.667, -2.333, -2, 15, 10.333, -1.333]
ROT = [1.4, -4.2, 1.4, -1.4, 1.4, -1.4, 4.2, -1.4, 1.4, -4.2, 1.4, -1.4, 4.2, -1.4, 4.2, -1.4,
       1.4, -4.2, 1.4, -4.2, 4.2, -1.4, 1.4, -1.4, 1.4, -1.4, 1.4, -4.2, 4.2, -1.4, 1.4, -1.4]
EL = [math.radians(v) for v in VERT]


def beams(packets, stride):
    out = []
    col = 0
    for data in packets:
        for b in range(12):
            off = b * 100
            flag, az = struct.unpack_from('<HH', data, off)
            if flag != 0xEEFF:
                continue
            col += 1
            if col % stride:
                continue
            ch = struct.unpack_from('<' + 'HB' * 32, data, off + 4)
            for i in range(32):
                r = ch[2 * i] * 0.004
                # The packet's azimuth runs clockwise; x forward, y left.
                a = -math.radians(az / 100.0 - ROT[i])
                out.append((a, EL[i], r))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument('bag')
    p.add_argument('out')
    p.add_argument('--every', type=float, default=1.0)
    p.add_argument('--stride', type=int, default=4)
    p.add_argument('--limit', type=int, default=0)
    p.add_argument('--start', type=float, default=0.0, help='seconds of the log to skip')
    a = p.parse_args()
    store = get_typestore(Stores.ROS1_NOETIC)
    with Reader(a.bag) as reader:
        conns = [c for c in reader.connections if c.topic == '/velodyne_packets']
        types = {}
        for c in conns:
            types.update(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, 'data') else c.msgdef, c.msgtype))
        store.register(types)
        print('topics', [(c.topic, c.msgtype) for c in reader.connections], file=sys.stderr)
        last = -1e18
        n = 0
        with open(a.out, 'wb') as f:
            begin = reader.start_time + int(a.start * 1e9) if a.start else None
            for conn, t, raw in reader.messages(connections=conns, start=begin):
                msg = store.deserialize_ros1(raw, conn.msgtype)
                stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
                if stamp - last < a.every - 1e-3:
                    continue
                last = stamp
                bs = beams([bytes(pk.data) for pk in msg.packets], a.stride)
                f.write(struct.pack('<dI', stamp, len(bs)))
                f.write(b''.join(struct.pack('<fff', *x) for x in bs))
                n += 1
                if n == 1:
                    print('first stamp', stamp, 'bag time', t * 1e-9, 'packets', len(msg.packets),
                          'beams', len(bs), file=sys.stderr)
                if a.limit and n >= a.limit:
                    break
        print('scans', n, file=sys.stderr)


if __name__ == '__main__':
    main()
