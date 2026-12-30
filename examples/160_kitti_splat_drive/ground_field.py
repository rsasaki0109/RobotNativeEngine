#!/usr/bin/env python3
"""A ground height field (.grd) for example 165's LiDAR from a point cloud of the place.

    python3 ground_field.py POINTS OUT.grd [--cell 0.25]

POINTS is a point cloud in the splat's z-up frame, in metres: a LiDAR SLAM map (`map.pcd`, ASCII,
binary or binary_compressed PCD) or an `.npy` array of shape (N, 3). Per `--cell` square cell the
10th-percentile z of its points (cells with at least 3 points); a cell's ground is the median of
its 3 x 3 neighbourhood's values within 0.3 m of their minimum, so walls and cars standing on the
road do not lift it; empty cells take the nearest ground cell within 2 m. Needs numpy.

The .grd layout (`kitti_splat_drive::spin_lidar::GroundHeightField::read`): `RNEGRD1\\0`, u32 nx,
u32 ny, f64 x0, y0, cell, then nx * ny f32 heights row by row (NaN = unknown), little-endian.
"""
import argparse
import struct
import warnings
from pathlib import Path

import numpy as np


def lzf_decompress(data: bytes, size: int) -> bytes:
    out = bytearray(size)
    i = o = 0
    n = len(data)
    while i < n:
        ctrl = data[i]
        i += 1
        if ctrl < 32:
            run = ctrl + 1
            out[o:o + run] = data[i:i + run]
            i += run
            o += run
        else:
            length = ctrl >> 5
            ref = o - ((ctrl & 0x1F) << 8) - 1
            if length == 7:
                length += data[i]
                i += 1
            ref -= data[i]
            i += 1
            for _ in range(length + 2):  # may overlap: byte by byte
                out[o] = out[ref]
                o += 1
                ref += 1
    return bytes(out)


def read_pcd_xyz(path: Path) -> np.ndarray:
    raw = path.read_bytes()
    header = {}
    pos = 0
    while True:
        end = raw.index(b'\n', pos)
        line = raw[pos:end].decode('ascii').strip()
        pos = end + 1
        if line and not line.startswith('#'):
            key, *vals = line.split()
            header[key.upper()] = vals
            if key.upper() == 'DATA':
                break
    fields = header['FIELDS']
    sizes = [int(s) for s in header['SIZE']]
    types = header['TYPE']
    counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
    n = int(header['POINTS'][0])
    kind = header['DATA'][0]
    dtype = np.dtype([(f, {('F', 4): '<f4', ('F', 8): '<f8', ('U', 4): '<u4', ('I', 4): '<i4',
                           ('U', 1): 'u1', ('I', 1): 'i1', ('U', 2): '<u2', ('I', 2): '<i2'}[(t, s)], (c,))
                      for f, s, t, c in zip(fields, sizes, types, counts)])
    body = raw[pos:]
    if kind == 'ascii':
        a = np.loadtxt(body.decode('ascii').splitlines(), ndmin=2)
        idx = [fields.index(k) for k in 'xyz']
        return a[:, idx].astype(np.float64)
    if kind == 'binary':
        a = np.frombuffer(body, dtype, count=n)
        return np.stack([a[k][:, 0] for k in 'xyz'], 1).astype(np.float64)
    if kind == 'binary_compressed':
        csize, usize = struct.unpack('<II', body[:8])
        data = lzf_decompress(body[8:8 + csize], usize)
        cols, at = {}, 0
        for f, s, c in zip(fields, sizes, counts):  # field by field (structure of arrays)
            width = s * c * n
            cols[f] = np.frombuffer(data[at:at + width], dtype[f].base, count=n * c)
            at += width
        return np.stack([cols[k] for k in 'xyz'], 1).astype(np.float64)
    raise SystemExit(f'{path}: unsupported PCD DATA {kind}')


def height_field(points: np.ndarray, cell: float):
    x0, y0 = points[:, 0].min() - 1.0, points[:, 1].min() - 1.0
    ix = ((points[:, 0] - x0) / cell).astype(int)
    iy = ((points[:, 1] - y0) / cell).astype(int)
    nx, ny = ix.max() + 2, iy.max() + 2
    key = iy * nx + ix
    order = np.argsort(key, kind='stable')
    keys, starts, counts = np.unique(key[order], return_index=True, return_counts=True)
    z = points[order, 2]
    low = np.full(nx * ny, np.nan)
    for k, s, c in zip(keys, starts, counts):
        if c >= 3:
            low[k] = np.percentile(z[s:s + c], 10)
    low = low.reshape(ny, nx)
    pad = np.pad(low, 1, constant_values=np.nan)
    stack = np.stack([pad[dy:dy + ny, dx:dx + nx] for dy in range(3) for dx in range(3)])
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)  # all-NaN neighbourhoods
        lowest = np.nanmin(stack, axis=0)
        h = np.nanmedian(np.where(stack <= lowest[None] + 0.3, stack, np.nan), axis=0)
    # Empty cells: the nearest ground cell within 2 m (a growing ring search).
    reach = int(round(2.0 / cell))
    for _ in range(reach):
        empty = np.isnan(h)
        if not empty.any():
            break
        pad = np.pad(h, 1, constant_values=np.nan)
        neighbours = np.stack([pad[dy:dy + ny, dx:dx + nx] for dy in range(3) for dx in range(3)])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            fill = np.nanmedian(neighbours, axis=0)
        h = np.where(empty, fill, h)
    return h.astype(np.float32), x0, y0


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('points', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--cell', type=float, default=0.25)
    a = ap.parse_args()
    pts = np.load(a.points) if a.points.suffix == '.npy' else read_pcd_xyz(a.points)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    h, x0, y0 = height_field(pts, a.cell)
    ny, nx = h.shape
    a.out.write_bytes(b'RNEGRD1\0' + struct.pack('<IIddd', nx, ny, x0, y0, a.cell) + h.tobytes())
    print(f'{len(pts)} points -> {nx} x {ny} cells of {a.cell} m, {np.mean(np.isfinite(h)):.0%} known')


if __name__ == '__main__':
    main()
