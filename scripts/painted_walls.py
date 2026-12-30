"""Closes the walls of Tokyo's point cloud for the video scripts.

An aerial survey hardly sees facades: its points leave holes in them. Here
PLATEAU's building surfaces (the ones example 152's LiDAR and signals meet,
`buildings.bin` of its `--render-overlay`) are covered with points in the colours
the survey photographed nearest to them. Where it saw nothing of a facade for
metres, the colour is that of what it saw around, so such parts look plain.
"""

from pathlib import Path

import numba
import numpy as np

# Between the points laid on a wall, m.
SPACING_M = 0.4
# A wall point takes the mean colour of the smallest of these cells that has any, m.
CELLS_M = (0.5, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0)

# How many places around a wall point are looked at.
LOOKS = 9
# Triangles with a side this short are the trunks of trees, not walls, m.
TRUNK_M = 0.35
# How far behind the surface the paint is, so that what was surveyed of the facade
# (floors, balconies) stays in front, m.
BEHIND_M = 0.9
# A wall this far above all that was surveyed around it is gone by then, m.
GONE_M = 3.0


@numba.njit(cache=True)
def cover(corners: np.ndarray, spacing: float, count_only: bool, out: np.ndarray,
          normals: np.ndarray) -> int:
    """Points on a lattice over each triangle, half a step in from its edges."""
    n = 0
    for t in range(len(corners)):
        a, b, c = corners[t, 0], corners[t, 1], corners[t, 2]
        ab, ac = b - a, c - a
        normal = np.cross(ab, ac)
        double = np.sqrt((normal**2).sum())
        if double < 1e-6:
            continue
        # As a parallelogram grid along the two sides from the corner `a`.
        nu = max(int(np.ceil(np.sqrt((ab**2).sum()) / spacing)), 1)
        nv = max(int(np.ceil(double / np.sqrt((ab**2).sum()) / spacing)), 1)
        for i in range(nv):
            v = (i + 0.5) / nv
            row = max(int(np.ceil(nu * (1 - v))), 1)
            for j in range(row):
                u = (j + 0.5) / row * (1 - v)
                if not count_only:
                    for k in range(3):
                        out[n, k] = a[k] + u * ab[k] + v * ac[k]
                        normals[n, k] = normal[k] / double
                n += 1
    return n


def keys(xyz: np.ndarray, low: np.ndarray, cell: float) -> np.ndarray:
    i = np.floor((xyz - low) / cell).astype(np.int64)
    return (i[:, 0] << 42) | (i[:, 1] << 21) | i[:, 2]


def means(key: np.ndarray, at: np.ndarray, rgb: np.ndarray, weight: np.ndarray) -> tuple:
    """Per cell: its key, mean place, mean colour and weight."""
    order = np.argsort(key, kind="stable")
    key = key[order]
    first = np.flatnonzero(np.diff(key, prepend=key[0] - 1))
    total = np.add.reduceat(weight[order], first)
    place, colour = (np.add.reduceat(v[order] * weight[order][:, None], first) / total[:, None]
                     for v in (at, rgb))
    return key[first], place.astype(np.float32), colour.astype(np.float32), total


def still_there(xyz: np.ndarray, walls: np.ndarray) -> np.ndarray:
    """Which wall points have something surveyed as high within 3 to 6 m: PLATEAU
    still has buildings that were gone by the day of the survey."""
    low = xyz[:, :2].min(0) - 9.0
    shape = tuple(((xyz[:, :2].max(0) - low) / 3.0).astype(int) + 4)
    top = np.full(shape, -np.inf, np.float32)
    i = ((xyz[:, :2] - low) / 3.0).astype(int)
    np.maximum.at(top, (i[:, 0], i[:, 1]), xyz[:, 2])
    for axis in (0, 1):
        top = np.maximum(top, np.maximum(np.roll(top, 1, axis), np.roll(top, -1, axis)))
    j = np.clip(((walls[:, :2] - low) / 3.0).astype(int), 0, np.array(shape) - 1)
    return walls[:, 2] < top[j[:, 0], j[:, 1]] + GONE_M


def paint(points: list, corners: np.ndarray, up_m: float, spacing_m: float = SPACING_M,
          behind_m: float = BEHIND_M) -> list:
    """Chunks (centre, radius, xyz, rgb) of wall points, as render_tokyo_pointcloud.py's
    `load` gives them. `points` are the survey's chunks, `corners` the buildings'
    triangles, `up_m` is from the example's heights to the survey's."""
    corners = corners.astype(np.float64)
    corners[..., 2] += up_m
    xyz = np.concatenate([p[2] for p in points])
    low, high = xyz.min(0), xyz.max(0)
    inside = ((corners.min(1) > low - [0, 0, 60]) & (corners.max(1) < high + [0, 0, 60])).all(1)
    corners = corners[inside]
    empty = np.zeros((0, 3), np.float32)
    n = cover(corners, spacing_m, True, empty, empty)
    walls, normals = np.zeros((n, 3), np.float32), np.zeros((n, 3), np.float32)
    cover(corners, spacing_m, False, walls, normals)
    # Roofs are surveyed well; what is laid on them would only hide them.
    upright = np.abs(normals[:, 2]) < 0.5
    walls, normals = walls[upright], normals[upright]
    standing = still_there(xyz, walls)
    walls, normals = walls[standing], normals[standing]
    low = low - 64.0
    colours = np.zeros_like(walls)
    left = np.arange(len(walls))
    place, rgb = xyz, np.concatenate([p[3] for p in points]).astype(np.float32)
    weight = np.ones(len(xyz), np.float32)
    for cell in CELLS_M:
        key, place, rgb, weight = means(keys(place, low, cell), place, rgb, weight)
        # The mean over cells around, so that no cell shows as a square.
        total, hits = np.zeros((len(left), 3), np.float32), np.zeros(len(left), np.float32)
        for shift in np.random.default_rng(3).uniform(-0.8, 0.8, (LOOKS, 3)):
            want = keys(walls[left] + (shift * cell).astype(np.float32), low, cell)
            found = np.minimum(np.searchsorted(key, want), len(key) - 1)
            hit = key[found] == want
            total[hit] += rgb[found[hit]]
            hits += hit
        hit = hits >= LOOKS / 3
        colours[left[hit]] = total[hit] / hits[hit, None]
        left = left[~hit]
    colours[left] = 120.0
    walls -= behind_m * normals
    return chunks(walls, np.clip(colours, 0, 255).astype(np.uint8))


def chunks(xyz: np.ndarray, rgb: np.ndarray) -> list:
    """Points as 50 m chunks, shuffled within."""
    cell = np.floor(xyz[:, 0] / 50).astype(np.int32) * 4096 + np.floor(xyz[:, 1] / 50).astype(np.int32)
    order = np.lexsort((np.random.default_rng(2).random(len(cell), np.float32), cell))
    starts = np.flatnonzero(np.diff(cell[order], prepend=cell[order][0] - 1))
    out = []
    for a, b in zip(starts, [*starts[1:], len(order)]):
        part, colour = xyz[order[a:b]], rgb[order[a:b]]
        centre = (part.min(0) + part.max(0)) / 2
        out.append((centre, float(np.linalg.norm(part - centre, axis=1).max()), part, colour))
    return out


def kept(cache: Path, origin: tuple, points: list, buildings: Path, up_m: float) -> list:
    """`paint`'s chunks from `cache`, or painted (a minute or two) and kept there, in
    zone IX; `origin` is that of `points` (east, north, m)."""
    if not cache.exists() or cache.stat().st_mtime < buildings.stat().st_mtime:
        corners = np.fromfile(buildings, "<f4").reshape(-1, 3, 3)
        side = np.linalg.norm(corners - np.roll(corners, 1, axis=1), axis=2).min(1)
        painted = paint(points, corners[side >= TRUNK_M], up_m)
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.savez(cache, xyz=np.concatenate([p[2] for p in painted]) + np.array([*origin, 0.0]),
                 rgb=np.concatenate([p[3] for p in painted]))
    return read(cache, origin)


def read(cache: Path, origin: tuple) -> list:
    """The painted walls `kept` left in `cache`, about `origin`."""
    both = np.load(cache)
    return chunks((both["xyz"] - np.array([*origin, 0.0])).astype(np.float32), both["rgb"])
