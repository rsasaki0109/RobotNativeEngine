#!/usr/bin/env python3
"""Flies a camera through Tokyo's coloured laser point cloud and writes an MP4.

The Tokyo Metropolitan Government's 2023 survey (CC BY 4.0, see
fetch_open_geodata.py) has every point's photographed colour, so Nishi-Shinjuku
can be shown as surveyed, without a model of it. A software splatter draws it
(no GPU): each point covers its own spacing, the nearest wins, and eye-dome
lighting shades the depth steps so that shapes read. For the picture's sake,
contrast is raised and small gaps between a surface's points are closed.

    python3 scripts/fetch_open_geodata.py tokyopc --sheets 09LD1637 09LD1638 \\
        09LD1639 09LD1647 09LD1648 09LD1649 09LD1657 09LD1658 09LD1659
    python3 scripts/render_tokyo_pointcloud.py towers target/promo/tokyo-pointcloud-towers.mp4
    python3 scripts/render_tokyo_pointcloud.py park target/promo/tokyo-pointcloud-park.mp4

`--still T` writes one PNG at T seconds instead. `towers` starts as a height
map, and the survey's colours spread out from the towers. Needs numpy, numba,
Pillow and ffmpeg (with libx264), 2 GB of memory and a few seconds a frame.
"""

import argparse
import multiprocessing
import struct
import subprocess
from pathlib import Path

import numba
import numpy as np
from PIL import Image

import painted_walls

SURVEY = Path("target/opendata/tokyopc")
SHEETS = ["09LD1637", "09LD1638", "09LD1639", "09LD1647", "09LD1648", "09LD1649",
          "09LD1657", "09LD1658", "09LD1659"]
WIDTH, HEIGHT, FPS = 1280, 720, 30
# Drawn this much larger and averaged down, for smooth edges.
OVERSAMPLE = 2
FIELD_OF_VIEW_RAD = 1.0
# What a point covers, m: the survey has 16 or more points a square metre on
# the ground, and fewer on facades (see `close_gaps`).
POINT_M = 0.5
MAX_SPLAT_PX = 10
# Points farther than this are drawn one in FAR_STEP, and larger.
FAR_M, FAR_STEP = 550.0, 4
SKY_LOW, SKY_HIGH = np.array([52, 66, 92.0]), np.array([10, 14, 26.0])
# Tokyo Metropolitan Government Building, plane rectangular zone 9 (east, north), m.
TOCHO = (-12808.0, -34430.0)
# Camera keys: (time s, camera east/north/up, target east/north/up), m from
# TOCHO and above sea level.
SHOTS = {
    "towers": [
        (0.0, (-330, -420, 190), (40, 0, 170)),
        (4.0, (-60, -430, 265), (150, 60, 150)),
        (8.0, (330, -330, 330), (170, 90, 120)),
        (12.0, (620, 30, 370), (140, 90, 110)),
    ],
    "park": [
        (0.0, (-190, -330, 95), (-200, 0, 45)),
        (4.0, (-215, -130, 80), (-150, 160, 55)),
        (8.0, (-430, -60, 235), (60, 60, 115)),
    ],
}
# `towers`: when the colours start to spread, and how fast, m/s.
REVEAL_FROM_S, REVEAL_M_S = 1.0, 330.0

POINTS = []


def load(sheet: str) -> list:
    """A sheet's points in shuffled chunks: (centre, radius, xyz, rgb)."""
    path = SURVEY / f"{sheet}.las"
    with open(path, "rb") as f:
        head = f.read(227)
    offset, form = struct.unpack("<I", head[96:100])[0], head[104] & 0x3F
    length, count = struct.unpack("<HI", head[105:111])
    if (form, length) != (3, 34):
        raise SystemExit(f"{path}: point format {form} of {length} bytes, not 3 of 34")
    scale, origin = np.array(struct.unpack("<3d", head[131:155])), np.array(
        struct.unpack("<3d", head[155:179]))
    record = np.dtype([("xyz", "<i4", 3), ("rest", "V16"), ("rgb", "<u2", 3)])
    raw = np.fromfile(path, record, count, offset=offset)
    xyz = (raw["xyz"] * scale + origin - (*TOCHO, 0.0)).astype(np.float32)
    rgb = (raw["rgb"] >> 8).astype(np.uint8)
    # Chunks of neighbours, so that a chunk out of view is skipped whole;
    # shuffled within, so that one in FAR_STEP is an even thinning.
    cell = np.floor(xyz[:, 0] / 50).astype(np.int32) * 4096 + np.floor(xyz[:, 1] / 50).astype(np.int32)
    order = np.lexsort((np.random.default_rng(1).random(len(cell), np.float32), cell))
    starts = np.flatnonzero(np.diff(cell[order], prepend=cell[order][0] - 1))
    out = []
    for a, b in zip(starts, [*starts[1:], len(order)]):
        part, colour = xyz[order[a:b]], rgb[order[a:b]]
        centre = (part.min(0) + part.max(0)) / 2
        out.append((centre, float(np.linalg.norm(part - centre, axis=1).max()), part, colour))
    return out


def spline(keys: list, t: float) -> tuple:
    """Camera and target at `t`: a Catmull-Rom curve through the keys."""
    times = [k[0] for k in keys]
    values = np.array([[*k[1], *k[2]] for k in keys], dtype=float)
    t = min(max(t, times[0]), times[-1])
    i = min(max(np.searchsorted(times, t, side="right") - 1, 0), len(keys) - 2)
    u = (t - times[i]) / (times[i + 1] - times[i])
    p1, p2 = values[i], values[i + 1]
    p0 = values[i - 1] if i > 0 else 2 * p1 - p2
    p3 = values[i + 2] if i + 2 < len(keys) else 2 * p2 - p1
    at = 0.5 * (2 * p1 + (p2 - p0) * u + (2 * p0 - 5 * p1 + 4 * p2 - p3) * u**2
                + (3 * p1 - p0 - 3 * p2 + p3) * u**3)
    return at[:3], at[3:]


def height_colours(z: np.ndarray) -> np.ndarray:
    """The height map before the reveal: deep blue at the ground to pale cyan."""
    u = np.clip((z - 25.0) / 230.0, 0.0, 1.0)[:, None] ** 0.6
    return np.array([14, 48, 92.0]) * (1 - u) + np.array([150, 240, 255.0]) * u


def coloured(shot: str, t: float, xyz: np.ndarray, rgb: np.ndarray) -> np.ndarray:
    # The survey's photographs are flat and grey: more contrast and colour.
    c = rgb.astype(np.float32)
    grey = c.mean(1, keepdims=True)
    c = np.clip((grey + (c - grey) * 1.7 - 104) * 1.5 + 128, 0, 255)
    if shot != "towers":
        return c
    front = (t - REVEAL_FROM_S) * REVEAL_M_S
    ahead = np.hypot(xyz[:, 0], xyz[:, 1]) - front
    if front > 0 and ahead.max() < -60:
        return c
    shown = np.where(ahead[:, None] < 0, c, height_colours(xyz[:, 2]))
    if front > 0:
        glow = np.exp(-(ahead / 14.0) ** 2)[:, None]
        shown = shown * (1 - glow) + np.array([255, 190, 90.0]) * glow
    return shown


@numba.njit(cache=True, fastmath=True)
def splat(nearest, w, h, xyz, rgb, camera, axes, focal, point_px_m):
    """Draws a chunk's points as squares, each pixel keeping the nearest."""
    for i in range(len(xyz)):
        x, y, z = xyz[i, 0] - camera[0], xyz[i, 1] - camera[1], xyz[i, 2] - camera[2]
        depth = axes[2, 0] * x + axes[2, 1] * y + axes[2, 2] * z
        if depth < 2.0:
            continue
        px = (axes[0, 0] * x + axes[0, 1] * y + axes[0, 2] * z) / depth * focal + w / 2
        py = (axes[1, 0] * x + axes[1, 1] * y + axes[1, 2] * z) / depth * focal + h / 2
        if not (-MAX_SPLAT_PX < px < w + MAX_SPLAT_PX and -MAX_SPLAT_PX < py < h + MAX_SPLAT_PX):
            continue
        size = min(max(int(np.ceil(point_px_m / depth)), 1), MAX_SPLAT_PX)
        left, top = int(np.floor(px - size / 2 + 0.5)), int(np.floor(py - size / 2 + 0.5))
        key = ((np.uint64(depth * 100) << np.uint64(24)) | (np.uint64(rgb[i, 0]) << np.uint64(16))
               | (np.uint64(rgb[i, 1]) << np.uint64(8)) | np.uint64(rgb[i, 2]))
        for v in range(max(top, 0), min(top + size, h)):
            for u in range(max(left, 0), min(left + size, w)):
                if key < nearest[v * w + u]:
                    nearest[v * w + u] = key


def draw(shot: str, t: float) -> np.ndarray:
    camera, target = spline(SHOTS[shot], t)
    forward = (target - camera) / np.linalg.norm(target - camera)
    right = np.cross(forward, (0, 0, 1.0))
    right /= np.linalg.norm(right)
    axes = np.stack([right, np.cross(forward, right), forward]).astype(np.float32)
    w, h = WIDTH * OVERSAMPLE, HEIGHT * OVERSAMPLE
    focal = w / 2 / np.tan(FIELD_OF_VIEW_RAD / 2)
    slope_x, slope_y = w / 2 / focal, h / 2 / focal
    # Depth (cm) above the colour in one integer: the nearest point's wins.
    nearest = np.full(w * h, np.iinfo(np.uint64).max, dtype=np.uint64)
    for centre, radius, xyz, rgb in POINTS:
        x, y, z = axes @ (centre - camera)
        if (z < -radius or abs(x) - radius * np.hypot(1, slope_x) > max(z, 0) * slope_x
                or abs(y) - radius * np.hypot(1, slope_y) > max(z, 0) * slope_y):
            continue
        far = z - radius > FAR_M
        step = FAR_STEP if far else 1
        part = xyz[: len(xyz) // step] if far else xyz
        colour = rgb[: len(part)]
        shown = coloured(shot, t, part, colour).astype(np.uint8)
        splat(nearest, w, h, part, shown, camera.astype(np.float32), axes, np.float32(focal),
              np.float32(POINT_M * step**0.5 * focal))
    return shade(close_gaps(nearest.reshape(h, w)))


def close_gaps(nearest: np.ndarray) -> np.ndarray:
    """Fills pixels seen between points of a nearer surface: those with
    something at least 3 % nearer on both sides. Outlines do not grow."""
    for reach in (1, 2, 3, 5, 8, 1, 2):
        for axis in (1, 0):
            sides = np.maximum(np.roll(nearest, reach, axis), np.roll(nearest, -reach, axis))
            gap = (sides < nearest) & (nearest - sides > sides >> np.uint64(5))
            nearest = np.where(gap, sides, nearest)
    return nearest


def shade(nearest: np.ndarray) -> np.ndarray:
    """Colours with eye-dome lighting, haze and sky, averaged down."""
    h, w = nearest.shape
    empty = nearest == np.iinfo(np.uint64).max
    depth = np.where(empty, 4000.0, (nearest >> np.uint64(24)).astype(np.float32) / 100)
    colour = np.stack([(nearest >> np.uint64(s)) & np.uint64(255) for s in (16, 8, 0)],
                      axis=-1).astype(np.float32)
    logs = np.log2(depth)
    drop = np.zeros_like(logs)
    for reach in (2, 5):
        for dy, dx in ((0, reach), (0, -reach), (reach, 0), (-reach, 0)):
            drop += np.clip(logs - np.roll(logs, (dy, dx), (0, 1)), 0, 0.05)
    light = np.exp(-drop * 7.0)[..., None]
    up = np.linspace(1, 0, h, dtype=np.float32)[:, None, None]
    sky = np.broadcast_to(SKY_LOW * (1 - up) + SKY_HIGH * up, colour.shape)
    haze = (1 - np.exp(-(depth / 1500.0) ** 2))[..., None]
    lit = colour * light * (1 - haze) + SKY_LOW * haze
    image = np.where(empty[..., None], sky, lit)
    image = image.reshape(HEIGHT, OVERSAMPLE, WIDTH, OVERSAMPLE, 3).mean((1, 3))
    return np.clip(image, 0, 255).astype(np.uint8)


def frame(job: tuple) -> bytes:
    return draw(*job).tobytes()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("shot", choices=sorted(SHOTS))
    parser.add_argument("output", type=Path, help="MP4 to write (a PNG with --still)")
    parser.add_argument("--still", type=float, action="append", metavar="T",
                        help="only the picture at T seconds (repeatable: one under the other)")
    parser.add_argument("--walls", type=Path, metavar="NPZ",
                        help="close the holes in facades with these painted walls "
                             "(target/painted-walls/shinjuku.npz, from render_drive_scene.py)")
    parser.add_argument("--jobs", type=int, default=multiprocessing.cpu_count())
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    for sheet in SHEETS:
        POINTS.extend(load(sheet))
    if args.walls:
        POINTS.extend(painted_walls.read(args.walls, TOCHO))
    print(f"{sum(len(p[2]) for p in POINTS) / 1e6:.0f} million points", flush=True)
    seconds = SHOTS[args.shot][-1][0]
    times = args.still or [k / FPS for k in range(round(seconds * FPS))]
    # Forked, so the workers share the points.
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        frames = pool.imap(frame, [(args.shot, t) for t in times])
        if args.still:
            rows = [np.frombuffer(f, np.uint8).reshape(HEIGHT, WIDTH, 3) for f in frames]
            Image.fromarray(np.concatenate(rows)).save(args.output)
            return
        encoder = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
             "-preset", "medium", "-crf", "14", "-pix_fmt", "yuv420p", str(args.output)],
            stdin=subprocess.PIPE)
        for k, data in enumerate(frames):
            encoder.stdin.write(data)
            if k % 30 == 0:
                print(f"frame {k} of {len(times)}", flush=True)
        encoder.stdin.close()
        if encoder.wait():
            raise SystemExit("ffmpeg failed")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
