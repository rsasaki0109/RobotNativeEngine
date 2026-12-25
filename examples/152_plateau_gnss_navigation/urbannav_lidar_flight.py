#!/usr/bin/env python3
"""Flies behind the UrbanNav car through its real and its simulated scans.

Reads what `--urbannav-lidar SCANS --export-scans OUT` writes, for scans 0.1 s
apart (`urbannav_lidar.py --every 0.1 --stride 1`). On the left the real
VLP-32C returns pile up along the drive, on the right the simulated returns
along the same beams, both seen by one camera behind and above the car and
coloured by height above the road; the newest revolution is brighter. The
car's reference pose places both. On both sides alike, points where something
stood for less than a second (moving vehicles, mostly) are drawn only briefly,
so they leave no trails.

    python3 examples/152_plateau_gnss_navigation/urbannav_lidar_flight.py \\
        target/urbannav/flight.bin target/promo/urbannav-lidar-sim2real.mp4

Needs numpy, matplotlib (its colour map), Pillow and ffmpeg.
"""

import argparse
import subprocess
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from matplotlib import colormaps
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).parent))
from urbannav_lidar_frames import SENSOR_HEIGHT_M, read_posed  # noqa: E402

WIDTH, HEIGHT, FPS = 1280, 720, 30
# Drawn this much larger and averaged down.
SCALE = 2
HALF = WIDTH * SCALE // 2
ROWS = HEIGHT * SCALE
BACKGROUND = np.array([11, 14, 22], np.float32)
# The camera: this far behind and above the car, looking this far ahead of it.
BEHIND_M, ABOVE_M, AHEAD_M = 27.0, 17.0, 16.0
FOCAL = 0.95 * HALF
# Where the camera's axis meets the picture, from the top: high, as the video's
# caption covers the bottom.
AXIS_ROW = 0.34
NEAR_M = 4.0
# Points nearer to each other than this are drawn once.
CELL_M = 0.10
# A place (a cell of this size) hit over fewer scans than this, first to last,
# held something moving; its points stay for so many scans.
PLACE_M, STANDS_SCANS, BRIEF_SCANS = 0.4, 10, 4
# How long the camera's path is averaged, scans.
SMOOTH = 25
CAR = [(-2.3, -0.9), (2.3, -0.9), (2.3, 0.9), (-2.3, 0.9)]


def to_city(points, pose):
    """Points of a level sensor frame in the city's, relative heights kept."""
    e, n, u, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    return np.column_stack([e + c * points[:, 0] - s * points[:, 1],
                            n + s * points[:, 0] + c * points[:, 1],
                            u + points[:, 2]]).astype(np.float32)


def colours(height):
    """Turbo by height above the road, m, up to 14 m; the road itself dim."""
    t = np.clip((height - 0.3) / 13.7, 0, 1) ** 0.7
    rgb = colormaps["turbo"](0.2 + 0.72 * t)[:, :3] * 255
    road = np.clip((0.7 - height) / 0.5, 0, 1)[:, None]
    return (rgb * (1 - road) + np.array([62, 78, 112]) * road).astype(np.float32)


def cells(points, size):
    c = np.floor(points / size).astype(np.int64) + (1 << 20)
    return (c[:, 0] << 42) | (c[:, 1] << 21) | c[:, 2]


def pile_up(scans, origin, side):
    """Every scan's points once per cell, in order of the scan that first saw
    them: their places, that scan, the last scan to draw them in, colours."""
    points, born, height = [], [], []
    for k, scan in enumerate(scans):
        p = scan[side]
        points.append(to_city(p, np.array(scan["pose"]) - np.array([*origin, 0.0])))
        born.append(np.full(len(p), k, np.int32))
        height.append(p[:, 2] + SENSOR_HEIGHT_M)
    points, born, height = np.vstack(points), np.concatenate(born), np.concatenate(height)
    _, place = np.unique(cells(points, PLACE_M), return_inverse=True)
    seen_first = np.full(place.max() + 1, len(scans), np.int32)
    seen_last = np.zeros(place.max() + 1, np.int32)
    np.minimum.at(seen_first, place, born)
    np.maximum.at(seen_last, place, born)
    stands = (seen_last - seen_first >= STANDS_SCANS)[place]
    gone = np.where(stands, 1 << 30, born + BRIEF_SCANS)
    # What stands is drawn once per cell; what moves, in every scan.
    _, first = np.unique(cells(points, CELL_M) * 2 + stands, return_index=True)
    first = first[stands[first]]
    keep = np.union1d(first, np.flatnonzero(~stands))
    return points[keep], born[keep], gone[keep], colours(height[keep])


def smooth(values):
    pad = np.pad(values, (SMOOTH, SMOOTH), mode="reflect", reflect_type="odd")
    kernel = np.hanning(2 * SMOOTH + 3)[1:-1]
    return np.convolve(pad, kernel / kernel.sum(), mode="valid")


def camera(at, yaw):
    """Eye and axes (right, down, forward) of the camera behind the car."""
    ahead = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    eye = at - BEHIND_M * ahead + np.array([0, 0, ABOVE_M])
    forward = at + AHEAD_M * ahead - eye
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0, 0, 1])
    right /= np.linalg.norm(right)
    return eye, np.stack([right, np.cross(forward, right), forward])


def project(points, eye, axes):
    q = (points - eye) @ axes.T
    return HALF / 2 + FOCAL * q[:, 0] / q[:, 2], ROWS * AXIS_ROW + FOCAL * q[:, 1] / q[:, 2], q[:, 2]


def draw(points, rgb, fresh, eye, axes):
    """The points as squares that shrink with distance, nearest on top."""
    ok = (points - eye) @ axes[2] > NEAR_M
    points, rgb, fresh = points[ok], rgb[ok], fresh[ok]
    x, y, z = project(points, eye, axes)
    ok = (x > -4) & (x < HALF + 4) & (y > -4) & (y < ROWS + 4)
    x, y, z, rgb, fresh = x[ok], y[ok], z[ok], rgb[ok], fresh[ok]
    order = np.argsort(-z)
    x, y, z, rgb, fresh = x[order], y[order], z[order], rgb[order], fresh[order]
    fade = np.clip(1.25 - z / 140.0, 0.3, 1.0)[:, None]
    shade = rgb * (0.8 * fade + BACKGROUND / 255 * (1 - fade))
    shade += fresh[:, None] * (0.2 * rgb + 40)
    size = np.clip(np.round(95.0 / z), 1, 6).astype(int) + (fresh > 0.5)
    image = np.tile(BACKGROUND, (ROWS, HALF, 1))
    depth = np.full(ROWS * HALF, np.inf, np.float32)
    flat = image.reshape(-1, 3)
    for dy in range(size.max(initial=0)):
        for dx in range(size.max(initial=0)):
            use = (size > dx) & (size > dy)
            px = np.floor(x[use]).astype(int) + dx - size[use] // 2
            py = np.floor(y[use]).astype(int) + dy - size[use] // 2
            inside = (px >= 0) & (px < HALF) & (py >= 0) & (py < ROWS)
            at = py[inside] * HALF + px[inside]
            # Far to near, so the nearest of this pass is what stays.
            near = np.full(ROWS * HALF, -1, np.int64)
            near[at] = np.flatnonzero(use)[inside]
            hit = np.flatnonzero(near >= 0)
            hit = hit[z[near[hit]] < depth[hit]]
            depth[hit] = z[near[hit]]
            flat[hit] = shade[near[hit]]
    return np.clip(image, 0, 255).astype(np.uint8)


def draw_car(image, at, yaw, eye, axes):
    """The car as a see-through orange box."""
    c, s = np.cos(yaw), np.sin(yaw)
    corners = np.array([[at[0] + c * x - s * y, at[1] + s * x + c * y, at[2] + z]
                        for z in (-SENSOR_HEIGHT_M, -0.45) for x, y in CAR])
    x, y, _ = project(corners, eye, axes)
    p = list(zip(x, y))
    pen = ImageDraw.Draw(image, "RGBA")
    for face in ([0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7], [4, 5, 6, 7]):
        pen.polygon([p[i] for i in face], fill=(255, 140, 40, 90))
        pen.line([p[i] for i in [*face, face[0]]], fill=(255, 170, 80, 255), width=3)


def label(image, text, font):
    pen = ImageDraw.Draw(image, "RGBA")
    left, top, right, bottom = pen.textbbox((0, 0), text, font=font)
    x, y = 26 * SCALE, 24 * SCALE
    pen.rounded_rectangle([x - 14 * SCALE, y - 10 * SCALE, x + right - left + 14 * SCALE,
                           y + bottom - top + 10 * SCALE], 8 * SCALE, fill=(8, 10, 16, 200))
    pen.text((x - left, y - top), text, font=font, fill=(255, 255, 255, 255))


STATE = {}


def frame(k):
    s = STATE
    t = k * s["step"]
    pose = [np.interp(t, np.arange(len(p)), p) for p in s["car"].T]
    path = [np.interp(t, np.arange(len(p)), p) for p in s["path"].T]
    eye, axes = camera(np.array(path[:3]), path[3])
    out = Image.new("RGB", (2 * HALF, ROWS))
    for i, (points, born, gone, rgb) in enumerate(s["clouds"]):
        seen = np.searchsorted(born, t, side="right")
        there = np.flatnonzero(gone[:seen] >= t)
        fresh = np.clip(1.0 - (t - born[there]) / 3.0, 0, 1).astype(np.float32)
        half = Image.fromarray(draw(points[there], rgb[there], fresh, eye, axes))
        draw_car(half, np.array(pose[:3]), pose[3], eye, axes)
        label(half, s["labels"][i], s["font"])
        out.paste(half, (i * HALF, 0))
    ImageDraw.Draw(out).line([HALF, 0, HALF, ROWS], fill=(230, 234, 242), width=2 * SCALE)
    return out.resize((WIDTH, HEIGHT), Image.BOX).tobytes()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("scans", type=Path, help="file written by --export-scans")
    parser.add_argument("output", type=Path, help="MP4 to write, or a PNG of one moment")
    parser.add_argument("--speed", type=float, default=3.0, help="times real time")
    parser.add_argument("--lead", type=int, default=20,
                        help="scans already piled up when the film starts")
    parser.add_argument("--at", type=float, default=0.6, help="moment of the PNG, 0 to 1")
    parser.add_argument("--labels", default="REAL,SIMULATED", help="left and right label")
    parser.add_argument("--font", default="/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")
    parser.add_argument("--jobs", type=int, default=3)
    args = parser.parse_args()
    scans = read_posed(args.scans)
    car = np.array([s["pose"] for s in scans])
    origin = car[0, :3].copy()
    clouds = [pile_up(scans, origin, side) for side in ("real", "sim")]
    car[:, :3] -= origin
    car[:, 3] = np.unwrap(car[:, 3])
    STATE.update(clouds=clouds, car=car, path=np.column_stack([smooth(v) for v in car.T]),
                 labels=args.labels.split(","), step=10.0 * args.speed / FPS,
                 font=ImageFont.truetype(args.font, 30 * SCALE))
    first = int(args.lead / STATE["step"])
    frames = range(first, int((len(scans) - 1) / STATE["step"]) + 1)
    print(f"{len(scans)} scans, {[len(c[0]) for c in clouds]} points, {len(frames)} frames")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if args.output.suffix == ".png":
        k = frames[int(args.at * (len(frames) - 1))]
        Image.frombytes("RGB", (WIDTH, HEIGHT), frame(k)).save(args.output)
        return
    encoder = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{WIDTH}x{HEIGHT}", "-framerate", str(FPS), "-i", "-", "-c:v", "libx264",
         "-crf", "14", "-pix_fmt", "yuv420p", str(args.output)], stdin=subprocess.PIPE)
    # The workers are forked and share the clouds.
    with Pool(args.jobs) as pool:
        for picture in pool.imap(frame, frames, chunksize=2):
            encoder.stdin.write(picture)
    encoder.stdin.close()
    if encoder.wait():
        raise SystemExit("ffmpeg failed")
    print(f"{args.output}: {len(frames) / FPS:.1f} s, {args.output.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
