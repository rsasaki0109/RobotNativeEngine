#!/usr/bin/env python3
"""Shows a run of example 152 over Tokyo's coloured point cloud, signals and all.

The street is the Tokyo Metropolitan Government's 2023 survey
(render_tokyo_pointcloud.py), its facades closed with PLATEAU's walls in the
survey's colours (painted_walls.py). On it stands what the example's
`--render-overlay` wrote of each frame: with `--show signals` the ways the
satellite signals take over the buildings to the robot (red reflected, purple
diffracted, green direct) and the LiDAR scan of the moment, with `--show lidar`
all scans so far, coloured by height, the latest white. They pass behind
buildings like anything else.

    cargo run --release -p plateau_gnss_navigation --features capture \\
        --example 152_plateau_gnss_navigation -- --quick --realistic --draw 1 \\
        --area shibuya --record-period 0.2 --render-to 66 --render target/ov \\
        --render-stride 1 --render-index-only --render-overlay
    python3 scripts/render_drive_scene.py shibuya target/ov/shibuya/overlay.json \\
        target/promo/plateau-gnss-shibuya.mp4 --show lidar

Needs the area's sheets (scripts/fetch_open_geodata.py tokyopc, example 152's
README) and what render_tokyo_pointcloud.py needs.
"""

import argparse
import json
import math
import multiprocessing
import subprocess
from pathlib import Path

import numba
import numpy as np
from PIL import Image

import painted_walls
import render_claim_scene as claim
import render_tokyo_pointcloud as cloud

FPS = 30
# Per area: its origin in example 152 (degrees), its sheets, and the camera:
# height over the street and distance behind the robot, m, at the start and at the
# end; and its bearing from the robot, rad, at the start, and how far it turns.
AREAS = {
    "shibuya": ((35.6590, 139.7010), claim.SHEETS, (150, 125), (86, 78), 4.6, -0.75),
    "shinjuku": ((35.6905, 139.6955), cloud.SHEETS, (195, 185), (150, 118), 0.3, -0.45),
}
COLOURS = {"reflected": (255, 70, 55), "diffracted": (190, 110, 255), "direct": (90, 255, 150)}
SCAN, TRAIL, ROBOT = (70, 230, 255), (255, 220, 60), (255, 255, 255)
# What is left of a light behind a building.
HIDDEN = 0.22
FRAMES = []
# The scans' points in the survey's heights and where each frame's start, and
# those of the map that piles up, with the frame each came in and its colour.
SCANS, STARTS, PILED = [], [], []
# A piled-up point per cube of this size, m.
PILE_M = 0.12
# From the example's heights to the survey's, m.
LIFT = [0.0]


def height_offset() -> float:
    """From the example's heights to the survey's."""
    some = FRAMES[:: max(len(FRAMES) // 12, 1)]
    return float(np.median([claim.ground_m(*f["truth"][:2]) - f["ground"] for f in some]))


def project(points: np.ndarray, camera: np.ndarray, axes: np.ndarray, focal: float,
            size: tuple) -> tuple:
    seen = (points - camera) @ axes.T
    depth = np.maximum(seen[:, 2], 0.5)
    return (size[0] / 2 + focal * seen[:, 0] / depth, size[1] / 2 + focal * seen[:, 1] / depth,
            seen[:, 2])


def add_light(light: np.ndarray, depths: np.ndarray, at: tuple, colour: tuple, reach: float,
              strength: np.ndarray, slack_m: float) -> None:
    """Adds soft round spots of light, dimmed where something is nearer."""
    x, y, depth = at
    h, w = depths.shape
    ok = (depth > 2) & (x > -9) & (x < w + 9) & (y > -9) & (y < h + 9)
    x, y, depth, strength = x[ok], y[ok], depth[ok], np.broadcast_to(strength, ok.shape)[ok]
    column, row = np.clip(x.astype(int), 0, w - 1), np.clip(y.astype(int), 0, h - 1)
    strength = np.where(depths[row, column] < depth - slack_m, HIDDEN * strength, strength)
    span = int(math.ceil(2.2 * reach))
    for dy in range(-span, span + 1):
        for dx in range(-span, span + 1):
            u, v = np.floor(x).astype(int) + dx, np.floor(y).astype(int) + dy
            inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
            weight = strength * np.exp(-((u + 0.5 - x) ** 2 + (v + 0.5 - y) ** 2) / reach**2)
            np.maximum.at(light, (v[inside], u[inside]),
                          weight[inside, None] * np.array(colour, dtype=np.float32) / 255)


def by_height(z: np.ndarray) -> np.ndarray:
    """Deep blue at the street over cyan and yellow to red at 14 m."""
    stops = np.array([[40, 90, 255], [0, 215, 255], [90, 255, 140], [255, 225, 50], [255, 80, 40]],
                     dtype=np.float32)
    u = np.clip(z / 14.0, 0, 1) ** 0.6 * (len(stops) - 1)
    i = np.minimum(u.astype(int), len(stops) - 2)
    return (stops[i] * (1 - (u - i))[:, None] + stops[i + 1] * (u - i)[:, None]).astype(np.uint8)


def pile_up() -> None:
    """The first point of each small cube over the run, without the people's."""
    of_frame = np.repeat(np.arange(len(FRAMES)), np.diff(STARTS))
    points = SCANS[0]
    fixed = np.ones(len(points), bool)
    for k, frame in enumerate(FRAMES):
        part = points[STARTS[k]:STARTS[k + 1]]
        for x, y in frame["people"]:
            fixed[STARTS[k]:STARTS[k + 1]] &= np.hypot(part[:, 0] - x, part[:, 1] - y) > 0.6
    points, of_frame = points[fixed], of_frame[fixed]
    _, first = np.unique(painted_walls.keys(points, points.min(0) - 1, PILE_M), return_index=True)
    first.sort()
    street = np.median([f["ground"] for f in FRAMES]) + LIFT[0]
    PILED.extend([points[first], of_frame[first], by_height(points[first][:, 2] - street)])


@numba.njit(cache=True, fastmath=True)
def dots(depths, layer, xyz, rgb, camera, axes, focal, size_m, slack_m):
    """Draws points as squares where nothing is nearer than they are but for the
    slack; `layer` holds their depth (cm) above their colour."""
    h, w = depths.shape
    for i in range(len(xyz)):
        x, y, z = xyz[i, 0] - camera[0], xyz[i, 1] - camera[1], xyz[i, 2] - camera[2]
        depth = axes[2, 0] * x + axes[2, 1] * y + axes[2, 2] * z
        if depth < 2.0:
            continue
        px = (axes[0, 0] * x + axes[0, 1] * y + axes[0, 2] * z) / depth * focal + w / 2
        py = (axes[1, 0] * x + axes[1, 1] * y + axes[1, 2] * z) / depth * focal + h / 2
        size = min(max(int(np.ceil(size_m * focal / depth)), 2), 7)
        left, top = int(np.floor(px - size / 2 + 0.5)), int(np.floor(py - size / 2 + 0.5))
        if left < 0 or top < 0 or left + size > w or top + size > h:
            continue
        key = ((np.uint64(depth * 100) << np.uint64(24)) | (np.uint64(rgb[i, 0]) << np.uint64(16))
               | (np.uint64(rgb[i, 1]) << np.uint64(8)) | np.uint64(rgb[i, 2]))
        for v in range(top, top + size):
            for u in range(left, left + size):
                if depth < depths[v, u] + slack_m and key < layer[v, u]:
                    layer[v, u] = key


def scan_picture(k: int, show: str, depths: np.ndarray, camera: np.ndarray,
                 axes: np.ndarray) -> tuple:
    """The LiDAR's points over the picture: colour, and how much of each pixel."""
    layer = np.full(depths.shape, np.iinfo(np.uint64).max, dtype=np.uint64)
    focal = depths.shape[1] / 2 / math.tan(cloud.FIELD_OF_VIEW_RAD / 2)
    view = (camera.astype(np.float32), axes.astype(np.float32), np.float32(focal))
    if show == "lidar":
        points, of_frame, colours = PILED
        n = np.searchsorted(of_frame, k, side="right")
        dots(depths, layer, points[:n], colours[:n], *view, np.float32(0.16), np.float32(1.6))
    now = SCANS[0][STARTS[k]:STARTS[k + 1]]
    colour = (255, 255, 255) if show == "lidar" else SCAN
    # In front of the map's.
    dots(depths, layer, now + 0.15 * axes[2] * -1, np.full((len(now), 3), colour, np.uint8), *view,
         np.float32(0.16), np.float32(1.6))
    drawn = layer != np.iinfo(np.uint64).max
    rgb = np.stack([(layer >> np.uint64(s)) & np.uint64(255) for s in (16, 8, 0)], -1)
    over = cloud.OVERSAMPLE
    shape = (cloud.HEIGHT, over, cloud.WIDTH, over)
    cover = drawn.reshape(shape).mean((1, 3), dtype=np.float32)[..., None]
    total = (rgb * drawn[..., None]).reshape(*shape, 3).mean((1, 3)).astype(np.float32) / 255
    return total, cover


def picture(job: tuple) -> bytes:
    k, area, show = job
    frame = FRAMES[k]
    _, _, first, last, bearing, turn = AREAS[area]
    u = k / max(len(FRAMES) - 1, 1)
    near = claim.ease(min(u / 0.45, 1.0))
    height, back = (a ** (1 - near) * b**near for a, b in zip(first, last))
    way = np.array([f["truth"][:2] for f in FRAMES])
    even = np.exp(-0.5 * ((np.arange(len(way)) - k) / 12.0) ** 2)
    x, y = (way * even[:, None]).sum(0) / even.sum()
    z = frame["ground"] + LIFT[0]
    angle = bearing + turn * u
    target = np.array([x, y, z + 0.2 * height])
    camera = np.array([x + back * math.cos(angle), y + back * math.sin(angle), z + height])
    cloud.SHOTS["drive"] = [(0.0, camera, target), (1.0, camera, target)]
    # The depths too, so that what is drawn on top can stand behind buildings.
    kept = {}
    shade = cloud.shade

    def keep(nearest: np.ndarray) -> np.ndarray:
        kept["depth"] = nearest
        return shade(nearest)

    cloud.shade = keep
    base = cloud.draw("drive", 0.0).astype(np.float32) / 255
    cloud.shade = shade
    depths = (kept["depth"] >> np.uint64(24)).astype(np.float32) / 100
    over = cloud.OVERSAMPLE
    full = depths.reshape(cloud.HEIGHT * over, cloud.WIDTH * over)
    depths = full[::over, ::over]
    forward = (target - camera) / np.linalg.norm(target - camera)
    right = np.cross(forward, (0, 0, 1.0))
    right /= np.linalg.norm(right)
    axes = np.stack([right, np.cross(forward, right), forward])
    size = (cloud.WIDTH, cloud.HEIGHT)
    focal = size[0] / 2 / math.tan(cloud.FIELD_OF_VIEW_RAD / 2)
    light = np.zeros((size[1], size[0], 3), dtype=np.float32)
    lift = np.array([0, 0, LIFT[0]])

    def seen(points: list) -> tuple:
        return project(np.asarray(points, dtype=float) + lift, camera, axes, focal, size)

    trail = np.column_stack([way[: k + 1], np.full(k + 1, frame["ground"] + 0.3)])
    if k:
        steps = np.linspace(0, k, 30 * k + 1)
        trail = np.column_stack([np.interp(steps, range(k + 1), trail[:, i]) for i in range(3)])
        add_light(light, depths, seen(trail), TRAIL, 2.8, np.float32(1.0), 3.0)
    for signal in frame["signals"] if show == "signals" else []:
        points = np.array(signal["points"])
        for a, b in zip(points[:-1], points[1:]):
            length = np.linalg.norm(b - a)
            along = np.arange(0, min(length, 420), 0.12)
            if len(along) == 0:
                continue
            # Pulses run down to the robot.
            pulse = 0.6 + 0.4 * np.exp(-((((along + 1.1 * k) % 26) - 13) / 3.0) ** 2)
            faint = 0.55 if signal["kind"] == "direct" else 1.0
            add_light(light, depths, seen(a + (b - a) * (along / length)[:, None]),
                      COLOURS[signal["kind"]], 2.0, (faint * pulse).astype(np.float32), 1.5)
    robot = seen([[*frame["truth"][:2], frame["ground"] + 0.8]])
    add_light(light, depths, robot, ROBOT, 6.0, np.float32(1.0), 50.0)
    scan, scan_cover = scan_picture(k, show, full, camera, axes)
    dim = 0.78 if show == "signals" else 0.5
    if show == "lidar":
        # The city steps back into grey, for the scans' colours.
        base = 0.35 * base + 0.65 * base.mean(-1, keepdims=True)
    base = dim * base * (1 - scan_cover) + scan
    # Light covers what is under it, and glows around.
    cover = light.max(-1, keepdims=True)
    image = Image.fromarray(np.clip(255 * light, 0, 255).astype(np.uint8))
    glow = np.asarray(image.resize((size[0] // 6, size[1] // 6), Image.BOX)
                      .resize(size, Image.BICUBIC), dtype=np.float32) / 255
    colour = light / np.maximum(cover, 1e-3)
    out = base * (1 - cover) + colour * cover + 0.8 * glow
    return np.clip(255 * out, 0, 255).astype(np.uint8).tobytes()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("area", choices=sorted(AREAS))
    parser.add_argument("overlay", type=Path, help="overlay.json of the example's run")
    parser.add_argument("output", type=Path, help="MP4 to write (a PNG with --still)")
    parser.add_argument("--show", choices=("signals", "lidar"), default="signals")
    parser.add_argument("--still", type=float, action="append", metavar="T",
                        help="only the picture at T seconds of the video (repeatable)")
    parser.add_argument("--jobs", type=int, default=multiprocessing.cpu_count())
    args = parser.parse_args()
    FRAMES.extend(json.loads(args.overlay.read_text()))
    centre, sheets, *_ = AREAS[args.area]
    cloud.TOCHO = claim.zone9(*centre)
    for sheet in sheets:
        cloud.POINTS.extend(cloud.load(sheet))
    LIFT[0] = height_offset()
    buildings = args.overlay.with_name("buildings.bin")
    cloud.POINTS.extend(painted_walls.kept(
        Path(f"target/painted-walls/{args.area}.npz"), cloud.TOCHO, cloud.POINTS, buildings, LIFT[0]))
    points = np.fromfile(args.overlay.with_name("scans.bin"), "<f4").reshape(-1, 3)
    SCANS.append(points + np.array([0, 0, LIFT[0]], np.float32))
    STARTS.extend(np.cumsum([0, *(f["scan"] for f in FRAMES)]).tolist())
    if args.show == "lidar":
        pile_up()
    print(f"{len(FRAMES)} frames, the survey's heights {LIFT[0]:+.2f} m", flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames = [round(s * FPS) for s in args.still] if args.still else range(len(FRAMES))
    jobs = [(k, args.area, args.show) for k in frames]
    size = (cloud.WIDTH, cloud.HEIGHT)
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        if args.still:
            sheet = Image.new("RGB", (size[0], size[1] * len(jobs)))
            for i, data in enumerate(pool.imap(picture, jobs)):
                sheet.paste(Image.frombytes("RGB", size, data), (0, size[1] * i))
            sheet.save(args.output)
            return
        encoder = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{size[0]}x{size[1]}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
             "-preset", "medium", "-crf", "14", "-pix_fmt", "yuv420p", str(args.output)],
            stdin=subprocess.PIPE)
        for data in pool.imap(picture, jobs):
            encoder.stdin.write(data)
        encoder.stdin.close()
        if encoder.wait():
            raise SystemExit("ffmpeg failed")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
