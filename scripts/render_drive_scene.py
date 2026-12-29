#!/usr/bin/env python3
"""Shows a run of example 152 over Tokyo's coloured point cloud, signals and all.

The street is the Tokyo Metropolitan Government's 2023 survey as it was measured
(render_tokyo_pointcloud.py), not a model of it. On it stand what the example's
`--render-overlay` wrote of each frame: the ways the satellite signals take over
the buildings to the robot (red reflected, purple diffracted, green direct), its
LiDAR returns (cyan) and its way. They pass behind buildings like anything else.

    cargo run --release -p plateau_gnss_navigation --features capture \\
        --example 152_plateau_gnss_navigation -- --quick --realistic --draw 1 \\
        --area shibuya --record-period 0.2 --render-to 66 --render target/ov \\
        --render-stride 1 --render-index-only --render-overlay
    python3 scripts/render_drive_scene.py shibuya target/ov/shibuya/overlay.json \\
        target/promo/plateau-gnss-shibuya.mp4

Needs the area's sheets (scripts/fetch_open_geodata.py tokyopc, example 152's
README) and what render_tokyo_pointcloud.py needs.
"""

import argparse
import json
import math
import multiprocessing
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image

import render_claim_scene as claim
import render_tokyo_pointcloud as cloud

FPS = 30
# Per area: its origin in example 152 (degrees), its sheets, and the camera:
# height over the street and distance behind the robot, m, at the start and at the
# end; and its bearing from the robot, rad, at the start, and how far it turns.
AREAS = {
    "shibuya": ((35.6590, 139.7010), claim.SHEETS, (175, 150), (118, 88), 4.6, -0.6),
    "shinjuku": ((35.6905, 139.6955), cloud.SHEETS, (190, 165), (150, 102), 0.3, -0.45),
}
COLOURS = {"reflected": (255, 70, 55), "diffracted": (190, 110, 255), "direct": (90, 255, 150)}
SCAN, TRAIL, ROBOT = (70, 230, 255), (255, 220, 60), (255, 255, 255)
# What is left of a light behind a building.
HIDDEN = 0.22
FRAMES = []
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


def picture(job: tuple) -> bytes:
    k, area = job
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
    depths = depths[: cloud.HEIGHT * over : over, : cloud.WIDTH * over : over]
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

    if frame["scan"]:
        add_light(light, depths, seen(frame["scan"]), SCAN, 1.25, np.float32(1.0), 2.5)
    trail = np.column_stack([way[: k + 1], np.full(k + 1, frame["ground"] + 0.3)])
    if k:
        steps = np.linspace(0, k, 30 * k + 1)
        trail = np.column_stack([np.interp(steps, range(k + 1), trail[:, i]) for i in range(3)])
        add_light(light, depths, seen(trail), TRAIL, 2.8, np.float32(1.0), 3.0)
    for signal in frame["signals"]:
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
    # Light covers what is under it, and glows around.
    cover = light.max(-1, keepdims=True)
    image = Image.fromarray(np.clip(255 * light, 0, 255).astype(np.uint8))
    glow = np.asarray(image.resize((size[0] // 6, size[1] // 6), Image.BOX)
                      .resize(size, Image.BICUBIC), dtype=np.float32) / 255
    colour = light / np.maximum(cover, 1e-3)
    out = base * 0.78 * (1 - cover) + colour * cover + 0.8 * glow
    return np.clip(255 * out, 0, 255).astype(np.uint8).tobytes()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("area", choices=sorted(AREAS))
    parser.add_argument("overlay", type=Path, help="overlay.json of the example's run")
    parser.add_argument("output", type=Path, help="MP4 to write (a PNG with --still)")
    parser.add_argument("--from", dest="first", type=float, default=0.0, metavar="S",
                        help="leave out the run before S seconds")
    parser.add_argument("--to", dest="last", type=float, default=math.inf, metavar="S")
    parser.add_argument("--still", type=float, action="append", metavar="T",
                        help="only the picture at T seconds of the video (repeatable)")
    parser.add_argument("--jobs", type=int, default=multiprocessing.cpu_count())
    args = parser.parse_args()
    FRAMES.extend(f for f in json.loads(args.overlay.read_text())
                  if args.first <= f["t"] <= args.last)
    centre, sheets, *_ = AREAS[args.area]
    cloud.TOCHO = claim.zone9(*centre)
    for sheet in sheets:
        cloud.POINTS.extend(cloud.load(sheet))
    LIFT[0] = height_offset()
    print(f"{len(FRAMES)} frames, the survey's heights {LIFT[0]:+.2f} m", flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames = [round(s * FPS) for s in args.still] if args.still else range(len(FRAMES))
    jobs = [(k, args.area) for k in frames]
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
