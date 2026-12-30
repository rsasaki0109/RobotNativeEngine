#!/usr/bin/env python3
"""Follows example 152's robot from close behind, over Tokyo's coloured point cloud.

The camera comes down from above and stays a few metres behind the robot. The
street is the Tokyo Metropolitan Government's 2023 survey: its ground laid out
closely in the survey's colours, its facades closed with PLATEAU's walls
(painted_walls.py), everything else its points. What the survey's day had standing
on the street (people, cars) is left out, but for what the LiDAR meets. On it are the run's own robot, the people
around it and, from its `--render-overlay`, the LiDAR scan of the moment as the
sensor measures it (0.2 degrees between points), what it has seen so far of
all that stands, coloured by height, and with `--signals` the ways of the
satellite signals (red reflected, purple diffracted, green direct).

    cargo run --release -p plateau_gnss_navigation --features capture \\
        --example 152_plateau_gnss_navigation -- --quick --realistic --draw 1 \\
        --area shinjuku --record-period 0.05 --render-from 226 --render-to 244 \\
        --render target/near --render-stride 1 --render-index-only --render-overlay
    python3 scripts/render_chase_scene.py shinjuku target/near/shinjuku/overlay.json \\
        target/promo/plateau-gnss-shinjuku.mp4 --signals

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
import render_drive_scene as drive
import render_tokyo_pointcloud as cloud

WIDTH, HEIGHT, FPS = cloud.WIDTH, cloud.HEIGHT, 30
OVER = 2
FIELD_OF_VIEW_RAD = 1.15
# The camera behind the robot and above the street, m, and how long it comes down, s.
BEHIND_M, ABOVE_M = 4.6, 2.3
DOWN_S = 2.6
# The survey is drawn this far around the way, m, and the ground laid this closely.
REACH_M, GROUND_M = 260.0, 0.07
GROUND_REACH_M = 45.0
# Where the light comes from (east, north, up).
SUN = np.array([-0.45, -0.35, 0.82]) / np.linalg.norm([-0.45, -0.35, 0.82])
NONE = np.iinfo(np.uint64).max
FRAMES, WORLD, NOW, TRUNKS, GROUND = [], [], [], [], {}
# Points of anything but the ground nearer to the camera than this are left out, m.
CLEAR_M = 7.0
# People nearer than this to the low camera would hide the robot, m.
HIDING_M = 3.6


def blurred(image: np.ndarray, sigma: float) -> np.ndarray:
    reach = np.arange(-int(3 * sigma) - 1, int(3 * sigma) + 2)
    kernel = np.exp(-0.5 * (reach / sigma) ** 2).astype(np.float32)
    kernel /= kernel.sum()
    for axis in (0, 1):
        total = np.zeros_like(image)
        for shift, weight in zip(reach, kernel):
            total += weight * np.roll(image, shift, axis)
        image = total
    return image


def filled(total: np.ndarray, count: np.ndarray, sigmas: tuple) -> np.ndarray:
    """Means of a sparse picture, sharp where it is dense and softer where not."""
    out, left = np.zeros_like(total), np.ones(count.shape, np.float32)
    for sigma in sigmas:
        weight = blurred(count, sigma)
        sure = left * np.clip(weight / 0.03, 0, 1)
        soft = [blurred(total[..., c], sigma) for c in range(total.shape[-1])]
        out += (sure / np.maximum(weight, 1e-6))[..., None] * np.stack(soft, -1)
        left -= sure
    return out / np.maximum(1 - left, 1e-6)[..., None]


def lay_ground(xyz: np.ndarray, rgb: np.ndarray, way: np.ndarray) -> np.ndarray:
    """The street about the way as closely laid points; returns which of the
    survey's points it stands for, or are of what stood on it that day."""
    low, high = way.min(0) - GROUND_REACH_M, way.max(0) + GROUND_REACH_M
    near = ((xyz[:, :2] > low) & (xyz[:, :2] < high)).all(1)
    points, colours = xyz[near], rgb[near].astype(np.float32)
    GROUND.update(low=low, form=street_form())
    over = points[:, 2] - ground_at(points[:, :2])
    flat = np.abs(over) < 0.45
    # Its colours, on a finer grid, from the points on it.
    fine = 0.14
    shape = tuple(((high - low) / fine).astype(int) + 1)
    j = ((points[flat, :2] - low) / fine).astype(int)
    total, count = np.zeros((*shape, 3), np.float32), np.zeros(shape, np.float32)
    np.add.at(total, (j[:, 0], j[:, 1]), colours[flat])
    np.add.at(count, (j[:, 0], j[:, 1]), 1.0)
    GROUND.update(fine=fine, colour=filled(total, count, (0.9, 2.2, 7.0, 25.0)))
    east, north = (np.arange(a, b, GROUND_M, np.float32) for a, b in zip(low, high))
    grid = np.stack(np.meshgrid(east, north, indexing="ij"), -1).reshape(-1, 2)
    close = np.zeros(len(grid), bool)
    for x, y in way[:: max(len(way) // 12, 1)]:
        close |= np.hypot(grid[:, 0] - x, grid[:, 1] - y) < GROUND_REACH_M
    grid = grid[close]
    laid = np.column_stack([grid, ground_at(grid)]).astype(np.float32)
    WORLD.extend((c, r, p, q, GROUND_M * 1.5) for c, r, p, q in
                 painted_walls.chunks(laid, tint(sampled(GROUND["colour"], grid, fine))))
    gone = np.zeros(len(xyz), bool)
    gone[np.flatnonzero(near)[over < 2.6]] = True
    return gone


def sampled(picture: np.ndarray, at: np.ndarray, cell: float) -> np.ndarray:
    """A grid's values between its cells."""
    u = (at - GROUND["low"]) / cell - 0.5
    i = np.clip(np.floor(u).astype(int), 0, np.array(picture.shape[:2]) - 2)
    f = np.clip(u - i, 0, 1).astype(np.float32)
    fx, fy = f[:, :1], f[:, 1:]
    a, b = i[:, 0], i[:, 1]
    return ((picture[a, b] * (1 - fx) + picture[a + 1, b] * fx) * (1 - fy)
            + (picture[a, b + 1] * (1 - fx) + picture[a + 1, b + 1] * fx) * fy)


def street_form() -> tuple:
    """The street the robot and its LiDAR stand on: a gently bent surface through the
    scans' lowest returns, which people and scans then fit exactly."""
    some = np.concatenate([
        drive.SCANS[0][drive.STARTS[k]:drive.STARTS[k + 1]]
        for k in range(0, len(FRAMES), max(len(FRAMES) // 30, 1))])
    level = np.median([f["ground"] for f in FRAMES]) + drive.LIFT[0]
    middle = np.mean([f["truth"][:2] for f in FRAMES], axis=0)
    some = some[np.abs(some[:, 2] - level) < 1.0]
    for f in FRAMES[::10]:
        # The wheels stand on it too, and hold it where there are few returns.
        some = np.vstack([some, np.repeat([[*f["truth"][:2], f["ground"] + drive.LIFT[0]]], 40, 0)])
    keep = np.abs(some[:, 2] - level) < 0.4
    for limit in (0.25, 0.12, 0.07, 0.07):
        fit = np.linalg.lstsq(bends(some[keep, :2] - middle), some[keep, 2], rcond=None)[0]
        keep = np.abs(some[:, 2] - bends(some[:, :2] - middle) @ fit) < limit
    return middle, fit


def bends(at: np.ndarray) -> np.ndarray:
    x, y = at[:, 0] / 30, at[:, 1] / 30
    # Flat again far off, where nothing holds the bend.
    x, y = 1.6 * np.tanh(x / 1.6), 1.6 * np.tanh(y / 1.6)
    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], -1)


def ground_at(at: np.ndarray) -> np.ndarray:
    middle, fit = GROUND["form"]
    return (bends(at - middle) @ fit).astype(np.float32)


def tint(rgb: np.ndarray) -> np.ndarray:
    """The survey's flat photographs with more contrast and colour, as the flights'."""
    return cloud.coloured("chase", 0.0, None, rgb).astype(np.uint8)


@numba.njit(cache=True, fastmath=True)
def splat(nearest, xyz, rgb, camera, axes, focal, size_m, most, clear_m):
    """Draws points as squares of their size, each pixel keeping the nearest."""
    h, w = nearest.shape
    for i in range(len(xyz)):
        x, y, z = xyz[i, 0] - camera[0], xyz[i, 1] - camera[1], xyz[i, 2] - camera[2]
        depth = axes[2, 0] * x + axes[2, 1] * y + axes[2, 2] * z
        if depth < 0.6 or x * x + y * y + z * z < clear_m * clear_m:
            continue
        px = (axes[0, 0] * x + axes[0, 1] * y + axes[0, 2] * z) / depth * focal + w / 2
        py = (axes[1, 0] * x + axes[1, 1] * y + axes[1, 2] * z) / depth * focal + h / 2
        if not (-most < px < w + most and -most < py < h + most):
            continue
        size = min(max(int(np.ceil(size_m * focal / depth)), 1), most)
        left, top = int(np.floor(px - size / 2 + 0.5)), int(np.floor(py - size / 2 + 0.5))
        key = ((np.uint64(depth * 1000) << np.uint64(24)) | (np.uint64(rgb[i, 0]) << np.uint64(16))
               | (np.uint64(rgb[i, 1]) << np.uint64(8)) | np.uint64(rgb[i, 2]))
        for v in range(max(top, 0), min(top + size, h)):
            for u in range(max(left, 0), min(left + size, w)):
                if key < nearest[v, u]:
                    nearest[v, u] = key


@numba.njit(cache=True, fastmath=True)
def triangles(nearest, seen, rgb):
    """Draws triangles given as pixels and depth per corner."""
    h, w = nearest.shape
    for t in range(len(seen)):
        a, b, c = seen[t, 0], seen[t, 1], seen[t, 2]
        if min(a[2], b[2], c[2]) < 0.3:
            continue
        area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(area) < 1e-9:
            continue
        u0, u1 = max(int(min(a[0], b[0], c[0])), 0), min(int(max(a[0], b[0], c[0])) + 1, w - 1)
        v0, v1 = max(int(min(a[1], b[1], c[1])), 0), min(int(max(a[1], b[1], c[1])) + 1, h - 1)
        colour = ((np.uint64(rgb[t, 0]) << np.uint64(16)) | (np.uint64(rgb[t, 1]) << np.uint64(8))
                  | np.uint64(rgb[t, 2]))
        for v in range(v0, v1 + 1):
            for u in range(u0, u1 + 1):
                x, y = u + 0.5, v + 0.5
                q = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / area
                r = ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / area
                if q < 0 or r < 0 or q + r > 1:
                    continue
                depth = 1.0 / ((1 - q - r) / a[2] + q / b[2] + r / c[2])
                key = (np.uint64(depth * 1000) << np.uint64(24)) | colour
                if key < nearest[v, u]:
                    nearest[v, u] = key


def view(camera: np.ndarray, target: np.ndarray) -> tuple:
    forward = (target - camera) / np.linalg.norm(target - camera)
    right = np.cross(forward, (0, 0, 1.0))
    right /= np.linalg.norm(right)
    return (np.stack([right, np.cross(forward, right), forward]).astype(np.float32),
            np.float32(WIDTH * OVER / 2 / math.tan(FIELD_OF_VIEW_RAD / 2)))


def smooth_way() -> np.ndarray:
    """The robot's way as the camera follows it: east, north and heading as a vector."""
    raw = np.array([[*f["truth"][:2], math.cos(f["truth"][2]), math.sin(f["truth"][2])]
                    for f in FRAMES])
    out = np.empty_like(raw)
    for k in range(len(raw)):
        for column, width in ((slice(0, 2), 5.0), (slice(2, 4), 30.0)):
            even = np.exp(-0.5 * ((np.arange(len(raw)) - k) / width) ** 2)
            out[k, column] = (raw[:, column] * even[:, None]).sum(0) / even.sum()
    return out


def camera_at(k: int) -> tuple:
    x, y, cos, sin = NOW[0][k]
    ahead = np.array([cos, sin]) / math.hypot(cos, sin)
    z = float(ground_at(np.array([[x, y]]))[0])
    down = claim.ease(k / FPS / DOWN_S)
    # A slow swing from one side to the other.
    side = 0.34 * math.sin(2 * math.pi * (k / FPS) / 13.0 + 0.5)
    back = np.array([-ahead[0] * math.cos(side) + ahead[1] * math.sin(side),
                     -ahead[1] * math.cos(side) - ahead[0] * math.sin(side)])
    above = 60.0 ** (1 - down) * ABOVE_M**down
    behind = 34.0 ** (1 - down) * BEHIND_M**down
    camera = np.array([*(np.array([x, y]) + behind * back), z + above])
    target = np.array([*(np.array([x, y]) + 1.6 * down * ahead), z + 0.95 * down])
    return camera, target, z


def shadowed(corners: np.ndarray, at: np.ndarray) -> np.ndarray:
    """How much of the light on the ground at places the bodies' shadows take."""
    low = at.min(0) - 0.5
    cell = 0.03
    shape = np.minimum(((at.max(0) - low + 1.0) / cell).astype(int), 3000)
    z = ground_at(corners.reshape(-1, 3)[:, :2]).reshape(-1, 3)
    drop = corners[..., 2] - z
    fall = corners[..., :2] - drop[..., None] * (SUN[:2] / SUN[2])
    seen = np.concatenate([(fall - low) / cell, np.ones((*drop.shape, 1))], -1).astype(np.float32)
    buffer = np.full((shape[1], shape[0]), NONE, np.uint64)
    triangles(buffer, seen, np.zeros((len(seen), 3), np.uint8))
    dark = blurred((buffer != NONE).astype(np.float32), 1.6)
    i = np.clip(((at - low) / cell).astype(int), 0, shape - 1)
    return dark[i[:, 1], i[:, 0]]


def bodies(k: int, camera: np.ndarray) -> tuple:
    """The robot's and people's triangles, lit, without people right before the camera."""
    a, b = NOW[2][k], NOW[2][k + 1]
    corners = NOW[3][a:b].astype(np.float32).copy()
    paint = NOW[4][a:b].astype(np.float32)
    corners[..., 2] += drive.LIFT[0]
    people = np.array(FRAMES[k]["people"]).reshape(-1, 2)
    people = people[np.hypot(*(people - camera[:2]).T) < HIDING_M]
    for person in people if camera[2] < ground_at(camera[None, :2])[0] + 4 else []:
        apart = np.hypot(*(corners.mean(1)[:, :2] - person).T) > 0.75
        # The robot stays: it may stand close by.
        apart |= np.hypot(*(corners.mean(1)[:, :2] - FRAMES[k]["truth"][:2]).T) < 0.75
        corners, paint = corners[apart], paint[apart]
    # With the trunks of the trees around.
    corners = np.concatenate([corners, TRUNKS[0]])
    paint = np.concatenate([paint, np.tile(np.float32([104, 84, 66, 0]), (len(TRUNKS[0]), 1))])
    normal = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-9)
    # Which way a face points is not always known: it is lit from its brighter side
    # when up, and half otherwise.
    sun = np.abs(normal @ SUN.astype(np.float32))
    light = 0.42 + 0.7 * sun + 0.12 * np.abs(normal[:, 2])
    light = np.maximum(light, 1.6 * paint[:, 3] / 255)
    return corners, np.clip(paint[:, :3] * light[:, None], 0, 255).astype(np.uint8)


def picture(job: tuple) -> bytes:
    k, signals = job
    camera, target, z = camera_at(k)
    axes, focal = view(camera, target)
    place = camera.astype(np.float32)
    size = (HEIGHT * OVER, WIDTH * OVER)
    nearest = np.full(size, NONE, np.uint64)
    slope = np.array([size[1], size[0]]) / 2 / focal
    corners, paint = bodies(k, camera)
    for centre, radius, xyz, rgb, spread in WORLD:
        x, y, depth = axes @ (centre - place)
        if (depth < -radius or abs(x) - radius * math.hypot(1, slope[0]) > max(depth, 0) * slope[0]
                or abs(y) - radius * math.hypot(1, slope[1]) > max(depth, 0) * slope[1]):
            continue
        # Far off, fewer and larger.
        step = 1 if depth - radius < 60 else 3 if depth - radius < 140 else 8
        splat(nearest, xyz[: len(xyz) // step], rgb[: len(xyz) // step], place, axes, focal,
              np.float32(spread * step**0.5), 60, np.float32(0 if spread == GROUND_M * 1.5 else CLEAR_M))
    image = lit(nearest)
    depths = (nearest >> np.uint64(24)).astype(np.float32) / 1000
    depths[nearest == NONE] = 4000.0
    image = with_shadows(image, depths, corners, camera, axes, focal)
    body = np.full(size, NONE, np.uint64)
    seen = (corners - place) @ axes.T
    front = np.maximum(seen[..., 2:], 1e-3)
    at = np.concatenate([focal * seen[..., :2] / front + np.array([size[1] / 2, size[0] / 2]),
                         seen[..., 2:]], -1).astype(np.float32)
    triangles(body, at, paint)
    in_front = (body >> np.uint64(24)).astype(np.float32) / 1000 < depths + 0.4
    drawn = (body != NONE) & in_front
    image = np.where(drawn[..., None], colours(body), image)
    depths = np.where(drawn, (body >> np.uint64(24)).astype(np.float32) / 1000, depths)
    image = scans(k, image, depths, drawn, place, axes, focal)
    small = image.reshape(HEIGHT, OVER, WIDTH, OVER, 3).mean((1, 3)) / 255
    if signals:
        small = beams(k, small, depths[::OVER, ::OVER], camera, axes, focal / OVER)
    return np.clip(255 * small, 0, 255).astype(np.uint8).tobytes()


def colours(keys: np.ndarray) -> np.ndarray:
    return np.stack([(keys >> np.uint64(s)) & np.uint64(255) for s in (16, 8, 0)],
                    -1).astype(np.float32)


def lit(nearest: np.ndarray) -> np.ndarray:
    """The street in an evening's light: colours, dark at depth steps, haze, sky."""
    empty = nearest == NONE
    depth = np.where(empty, 4000.0, (nearest >> np.uint64(24)).astype(np.float32) / 1000)
    logs = np.log2(depth)
    drop = np.zeros_like(logs)
    for reach in (2, 5):
        for dy, dx in ((0, reach), (0, -reach), (reach, 0), (-reach, 0)):
            drop += np.clip(logs - np.roll(logs, (dy, dx), (0, 1)) - 0.02, 0, 0.05)
    light = np.exp(-drop * 5.0)[..., None]
    h = len(nearest)
    up = np.linspace(1, 0, h, dtype=np.float32)[:, None, None]
    sky = cloud.SKY_LOW * (1 - up) + cloud.SKY_HIGH * up
    haze = (1 - np.exp(-((depth / 420.0) ** 2)))[..., None]
    image = 0.76 * colours(nearest) * light * (1 - haze) + cloud.SKY_LOW * haze
    return np.where(empty[..., None], sky, image).astype(np.float32)


def with_shadows(image: np.ndarray, depths: np.ndarray, corners: np.ndarray, camera: np.ndarray,
                 axes: np.ndarray, focal: float) -> np.ndarray:
    h, w = depths.shape
    v, u = np.nonzero(depths < 30)
    if len(u) == 0:
        return image
    depth = depths[v, u]
    rays = np.stack([(u + 0.5 - w / 2) / focal, (v + 0.5 - h / 2) / focal, np.ones(len(u))], -1)
    places = camera + (rays * depth[:, None]) @ axes
    flat = np.abs(places[:, 2] - ground_at(places[:, :2])) < 0.25
    if flat.any():
        dark = shadowed(corners, places[flat, :2])
        image[v[flat], u[flat]] *= (1 - 0.55 * dark)[:, None]
    return image


def scans(k: int, image: np.ndarray, depths: np.ndarray, body: np.ndarray, place: np.ndarray, axes: np.ndarray,
          focal: float) -> np.ndarray:
    """What the LiDAR has seen of all that stands, and its scan of the moment."""
    points, of_frame, tints = drive.PILED
    layer = np.full(depths.shape, NONE, np.uint64)
    n = np.searchsorted(of_frame, k, side="right")
    # Through what the survey has a little nearer, but not through the bodies.
    behind = np.where(body, depths - 1.45, depths)
    drive.dots(behind, layer, points[:n], tints[:n], place, axes, focal, np.float32(0.035),
               np.float32(1.4))
    past = layer != NONE
    image = np.where(past[..., None], 0.25 * image + 0.75 * colours(layer), image)
    now = drive.SCANS[0][drive.STARTS[k]:drive.STARTS[k + 1]]
    layer = np.full(depths.shape, NONE, np.uint64)
    white = np.full((len(now), 3), (120, 245, 255), np.uint8)
    drive.dots(depths, layer, now, white, place, axes, focal, np.float32(0.03), np.float32(0.35))
    fresh = (layer != NONE).astype(np.float32)
    image = image * (1 - fresh[..., None]) + colours(np.where(layer == NONE, 0, layer)) * fresh[..., None]
    # The scan of the moment glows.
    small = Image.fromarray((255 * fresh).astype(np.uint8)).resize((WIDTH // 4, HEIGHT // 4), Image.BOX)
    glow = np.asarray(small.resize((WIDTH * OVER, HEIGHT * OVER), Image.BICUBIC), dtype=np.float32)
    return image + 0.45 * glow[..., None] * np.array([0.3, 0.9, 1.0], np.float32)


def beams(k: int, image: np.ndarray, depths: np.ndarray, camera: np.ndarray, axes: np.ndarray,
          focal: float) -> np.ndarray:
    light = np.zeros_like(image, dtype=np.float32)
    lift = np.array([0, 0, drive.LIFT[0]])
    for signal in FRAMES[k]["signals"]:
        points = np.array(signal["points"]) + lift
        for a, b in zip(points[:-1], points[1:]):
            length = np.linalg.norm(b - a)
            # Closer steps near the camera.
            reach = min(length, 300)
            if reach < 0.01:
                continue
            along = [0.0]
            while along[-1] < reach:
                near = np.linalg.norm(a + (b - a) * (along[-1] / length) - camera)
                along.extend(along[-1] + near * 0.0016 * np.arange(1, 65))
            along = np.array(along)
            along = along[along <= reach]
            pulse = 0.65 + 0.35 * np.exp(-((((along + 0.7 * k) % 18) - 9) / 2.0) ** 2)
            at = drive.project(a + (b - a) * (along / length)[:, None], camera, axes, focal,
                               (WIDTH, HEIGHT))
            faint = 0.55 if signal["kind"] == "direct" else 1.0
            drive.add_light(light, depths, at, drive.COLOURS[signal["kind"]], 2.0,
                            (faint * pulse).astype(np.float32), 1.5)
    cover = light.max(-1, keepdims=True)
    glow = Image.fromarray(np.clip(255 * light, 0, 255).astype(np.uint8))
    glow = glow.resize((WIDTH // 6, HEIGHT // 6), Image.BOX).resize((WIDTH, HEIGHT), Image.BICUBIC)
    colour = light / np.maximum(cover, 1e-3)
    return image * (1 - cover) + colour * cover + 0.6 * np.asarray(glow, dtype=np.float32) / 255


def lay_walls(buildings: Path, survey: list, middle: np.ndarray) -> None:
    """The walls around, closely laid where the camera comes near; the trunks of
    trees among them are kept as they are."""
    corners = np.fromfile(buildings, "<f4").reshape(-1, 3, 3)
    side = np.linalg.norm(corners - np.roll(corners, 1, axis=1), axis=2).min(1)
    away = np.hypot(*(corners.mean(1)[:, :2] - middle).T)
    trunk = side < painted_walls.TRUNK_M
    TRUNKS.append(corners[trunk & (away < 60)] + np.array([0, 0, drive.LIFT[0]], np.float32))
    span = np.hypot(*(corners - corners.mean(1, keepdims=True))[..., :2].max(1).T)
    for chosen, spacing, behind in (((away - span < 55), 0.13, 0.12),
                                    ((away - span >= 55) & (away < REACH_M), 0.4, 0.5)):
        painted = painted_walls.paint(survey, corners[chosen & ~trunk], drive.LIFT[0], spacing, behind)
        WORLD.extend((c, r, p, tint(q), 1.3 * spacing) for c, r, p, q in painted)


def load(args: argparse.Namespace) -> None:
    FRAMES.extend(json.loads(args.overlay.read_text()))
    drive.FRAMES.extend(FRAMES)
    centre, sheets, *_ = drive.AREAS[args.area]
    cloud.TOCHO = claim.zone9(*centre)
    for sheet in sheets:
        cloud.POINTS.extend(cloud.load(sheet))
    drive.LIFT[0] = drive.height_offset()
    way = np.array([f["truth"][:2] for f in FRAMES])
    near = [p for p in cloud.POINTS
            if np.hypot(*(p[0][:2] - way.mean(0))) < REACH_M + p[1]]
    xyz, rgb = np.concatenate([p[2] for p in near]), np.concatenate([p[3] for p in near])
    points = np.fromfile(args.overlay.with_name("scans.bin"), "<f4").reshape(-1, 3)
    drive.SCANS.append(points + np.array([0, 0, drive.LIFT[0]], np.float32))
    drive.STARTS.extend(np.cumsum([0, *(f["scan"] for f in FRAMES)]).tolist())
    gone = lay_ground(xyz, rgb, way)
    drive.PILE_M = 0.05
    drive.pile_up()
    points, of_frame, tints = drive.PILED
    stands = points[:, 2] - ground_at(points[:, :2]) > 0.35
    drive.PILED[:] = [points[stands], of_frame[stands], tints[stands]]
    # What the run's LiDAR meets there (hedges, posts) does stand on the street.
    low = xyz.min(0) - 1
    # Single points in the air are not things.
    cells, many = np.unique(painted_walls.keys(xyz[gone], low, 0.5), return_counts=True)
    met = np.unique(painted_walls.keys(points[stands], low, 0.5))
    there = gone & (xyz[:, 2] - ground_at(xyz[:, :2]) > 0.3)
    there[there] = np.isin(painted_walls.keys(xyz[there], low, 0.5),
                           np.intersect1d(met, cells[many >= 8]))
    WORLD.extend((c, r, p, tint(q), 0.16) for c, r, p, q in
                 painted_walls.chunks(xyz[there], rgb[there]))
    keep = ~gone
    WORLD.extend((c, r, p, tint(q), 0.32) for c, r, p, q in
                 painted_walls.chunks(xyz[keep], rgb[keep]))
    lay_walls(args.overlay.with_name("buildings.bin"), near, way.mean(0))
    cloud.POINTS.clear()
    corners = np.fromfile(args.overlay.with_name("bodies.bin"), "<f4").reshape(-1, 3, 3)
    paint = np.fromfile(args.overlay.with_name("bodies-colours.bin"), np.uint8).reshape(-1, 4)
    starts = np.cumsum([0, *(f["bodies"] for f in FRAMES)]).tolist()
    NOW.extend([smooth_way(), None, starts, corners, paint])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("area", choices=sorted(drive.AREAS))
    parser.add_argument("overlay", type=Path, help="overlay.json of the example's run")
    parser.add_argument("output", type=Path, help="MP4 to write (a PNG with --still)")
    parser.add_argument("--signals", action="store_true", help="show the satellite signals")
    parser.add_argument("--still", type=float, action="append", metavar="T",
                        help="only the picture at T seconds of the video (repeatable)")
    parser.add_argument("--jobs", type=int, default=multiprocessing.cpu_count())
    args = parser.parse_args()
    load(args)
    print(f"{len(FRAMES)} frames", flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames = [round(s * FPS) for s in args.still] if args.still else range(len(FRAMES))
    jobs = [(k, args.signals) for k in frames]
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        if args.still:
            sheet = Image.new("RGB", (WIDTH, HEIGHT * len(jobs)))
            for i, data in enumerate(pool.imap(picture, jobs)):
                sheet.paste(Image.frombytes("RGB", (WIDTH, HEIGHT), data), (0, HEIGHT * i))
            sheet.save(args.output)
            return
        encoder = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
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
