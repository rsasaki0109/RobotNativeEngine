#!/usr/bin/env python3
"""MP4 of example 165 `--drones N --meet` in 3D: drones correcting each other
over the city they mapped.

Input is the run's `DIR` (`DIR/droneN/` with `preview_rgb/cam0`,
`preview_depth/cam0`, `visloc_calib.json`, `gt.tum` and
`slam/trajectory_{causal,truth}.tum`) and the run's log (the example's
standard output), whose "met drone J's frame" lines give the meetings.

The city is every drone's RGB-D frames fused into one TSDF (as
`visual_active_slam_tsdf.py` does) at the true camera poses: it is the
backdrop only. Over it, each drone's true path is faint and its estimate
(the pose it steered on) bright, with the error between them in red. The
view turns slowly over the whole flight; around each meeting that moved an
estimate by `--min-jump` or more it flies down to the drone and the clock
slows, so the estimate can be seen jumping back onto the truth, with a
line to where the other drone took the frame that was matched. On the
right: each drone's error against time, the meetings, and at a meeting the
two camera images that were matched.

Each drone's VIO world starts at its body on its pad (x forward, y left,
z up), and the pads all face the same way, so the others' worlds are the
first's moved by the pads' offset (from `gt.tum`).

Usage:
  aerial_meet_3d.py DIR RUN.log OUT.mp4 [--voxel 0.4] [--trunc 1.0] [--max-depth 35]
      [--cut 60] [--height 50] [--below 15] [--rest-height 0.3] [--fuse-every 2]
      [--fps 20] [--speed 10] [--slow 2] [--before 5] [--after 5] [--zoom 12]
"""

import argparse
import glob
import json
import math
import os
import re
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

parser = argparse.ArgumentParser()
parser.add_argument("dir")
parser.add_argument("log")
parser.add_argument("out")
parser.add_argument("--voxel", type=float, default=0.4)
parser.add_argument("--trunc", type=float, default=1.0)
parser.add_argument("--max-depth", type=float, default=35.0)
parser.add_argument("--cut", type=float, default=60.0, help="nothing above this height over the pad is drawn (m)")
parser.add_argument("--height", type=float, default=50.0, help="the volume's top above the pad (m)")
parser.add_argument("--below", type=float, default=15.0, help="how far below the pad the volume reaches (m)")
parser.add_argument("--rest-height", type=float, default=0.3, help="the body's height above its pad at rest (m)")
parser.add_argument("--fuse-every", type=int, default=2, help="fuse every Nth RGB-D frame")
parser.add_argument("--lens", type=float, default=1.6, help="the overview's focal length, times 0.9 x height")
parser.add_argument("--fps", type=float, default=20)
parser.add_argument("--speed", type=float, default=10, help="seconds of flight per second of video")
parser.add_argument("--slow", type=float, default=1.5, help="the same around a meeting")
parser.add_argument("--before", type=float, default=5, help="seconds slowed before a meeting")
parser.add_argument("--after", type=float, default=5, help="and after it")
parser.add_argument("--ramp", type=float, default=4, help="seconds of flight the camera takes to fly in or out")
parser.add_argument("--zoom", type=float, default=12, help="the camera's distance from the drone at a meeting (m)")
parser.add_argument("--min-jump", type=float, default=0.25,
                    help="fly in only on meetings that moved the estimate this far (m)")
parser.add_argument("--end", type=float, default=0, help="stop at this flight time (testing)")
args = parser.parse_args()

OUT_W, OUT_H = 1280, 720
VIEW_W, VIEW_H = 860, 720
PANEL_X = VIEW_W
COLOURS = [(255, 196, 40), (90, 220, 120), (255, 90, 200), (120, 170, 255)]
BACKGROUND = np.array([16, 18, 24], np.float32)
TRUNC_GROWS_FROM_M = 1.5
try:
    FONT = ImageFont.truetype("DejaVuSans.ttf", 18)
    SMALL = ImageFont.truetype("DejaVuSans.ttf", 14)
    BIG = ImageFont.truetype("DejaVuSans-Bold.ttf", 24)
except OSError:
    FONT = SMALL = BIG = ImageFont.load_default()


def qrot(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def load_tum(path):
    d = np.loadtxt(path, comments="#")
    return d[:, 0], d[:, 1:4], d[:, 4:8]


runs = sorted(glob.glob(os.path.join(args.dir, "drone*")), key=lambda p: int(p.split("drone")[-1]))
if not runs:
    raise SystemExit(f"no drone1 in {args.dir}")
with open(os.path.join(runs[0], "visloc_calib.json")) as f:
    calib = json.load(f)["value0"]
c0 = calib["T_imu_cam"][0]
T_IMU_CAM = np.eye(4)
T_IMU_CAM[:3, :3] = qrot(c0["qx"], c0["qy"], c0["qz"], c0["qw"])
T_IMU_CAM[:3, 3] = [c0["px"], c0["py"], c0["pz"]]
intr = calib["intrinsics"][0]["intrinsics"]
FX, FY, CX, CY = intr["fx"], intr["fy"], intr["cx"], intr["cy"]
IMG_W, IMG_H = calib["resolution"][0]


def pad_at(run):
    with open(os.path.join(run, "gt.tum")) as f:
        for line in f:
            if line.strip() and not line.startswith("#"):
                return np.array([float(x) for x in line.split()[1:4]])
    raise SystemExit(f"no pose in {run}/gt.tum")


origin = pad_at(runs[0])
drones = []
for r, run in enumerate(runs):
    d = pad_at(run) - origin
    shift = np.array([d[0], -d[2], d[1]])
    tt, pt, qt = load_tum(os.path.join(run, "slam", "trajectory_truth.tum"))
    tc, pc, _ = load_tum(os.path.join(run, "slam", "trajectory_causal.tum"))
    ii = np.searchsorted(tt, tc).clip(0, len(tt) - 1)
    drones.append({"run": run, "tt": tt, "truth": pt + shift, "qt": qt, "tc": tc, "est": pc + shift,
                   "err": np.linalg.norm(pc - pt[ii], axis=1), "shift": shift})


def at(times, values, t):
    return values[np.searchsorted(times, t).clip(0, len(times) - 1)]


def err_at(d, t):
    return float(at(d["tc"], d["err"], t))


def camera_pose(d, t):
    """The true camera pose of drone d at time t."""
    i = np.searchsorted(d["tt"], t).clip(0, len(d["tt"]) - 1)
    T = np.eye(4)
    T[:3, :3] = qrot(*d["qt"][i])
    T[:3, 3] = d["truth"][i]
    return T @ T_IMU_CAM


def image_at(d, t):
    """The preview camera image nearest t, or None."""
    names = d.setdefault("images", sorted(
        (int(os.path.basename(p)[:-4]) for p in glob.glob(os.path.join(d["run"], "preview_rgb/cam0/*.png")))))
    if not names:
        return None
    k = int(np.argmin(np.abs(np.array(names) * 1e-9 - t)))
    return Image.open(os.path.join(d["run"], "preview_rgb/cam0", f"{names[k]}.png")).convert("RGB")


meetings = []
pattern = re.compile(r"drone (\d+): +([\d.]+)s met drone (\d+)'s frame from (\d+)s: (\d+) inliers")
with open(args.log) as f:
    for line in f:
        m = pattern.match(line)
        if m:
            meetings.append({"i": int(m[1]) - 1, "t": float(m[2]), "j": int(m[3]) - 1,
                             "from": int(m[4]), "inliers": int(m[5])})
for m in meetings:
    d = drones[m["i"]]
    m["before"] = err_at(d, m["t"] - 1.0)
    m["after"] = err_at(d, m["t"] + 3.0)
    m["focus"] = m["before"] - m["after"] >= args.min_jump
focus = [m for m in meetings if m["focus"]]
end_t = args.end or max(d["tc"][-1] for d in drones)
print(f"{len(meetings)} meetings, {len(focus)} to fly in on")

# ---- The city: every drone's frames fused at the true camera poses. ----
FLOOR_Z = -args.rest_height
v_, u_ = np.mgrid[0:IMG_H, 0:IMG_W]
RAY_X = (u_ - CX) / FX
RAY_Y = (v_ - CY) / FY

frames = []
for d in drones:
    for path in sorted(glob.glob(os.path.join(d["run"], "preview_depth/cam0/*.png")))[:: args.fuse_every]:
        name = os.path.basename(path)
        t = int(name[:-4]) * 1e-9
        frames.append((path, os.path.join(d["run"], "preview_rgb/cam0", name), camera_pose(d, t)))
if not frames:
    raise SystemExit("no preview_depth frames: run example 165 without deleting them")


def load_depth(path):
    dd = np.asarray(Image.open(path)).astype(np.float32) * 1e-3
    dd[(dd <= 0.05) | (dd > args.max_depth)] = 0.0
    return dd


def cloud(depth, T, step=8):
    dd = depth[::step, ::step]
    ok = dd > 0
    P = np.stack([RAY_X[::step, ::step][ok] * dd[ok], RAY_Y[::step, ::step][ok] * dd[ok], dd[ok]], 1)
    return P @ T[:3, :3].T + T[:3, 3]


lo = np.full(3, np.inf)
hi = np.full(3, -np.inf)
for dpath, _, T in frames[::3]:
    P = cloud(load_depth(dpath), T)
    if len(P):
        lo = np.minimum(lo, P.min(0))
        hi = np.maximum(hi, P.max(0))
lo -= 0.2
hi += 0.2
lo[2] = max(lo[2], FLOOR_Z - args.below)
hi[2] = min(hi[2], FLOOR_Z + args.height)
DIMS = np.ceil((hi - lo) / args.voxel).astype(int)
print(f"{len(frames)} frames into {DIMS} voxels of {args.voxel} m")
tsdf = np.ones(DIMS, np.float32)
weight = np.zeros(DIMS, np.float32)
colour = np.zeros(tuple(DIMS) + (3,), np.float32)


def integrate(rgb, depth, T):
    P = cloud(depth, T, step=4)
    cam = T[:3, 3]
    margin = args.trunc * max(1.0, args.max_depth / TRUNC_GROWS_FROM_M)
    box_lo = np.minimum(P.min(0) if len(P) else cam, cam) - margin
    box_hi = np.maximum(P.max(0) if len(P) else cam, cam) + margin
    i0 = np.clip(np.floor((box_lo - lo) / args.voxel).astype(int), 0, DIMS)
    i1 = np.clip(np.ceil((box_hi - lo) / args.voxel).astype(int) + 1, 0, DIMS)
    if np.any(i1 <= i0):
        return
    ix, iy, iz = np.meshgrid(np.arange(i0[0], i1[0]), np.arange(i0[1], i1[1]),
                             np.arange(i0[2], i1[2]), indexing="ij")
    W = np.stack([ix, iy, iz], -1).reshape(-1, 3)
    X = lo + (W + 0.5) * args.voxel
    C = (X - T[:3, 3]) @ T[:3, :3]
    z = C[:, 2]
    front = z > 0.05
    u = np.full(len(z), -1)
    v = np.full(len(z), -1)
    u[front] = np.round(C[front, 0] / z[front] * FX + CX).astype(int)
    v[front] = np.round(C[front, 1] / z[front] * FY + CY).astype(int)
    ok = front & (u >= 0) & (u < IMG_W) & (v >= 0) & (v < IMG_H)
    W, z, u, v = W[ok], z[ok], u[ok], v[ok]
    dd = depth[v, u]
    sdf = dd - z
    trunc = args.trunc * np.maximum(1.0, dd / TRUNC_GROWS_FROM_M)
    keep = (dd > 0) & (sdf > -trunc)
    W, sdf, u, v = W[keep], np.minimum(1.0, sdf[keep] / trunc[keep]), u[keep], v[keep]
    a, b, c = W[:, 0], W[:, 1], W[:, 2]
    w0 = weight[a, b, c]
    tsdf[a, b, c] = (tsdf[a, b, c] * w0 + sdf) / (w0 + 1.0)
    near = np.abs(sdf) < 1.0
    cw = w0[near]
    colour[a[near], b[near], c[near]] = (
        colour[a[near], b[near], c[near]] * cw[:, None] + rgb[v[near], u[near]]) / (cw[:, None] + 1.0)
    weight[a, b, c] = np.minimum(w0 + 1.0, 64.0)


for k, (dpath, rpath, T) in enumerate(frames):
    integrate(np.asarray(Image.open(rpath).convert("RGB"), np.float32), load_depth(dpath), T)
    if k % 200 == 0:
        print(f"fused {k}/{len(frames)}", flush=True)
TOP = min(DIMS[2], math.ceil((FLOOR_Z + args.cut - lo[2]) / args.voxel))
FIELD = np.where(weight > 0, tsdf, np.float32(1.0))
FIELD[:, :, TOP:] = 1.0
BOX_HI = np.array([hi[0], hi[1], lo[2] + TOP * args.voxel])
LIGHT = np.array([0.4, 0.3, 0.85])
LIGHT /= np.linalg.norm(LIGHT)


def trilinear(field, X):
    g = (X - lo) / args.voxel - 0.5
    i0 = np.floor(g).astype(int)
    f = np.clip((g - i0).astype(np.float32), 0, 1)
    i0 = np.clip(i0, 0, DIMS - 2)
    out = 0
    for dx in (0, 1):
        wx = f[:, 0] if dx else 1 - f[:, 0]
        for dy in (0, 1):
            wy = f[:, 1] if dy else 1 - f[:, 1]
            for dz in (0, 1):
                wz = f[:, 2] if dz else 1 - f[:, 2]
                w = wx * wy * wz
                val = field[i0[:, 0] + dx, i0[:, 1] + dy, i0[:, 2] + dz]
                out = out + (w[:, None] * val if val.ndim == 2 else w * val)
    return out


def raycast(R, eye, focal):
    """KinectFusion's rendering of the field, as in visual_active_slam_tsdf.py."""
    img = np.zeros((VIEW_H, VIEW_W, 3), np.float32)
    img[:] = BACKGROUND
    v, u = np.mgrid[0:VIEW_H, 0:VIEW_W]
    D = np.stack([(u - VIEW_W / 2) / focal, (v - VIEW_H / 2) / focal, np.ones_like(u, float)], -1).reshape(-1, 3)
    D = D @ R
    D /= np.linalg.norm(D, axis=1, keepdims=True)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / D
        t1 = (lo - eye) * inv
        t2 = (BOX_HI - eye) * inv
    tn = np.nanmax(np.minimum(t1, t2), 1)
    tf = np.nanmin(np.maximum(t1, t2), 1)
    rays = np.nonzero(tf > np.maximum(tn, 0))[0]
    t = np.maximum(tn[rays], 0) + 1e-3
    prev_t = t.copy()
    prev_s = np.ones(len(rays), np.float32)
    hit_ray, hit_a, hit_b = [], [], []
    while len(rays):
        X = eye + D[rays] * t[:, None]
        g = np.clip(np.floor((X - lo) / args.voxel).astype(int), 0, DIMS - 1)
        s = FIELD[g[:, 0], g[:, 1], g[:, 2]]
        crossed = (s < 0) & (prev_s > 0)
        if crossed.any():
            hit_ray.append(rays[crossed])
            hit_a.append(prev_t[crossed])
            hit_b.append(t[crossed])
        step = np.maximum(0.8 * s * args.trunc, 0.5 * args.voxel)
        keep = ~crossed & (t + step < tf[rays])
        rays, prev_t, prev_s = rays[keep], t[keep], s[keep]
        t = t[keep] + step[keep]
    depth = np.full(VIEW_H * VIEW_W, np.inf, np.float32)
    if not hit_ray:
        return img, depth.reshape(VIEW_H, VIEW_W)
    rays = np.concatenate(hit_ray)
    a = np.concatenate(hit_a)
    b = np.concatenate(hit_b)
    sa = trilinear(FIELD, eye + D[rays] * a[:, None])
    sb = trilinear(FIELD, eye + D[rays] * b[:, None])
    for _ in range(4):
        with np.errstate(divide="ignore", invalid="ignore"):
            m = np.where(np.abs(sa - sb) > 1e-6, a + (b - a) * sa / (sa - sb), 0.5 * (a + b))
        m = np.clip(m, np.minimum(a, b), np.maximum(a, b))
        sm = trilinear(FIELD, eye + D[rays] * m[:, None])
        pos = sm > 0
        a, sa = np.where(pos, m, a), np.where(pos, sm, sa)
        b, sb = np.where(pos, b, m), np.where(pos, sb, sm)
    X = eye + D[rays] * m[:, None]
    h = 0.5 * args.voxel
    n = np.stack([trilinear(FIELD, X + h * e) - trilinear(FIELD, X - h * e) for e in np.eye(3)], 1)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
    n *= -np.sign((n * D[rays]).sum(1, keepdims=True))
    rgb = trilinear(colour, X)
    shade = 0.32 + 0.53 * np.clip(n @ LIGHT, 0, 1) + 0.15 * np.clip(-(n * D[rays]).sum(1), 0, 1)
    img.reshape(-1, 3)[rays] = np.clip(rgb * shade[:, None], 0, 255)
    # Depth along the view axis, for hiding the overlays behind buildings.
    depth[rays] = (X - eye) @ R[2]
    return img, depth.reshape(VIEW_H, VIEW_W)


# ---- The camera: a slow turn over the city, flying down at each meeting. ----
CENTRE = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, FLOOR_Z + 5.0])
SPAN = max(hi[0] - lo[0], hi[1] - lo[1])
FOCAL = 0.9 * VIEW_H * args.lens
FAR = 0.62 * SPAN * args.lens + 10.0
AZ0 = -math.pi / 2 - 0.5


def look(target, dist, az, el):
    eye = target + dist * np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    return eye, np.stack([right, np.cross(fwd, right), fwd])


def ease(x):
    return 0.5 - 0.5 * math.cos(math.pi * min(1.0, max(0.0, x)))


def view_at(t):
    az = AZ0 + 0.35 * 2 * math.pi * t / end_t
    target, dist, el = CENTRE, FAR, math.radians(55)
    for m in focus:
        a, b = m["t"] - args.before, m["t"] + args.after
        if a - args.ramp <= t <= b + args.ramp:
            w = ease(min((t - (a - args.ramp)) / args.ramp, ((b + args.ramp) - t) / args.ramp))
            d = drones[m["i"]]
            # Follow the drone's truth, smoothed over a second.
            near = at(d["tt"], d["truth"], np.clip(np.linspace(t - 1, t + 1, 9), 0, None)).mean(0)
            target = (1 - w) * CENTRE + w * near
            dist = math.exp((1 - w) * math.log(FAR) + w * math.log(args.zoom))
            el = (1 - w) * math.radians(55) + w * math.radians(38)
            # Turn slowly round the drone while close.
            az += w * 0.25 * (t - m["t"]) / (args.before + args.after)
    eye, R = look(target, dist, az, el)
    return eye, R


def project(R, eye, P):
    C = (np.atleast_2d(P) - eye) @ R.T
    z = C[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.column_stack([C[:, 0] / z * FOCAL + VIEW_W / 2, C[:, 1] / z * FOCAL + VIEW_H / 2]), z


def visible(q, z, depth):
    """Whether each projected point is in front of the city (a little slack)."""
    x, y = np.round(q[:, 0]).astype(int), np.round(q[:, 1]).astype(int)
    inside = (z > 0.2) & (x >= 0) & (x < VIEW_W) & (y >= 0) & (y < VIEW_H)
    ok = inside.copy()
    ok[inside] = z[inside] <= depth[y[inside], x[inside]] + 1.5
    return ok


def polyline(draw, R, eye, depth, P, fill, width):
    q, z = project(R, eye, P)
    ok = visible(q, z, depth)
    run = []
    for p, good in zip(q, ok):
        if good:
            run.append(tuple(p))
        elif run:
            if len(run) > 1:
                draw.line(run, fill=fill, width=width)
            run = []
    if len(run) > 1:
        draw.line(run, fill=fill, width=width)


def frustum(draw, R, eye, T, fill, far=4.0):
    o = T[:3, 3]
    corners = [T[:3, :3] @ np.array([(cu - CX) / FX * far, (cv - CY) / FY * far, far]) + o
               for cu, cv in ((0, 0), (IMG_W, 0), (IMG_W, IMG_H), (0, IMG_H))]
    q, z = project(R, eye, np.array([o] + corners))
    if (z <= 0.2).any():
        return
    q = [tuple(p) for p in q]
    for k in range(4):
        draw.line([q[0], q[1 + k]], fill=fill, width=2)
        draw.line([q[1 + k], q[1 + (k + 1) % 4]], fill=fill, width=2)


def render_view(t):
    eye, R = view_at(t)
    img, depth = raycast(R, eye, FOCAL)
    out = Image.fromarray(img.astype(np.uint8))
    draw = ImageDraw.Draw(out)
    close = np.linalg.norm(eye - CENTRE) < 0.5 * FAR
    for i, d in enumerate(drones):
        c = COLOURS[i % 4]
        st = d["tt"] <= t
        if st.sum() >= 2:
            P = d["truth"][st][:: max(1, st.sum() // 1500)]
            polyline(draw, R, eye, depth, P, tuple(v // 3 + 30 for v in c), 2)
        se = d["tc"] <= t
        if se.sum() >= 2:
            if close:
                P = d["est"][se & (d["tc"] >= t - 8)]
                q, z = project(R, eye, P)
                for p in q[visible(q, z, depth)]:
                    draw.ellipse((p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2), fill=c)
            else:
                P = d["est"][se][:: max(1, se.sum() // 1500)]
                polyline(draw, R, eye, depth, P, c, 2)
        if d["tc"][0] <= t <= d["tc"][-1]:
            e = at(d["tc"], d["est"], t)
            g = at(d["tt"], d["truth"], t)
            q, z = project(R, eye, np.array([e, g]))
            if (z > 0.2).all():
                (ex, ey), (gx, gy) = q
                draw.line((ex, ey, gx, gy), fill=(255, 70, 60), width=3)
                draw.ellipse((gx - 6, gy - 6, gx + 6, gy + 6), outline=(240, 240, 240), width=2)
                draw.ellipse((ex - 7, ey - 7, ex + 7, ey + 7), fill=c, outline=(0, 0, 0))
                draw.text((ex + 10, ey - 24), f"{i + 1}", font=FONT, fill=c)
    for m in meetings:
        age = t - m["t"]
        if not 0 <= age <= args.after + 1.0:
            continue
        d, o = drones[m["i"]], drones[m["j"]]
        c, co = COLOURS[m["i"] % 4], COLOURS[m["j"] % 4]
        # Where the other drone took the frame that was matched.
        Tk = camera_pose(o, m["from"])
        frustum(draw, R, eye, Tk, co, far=6.0 if close else 12.0)
        g = at(d["tt"], d["truth"], t)
        q, z = project(R, eye, np.array([g, Tk[:3, 3]]))
        if (z > 0.2).all():
            fade = max(0.0, 1 - age / (args.after + 1.0))
            draw.line([tuple(q[0]), tuple(q[1])], fill=tuple(int(80 + 175 * fade) for _ in range(3)), width=2)
            draw.text((q[1][0] + 8, q[1][1] + 6), f"drone {m['j'] + 1}'s frame from {m['from']} s",
                      font=SMALL, fill=co)
        if m["focus"] and close and age <= args.after:
            i0 = np.searchsorted(d["tc"], m["t"] - 0.3).clip(0, len(d["tc"]) - 1)
            i1 = np.searchsorted(d["tc"], m["t"] + 1.0).clip(0, len(d["tc"]) - 1)
            g0 = at(d["tt"], d["truth"], d["tc"][i0])
            g1 = at(d["tt"], d["truth"], d["tc"][i1])
            # The jump, on the truth's own motion over that second.
            q, z = project(R, eye, np.array([d["est"][i0] + (g - g0), d["est"][i1] - (g1 - g0) + (g - g0)]))
            if (z > 0.2).all():
                (ax, ay), (bx, by) = q
                draw.ellipse((ax - 10, ay - 10, ax + 10, ay + 10), outline=c, width=3)
                draw.line((ax, ay, bx, by), fill=(255, 255, 255), width=3)
                ang = math.atan2(by - ay, bx - ax)
                for s in (2.6, -2.6):
                    draw.line((bx, by, bx + 14 * math.cos(ang + s), by + 14 * math.sin(ang + s)),
                              fill=(255, 255, 255), width=3)
                draw.text((ax + 14, ay + 8), f"before: {m['before']:.2f} m off", font=FONT, fill=c)
    draw.text((14, 12), "true path (faint)   estimate (bright)   error (red)", font=SMALL, fill=(190, 196, 210))
    draw.text((14, VIEW_H - 26), "city: every drone's RGB-D frames fused into a TSDF at the true poses (backdrop)",
              font=SMALL, fill=(150, 156, 170))
    return out


def panel(img, t):
    draw = ImageDraw.Draw(img)
    x0 = PANEL_X + 24
    draw.line((PANEL_X, 0, PANEL_X, OUT_H), fill=(50, 54, 62), width=2)
    draw.text((x0, 18), "Drones correcting each other", font=BIG, fill=(235, 235, 240))
    draw.text((x0, 52), "visloc-rs VIO + pose graph; a meeting matches", font=SMALL, fill=(170, 175, 185))
    draw.text((x0, 70), "one drone's camera to a frame another kept", font=SMALL, fill=(170, 175, 185))
    px, py, pw, ph = x0 + 34, 118, OUT_W - x0 - 50, 170
    ymax = max(1.0, max(float(d["err"].max()) for d in drones) * 1.05)
    draw.rectangle((px, py, px + pw, py + ph), outline=(70, 75, 85))
    for val in np.arange(0, ymax + 1e-9, 0.5):
        y = py + ph - val / ymax * ph
        draw.line((px, y, px + pw, y), fill=(40, 44, 52))
        draw.text((px - 32, y - 8), f"{val:.1f}", font=SMALL, fill=(150, 150, 160))
    for val in range(0, int(end_t) + 1, 60):
        draw.text((px + val / end_t * pw - 10, py + ph + 4), f"{val}", font=SMALL, fill=(150, 150, 160))
    draw.text((px - 32, py - 26), "estimate error (m)    \u25bc meeting", font=SMALL, fill=(150, 150, 160))
    for m in meetings:
        if m["t"] <= t:
            x = px + m["t"] / end_t * pw
            draw.line((x, py, x, py + ph), fill=(110, 110, 130))
            draw.polygon([(x - 6, py - 10), (x + 6, py - 10), (x, py - 1)], fill=COLOURS[m["i"] % 4])
    for i, d in enumerate(drones):
        sel = d["tc"] <= t
        if sel.sum() >= 2:
            xs = px + d["tc"][sel] / end_t * pw
            ys = py + ph - np.minimum(d["err"][sel], ymax) / ymax * ph
            step = max(1, len(xs) // 500)
            draw.line(list(zip(xs[::step], ys[::step])), fill=COLOURS[i % 4], width=2)
    x = px + min(t, end_t) / end_t * pw
    draw.line((x, py, x, py + ph), fill=(230, 230, 235))
    y = py + ph + 30
    for i, d in enumerate(drones):
        e = err_at(d, t) if t <= d["tc"][-1] else None
        met = sum(1 for m in meetings if m["t"] <= t and i in (m["i"], m["j"]))
        draw.rectangle((x0, y + 4, x0 + 14, y + 18), fill=COLOURS[i % 4])
        text = f"drone {i + 1}   error {e:.2f} m" if e is not None else f"drone {i + 1}   landed"
        draw.text((x0 + 24, y), text + f"   meetings {met}", font=FONT, fill=(225, 225, 230))
        y += 28
    recent = None
    for m in meetings:
        if 0 <= t - m["t"] < 12:
            recent = m
    if recent is not None:
        m = recent
        y += 10
        draw.text((x0, y), f"{m['t']:.1f} s: drone {m['i'] + 1} matched drone {m['j'] + 1}'s",
                  font=FONT, fill=(255, 255, 255))
        draw.text((x0, y + 24), f"frame from {m['from']} s ({m['inliers']} inliers)", font=FONT,
                  fill=(255, 255, 255))
        draw.text((x0, y + 48), f"its error {m['before']:.2f} m -> {m['after']:.2f} m", font=FONT,
                  fill=(255, 120, 110))
        y += 80
        tw = (OUT_W - x0 - 30) // 2
        th = tw * IMG_H // IMG_W
        for k, (dd, tt, label) in enumerate(((drones[m["i"]], m["t"], f"drone {m['i'] + 1} now"),
                                            (drones[m["j"]], m["from"], f"drone {m['j'] + 1} at {m['from']} s"))):
            im = image_at(dd, tt)
            if im is not None:
                img.paste(im.resize((tw, th)), (x0 + k * (tw + 8), y + 20))
                draw.rectangle((x0 + k * (tw + 8), y + 20, x0 + k * (tw + 8) + tw, y + 20 + th),
                               outline=COLOURS[(m["i"] if k == 0 else m["j"]) % 4], width=2)
            draw.text((x0 + k * (tw + 8), y), label, font=SMALL, fill=(200, 200, 210))
    draw.text((x0, OUT_H - 30), f"t = {t:5.1f} s", font=FONT, fill=(200, 200, 210))


def frame(t):
    img = Image.new("RGB", (OUT_W, OUT_H), (10, 11, 15))
    img.paste(render_view(t), (0, 0))
    panel(img, t)
    return img


times = []
t = 0.0
while t <= end_t:
    times.append(t)
    near = any(m["t"] - args.before - args.ramp <= t <= m["t"] + args.after + args.ramp for m in focus)
    t += (args.slow if near else args.speed) / args.fps
print(f"{len(times)} frames to draw")

with tempfile.TemporaryDirectory() as tmp:
    for n, t in enumerate(times):
        frame(t).save(os.path.join(tmp, f"{n:05d}.png"))
        if n % 50 == 0:
            print(f"frame {n}/{len(times)} at {t:.1f} s", flush=True)
    last = frame(end_t)
    for n in range(len(times), len(times) + int(2 * args.fps)):
        last.save(os.path.join(tmp, f"{n:05d}.png"))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps),
                    "-i", os.path.join(tmp, "%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                    "-crf", "23", "-movflags", "+faststart", args.out], check=True)
still = max(focus or meetings or [{"t": end_t}], key=lambda m: m.get("before", 0) - m.get("after", 0))
frame(min(end_t, still["t"] + 1.5)).save(os.path.splitext(args.out)[0] + ".png")
print(f"wrote {args.out} ({len(times)} frames, {len(meetings)} meetings, {len(focus)} flown in on)")
