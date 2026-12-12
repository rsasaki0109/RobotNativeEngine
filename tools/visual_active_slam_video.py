#!/usr/bin/env python3
"""MP4 of visual active SLAM: the camera with visloc-rs's tracked map points, and the map in 3D.

Same inputs as visual_active_slam_gif.py (example 113 export with previews,
visloc-rs online SLAM run and saved map, example 164 --dump of the same run),
drawn the way a visual SLAM system is usually shown:

- left, the robot's camera with the map points visloc-rs is tracking: the
  landmarks observed by a keyframe within TRACK_S of the frame, projected
  with the SLAM pose of the frame (the map's own convention, checked against
  the keyframes' observations: about half a pixel);
- right, a 3D view: the landmarks so far, coloured by height (the newest
  brighter), the SLAM trajectory and the camera's frustum, over the floor the
  camera has seen, its frontiers (orange), and the goal (pink) and path the
  explorer chose.

The map frame goes into the RNE world by the rigid fit of the SLAM trajectory
to the export's ground truth. Frames follow the example 113 camera (every
--every-th frame); each is matched to the example 164 dump step of the
nearest pose along the run.

Usage:
  visual_active_slam_video.py EXPORT_DIR SLAM_DIR MAP_DIR DUMP_DIR OUT.mp4
      [--every 4] [--fps 30] [--place apartment]
"""

import argparse
import csv
import glob
import json
import math
import os
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

TRACK_S = 0.6
NEW_S = 1.5
W, H = 640, 480

parser = argparse.ArgumentParser()
for name in ("export", "slam", "map", "dump", "out"):
    parser.add_argument(name)
parser.add_argument("--every", type=int, default=4)
parser.add_argument("--fps", type=float, default=30)
parser.add_argument("--place", default="apartment")
args = parser.parse_args()
EXP, SLAM, MAP, DUMP = args.export, args.slam, args.map, args.dump


def qrot(qw, qx, qy, qz):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


# SLAM poses of the IMU (map frame), by timestamp (ns).
slam = {}
for line in open(f"{SLAM}/trajectory_online.tum"):
    if line.startswith("#") or not line.strip():
        continue
    v = [float(x) for x in line.split()]
    slam[round(v[0] * 1e9)] = (qrot(v[7], v[4], v[5], v[6]), np.array(v[1:4]))
gt = {}
for line in open(f"{EXP}/gt.tum"):
    if line.startswith("#") or not line.strip():
        continue
    v = [float(x) for x in line.split()]
    gt[int(v[0])] = v[1:]

# Map frame -> RNE world.
keys = sorted(set(slam) & set(gt))
A = np.array([slam[k][1] for k in keys])
B = np.array([gt[k][:3] for k in keys])
ma, mb = A.mean(0), B.mean(0)
U, _, Vt = np.linalg.svd((B - mb).T @ (A - ma))
D = np.eye(3)
D[2, 2] = np.sign(np.linalg.det(U @ Vt))
R_wm = U @ D @ Vt
to_world = lambda P: (R_wm @ (np.atleast_2d(P) - ma).T).T + mb

calib = json.load(open(f"{EXP}/visloc_calib.json"))["value0"]
c0 = calib["T_imu_cam"][0]
R_ic = qrot(c0["qw"], c0["qx"], c0["qy"], c0["qz"])
t_ic = np.array([c0["px"], c0["py"], c0["pz"]])
FX = calib["intrinsics"][0]["intrinsics"]["fx"]
CX, CY = calib["intrinsics"][0]["intrinsics"]["cx"], calib["intrinsics"][0]["intrinsics"]["cy"]

# Landmarks (map frame) and the times of the keyframes that observed them.
image_t = {int(r["image_id"]): int(r["timestamp_ns"]) for r in csv.DictReader(open(f"{MAP}/images.csv"))}
pts, seen_at = [], []
for line in open(f"{MAP}/sparse/points3D.txt"):
    if line.startswith("#") or not line.strip():
        continue
    v = line.split()
    pts.append([float(v[1]), float(v[2]), float(v[3])])
    seen_at.append(np.array(sorted({image_t[int(i)] for i in v[8::2] if int(i) in image_t})))
pts = np.array(pts)
first = np.array([s[0] if len(s) else 10**18 for s in seen_at])
pts_w = to_world(pts)
kf_times = np.array(sorted({t for s in seen_at for t in s}))
obs_t = np.concatenate([s for s in seen_at if len(s)])
obs_id = np.concatenate([np.full(len(s), i) for i, s in enumerate(seen_at) if len(s)])

# Example 164's run.
meta = json.load(open(f"{DUMP}/meta.json"))
GW, GH, RES = meta["width"], meta["height"], meta["resolution"]
OX, OY = meta["origin"][0], meta["origin"][1]
SX, SZ = meta["start"][0], meta["start"][1]
steps = [json.loads(l) for l in open(f"{DUMP}/steps.jsonl")]
ii, jj = np.meshgrid(np.arange(GW), np.arange(GH))
cell_x = SX + OX + (ii + 0.5) * RES
cell_z = SZ + OY + (jj + 0.5) * RES

cams = sorted(glob.glob(f"{EXP}/preview_rgb/cam0/*.png"), key=lambda p: int(os.path.basename(p)[:-4]))
cam_t = [int(os.path.basename(p)[:-4]) for p in cams]
slam_t = np.array(sorted(slam))
gt_t = np.array(sorted(gt))


def nearest(sorted_ts, t):
    i = int(np.searchsorted(sorted_ts, t))
    cands = [j for j in (i - 1, i) if 0 <= j < len(sorted_ts)]
    return sorted_ts[min(cands, key=lambda j: abs(sorted_ts[j] - t))]


def yaw113(q):
    return -2 * math.atan2(q[4], q[6])


try:
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 18)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 14)
except OSError:
    font = small = ImageFont.load_default()


# --- 3D view ---------------------------------------------------------------
lo_x, hi_x = np.percentile(pts_w[:, 0], [2, 98])
lo_z, hi_z = np.percentile(pts_w[:, 2], [2, 98])
CENTRE = np.array([(lo_x + hi_x) / 2, 0.3, (lo_z + hi_z) / 2])
SPAN = max(hi_x - lo_x, hi_z - lo_z)
F3 = 520.0


def view(azimuth):
    """World -> view rotation and eye, orbiting CENTRE."""
    dist, height = 0.8 * SPAN, 0.65 * SPAN
    eye = CENTRE + np.array([dist * math.cos(azimuth), height, dist * math.sin(azimuth)])
    fwd = CENTRE - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 1, 0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    return np.array([right, -up, fwd]), eye


def project(R, eye, P):
    c = (np.atleast_2d(P) - eye) @ R.T
    z = c[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = F3 * c[:, 0] / z + W / 2
        v = F3 * c[:, 1] / z + H / 2 + 20
    return u, v, z


def splat(img, u, v, z, colours, size):
    order = np.argsort(-z)
    u, v, colours = u[order], v[order], colours[order]
    for dy in range(size):
        for dx in range(size):
            x = (u + dx - size // 2).astype(int)
            y = (v + dy - size // 2).astype(int)
            ok = (x >= 0) & (x < W) & (y >= 0) & (y < H)
            img[y[ok], x[ok]] = colours[ok]


def turbo(t):
    t = np.clip(t, 0, 1)[:, None]
    stops = np.array([[48, 18, 59], [70, 130, 245], [27, 220, 170], [160, 250, 60], [250, 185, 40], [220, 50, 20]], float)
    x = t * (len(stops) - 1)
    i = np.minimum(x.astype(int), len(stops) - 2)
    f = x - i
    return (stops[i[:, 0]] * (1 - f) + stops[i[:, 0] + 1] * f).astype(np.uint8)


heights = turbo((pts_w[:, 1] + 0.1) / 2.6)


def panel_3d(t_ns, step, cam_pose, traj, azimuth):
    R, eye = view(azimuth)
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = np.linspace([10, 11, 16], [24, 26, 36], H)[:, None, :].astype(np.uint8)
    cells = np.fromfile(f"{DUMP}/grid_{step['grid']}.bin", dtype=np.uint8).reshape(GH, GW)
    for value, colour, size in ((1, (52, 60, 80), 3), (2, (150, 156, 170), 2)):
        sel = cells == value
        P = np.stack([cell_x[sel], np.zeros(sel.sum()), cell_z[sel]], 1)
        u, v, z = project(R, eye, P)
        splat(img, u, v, z, np.tile(np.array(colour, np.uint8), (len(z), 1)), size)
    frontier = np.array([[SX + OX + (cx + 0.5) * RES, 0.0, SZ + OY + (cy + 0.5) * RES] for cx, cy in step["frontiers"]]).reshape(-1, 3)
    if len(frontier):
        u, v, z = project(R, eye, frontier)
        splat(img, u, v, z, np.tile(np.array((255, 150, 30), np.uint8), (len(z), 1)), 3)
    seen = first <= t_ns
    new = seen & (first > t_ns - NEW_S * 1e9)
    u, v, z = project(R, eye, pts_w[seen & ~new])
    splat(img, u, v, z, heights[seen & ~new], 2)
    u, v, z = project(R, eye, pts_w[new])
    splat(img, u, v, z, np.minimum(255, heights[new].astype(int) + 90).astype(np.uint8), 3)
    pil = Image.fromarray(img)
    d = ImageDraw.Draw(pil, "RGBA")
    if step["path"]:
        path = np.array([[SX + p[0], 0.02, SZ + p[1]] for p in step["path"]])
        u, v, _ = project(R, eye, path)
        d.line(list(zip(u, v)), fill=(255, 225, 60, 230), width=2)
    if step["goal"]:
        g = np.array([[SX + step["goal"][0] + 0.25 * math.cos(a), 0.02, SZ + step["goal"][1] + 0.25 * math.sin(a)] for a in np.linspace(0, math.tau, 24)])
        u, v, _ = project(R, eye, g)
        d.line(list(zip(u, v)), fill=(255, 40, 200, 255), width=3)
    if len(traj) > 1:
        u, v, _ = project(R, eye, np.array(traj))
        d.line(list(zip(u, v)), fill=(80, 230, 255, 255), width=2)
    # The camera's frustum (0.9 m deep).
    Rwc, pwc = cam_pose
    corners = [pwc + Rwc @ (np.array([(x - CX) / FX, (y - CY) / FX, 1.0]) * 0.9) for x, y in ((0, 0), (640, 0), (640, 480), (0, 480))]
    u, v, _ = project(R, eye, np.array([pwc] + corners))
    apex = (u[0], v[0])
    quad = list(zip(u[1:], v[1:]))
    d.polygon(quad, fill=(255, 255, 255, 50), outline=(255, 255, 255, 255))
    for q in quad:
        d.line([apex, q], fill=(255, 255, 255, 255), width=2)
    return pil, int(seen.sum()), int((kf_times <= t_ns).sum())


# --- frames ----------------------------------------------------------------
frames_dir = tempfile.mkdtemp()
traj = []
k = 0
n_out = 0
# Up to where the robot stops for good (the export can run on after the route).
gt_xz = np.array([[gt[t][0], gt[t][2]] for t in gt_t])
moving = np.nonzero(np.linalg.norm(np.diff(gt_xz, axis=0), axis=1) > 1e-4)[0]
end_t = gt_t[moving[-1] + 1] + 1_000_000_000 if len(moving) else gt_t[-1]
indices = [i for i in range(0, len(cams), args.every) if cam_t[i] <= end_t]
hold = round(2.5 * args.fps)
for n, ci in enumerate(indices + [indices[-1]] * hold):
    done = n >= len(indices)
    t = cam_t[ci]
    ts = nearest(slam_t, t)
    Rwi, pwi = slam[ts]
    Rwc_m, pwc_m = Rwi @ R_ic, pwi + Rwi @ t_ic
    cam_world = (R_wm @ Rwc_m, to_world(pwc_m)[0])
    if not done:
        traj.append(cam_world[1])
    g = gt[nearest(gt_t, t)]
    x, z, yaw = g[0], g[2], yaw113(g)
    best, best_cost = k, 1e9
    for j in range(k, min(k + 60, len(steps))):
        sx, sz, syaw = steps[j]["truth"]
        c = math.hypot(sx - x, sz - z) + 0.3 * abs((syaw - yaw + math.pi) % math.tau - math.pi)
        if c < best_cost:
            best, best_cost = j, c
    k = best
    step = dict(steps[-1] if done else steps[k])
    if done:
        step["goal"], step["path"] = None, []

    # Camera with tracked map points.
    cam = Image.open(cams[ci]).convert("RGB")
    tracked = np.zeros(len(pts), bool)
    tracked[obs_id[np.abs(obs_t - t) < TRACK_S * 1e9]] = True
    tracked &= first <= t
    Rcw = Rwc_m.T
    c = (pts[tracked] - pwc_m) @ Rcw.T
    front = c[:, 2] > 0.1
    u = FX * c[front, 0] / c[front, 2] + CX
    v = FX * c[front, 1] / c[front, 2] + CY
    inside = (u >= 0) & (u < 640) & (v >= 0) & (v < 480)
    dc = ImageDraw.Draw(cam)
    for a, b in zip(u[inside], v[inside]):
        dc.rectangle([a - 4, b - 4, a + 4, b + 4], outline=(60, 255, 90), width=2)
    n_tracked = int(inside.sum())

    azimuth = math.radians(-20) + 0.35 * math.sin(n / max(1, len(indices)) * math.pi)
    right, n_landmarks, n_keyframes = panel_3d(t if not done else 10**18, step, cam_world, traj, azimuth)

    canvas = Image.new("RGB", (2 * W, H), (10, 11, 16))
    canvas.paste(cam, (0, 0))
    canvas.paste(right, (W, 0))
    dd = ImageDraw.Draw(canvas, "RGBA")
    dd.rectangle([0, 0, W, 54], fill=(0, 0, 0, 120))
    dd.text((12, 6), "robot camera  +  visloc-rs tracking", font=font, fill=(255, 255, 255))
    dd.text((12, 30), f"{n_tracked} map points tracked", font=small, fill=(110, 255, 140))
    dd.text((12, H - 24), f"t = {t / 1e9:5.1f} s", font=small, fill=(230, 230, 230))
    dd.text((W + 12, 6), "visual SLAM map, explored actively", font=font, fill=(255, 255, 255))
    dd.text((W + 12, 30), f"{n_landmarks} landmarks, {n_keyframes} keyframes  |  {100 * step['coverage']:.0f} % of the {args.place} seen", font=small, fill=(200, 230, 240))
    state = "DONE: nothing left to see" if done else ("looking around" if step["looking"] else "driving to the next frontier")
    dd.text((W + 12, H - 46), state, font=font, fill=(120, 255, 140) if done else (255, 200, 90))
    dd.text((W + 12, H - 22), "orange: frontier  pink: goal  cyan: SLAM trajectory", font=small, fill=(180, 180, 180))
    canvas.save(f"{frames_dir}/{n_out:05d}.png")
    n_out += 1
    if n_out == round(0.6 * len(indices)):
        canvas.save(args.out[:-4] + ".png")

subprocess.run(
    ["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{args.fps:g}", "-i", f"{frames_dir}/%05d.png",
     "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-preset", "slow", "-movflags", "+faststart", args.out],
    check=True,
)
for f in glob.glob(f"{frames_dir}/*.png"):
    os.remove(f)
os.rmdir(frames_dir)
print("frames", n_out, os.path.getsize(args.out))
