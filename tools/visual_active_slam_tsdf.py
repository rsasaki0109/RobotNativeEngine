#!/usr/bin/env python3
"""MP4 of a dense 3D reconstruction from the robot's RGB-D camera on visual SLAM.

Input is an example 164 `--visloc` run directory (`preview_rgb/cam0` and
`preview_depth/cam0` every third frame, `visloc_calib.json`, the visloc-rs
output in `slam/`). Each depth image is fused, with its colour, into a
truncated signed distance field (TSDF; Curless and Levoy) at the camera pose
visloc-rs gave for that frame: `slam/trajectory_causal.tum` by default, the
pose the robot steered on, or any other trajectory file with `--poses`. No
ground truth is used.

The truncation grows with depth beyond 1.5 m: a floor seen at a grazing
angle far away is otherwise a band thinner than a voxel and breaks into
stripes.

The video shows, left, the camera image and its depth; right, the
reconstruction so far, the estimated trajectory and the camera, from an
orbiting view with everything above `--cut` metres over the floor cut away
so the rooms can be seen from above. It ends with a full turn around the
result. The reconstruction is ray cast (KinectFusion's rendering: each
pixel's ray marches through the field to its first + to - crossing, shaded
by the field's gradient), or drawn as the zero-crossing voxels with
`--surface points`. With `--nbv-at T` (example 164 `--nbv3d`'s "floor
explored at T s") the trajectory after T, the 3D next-best views, is pink.

Usage:
  visual_active_slam_tsdf.py RUN_DIR OUT.mp4 [--poses slam/trajectory_causal.tum]
      [--voxel 0.04] [--trunc 0.12] [--cut 1.9] [--fps 20] [--orbit 6]
      [--surface raycast|points] [--render-every 1] [--nbv-at T]
      [--aerial [--rest-height 0.12]] [--height 3.2] [--below 0.3]

With `--also RUN_DIR ...` (example 165 `--drones N`: `DIR/drone2`, ...) the
other drones' frames are fused into the same volume, each at its pose moved
by where its pad is from the first drone's (from `gt.tum`; every drone takes
off facing the same way), each drone's path in its own colour and its
camera on the left.

Example 165 over a city block (`--city`):
  visual_active_slam_tsdf.py RUN_DIR OUT.mp4 --aerial --rest-height 0.3 --voxel 0.4 \
      --trunc 1.0 --max-depth 35 --cut 60 --height 50 --below 15 --lens 2 --render-every 4
"""

import argparse
import glob
import json
import math
import os
import subprocess
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

parser = argparse.ArgumentParser()
parser.add_argument("run")
parser.add_argument("out")
parser.add_argument("--poses", default="slam/trajectory_causal.tum")
parser.add_argument("--voxel", type=float, default=0.04)
parser.add_argument("--trunc", type=float, default=0.12)
parser.add_argument("--max-depth", type=float, default=4.0)
parser.add_argument("--cut", type=float, default=1.9)
parser.add_argument("--also", nargs="+", default=[],
                    help="more example 165 run directories (the other drones of --drones N)")
parser.add_argument("--aerial", action="store_true",
                    help="an example 165 run: the trajectory is drawn where the drone flew, "
                         "and the floor is its pad's (--poses slam/trajectory_truth.tum without --visloc)")
parser.add_argument("--rest-height", type=float, default=0.12,
                    help="--aerial: the drone's body height above its pad at rest (example 165 --city: 0.3)")
parser.add_argument("--height", type=float, default=3.2,
                    help="the volume's top above the floor (m)")
parser.add_argument("--below", type=float, default=0.3,
                    help="how far below the floor the volume reaches (m; a city's ground slopes)")
parser.add_argument("--lens", type=float, default=1.0,
                    help="the orbiting view's focal length, times the default (longer: less "
                         "perspective, for tall buildings)")
parser.add_argument("--fps", type=float, default=20)
parser.add_argument("--surface", choices=("raycast", "points"), default="raycast")
parser.add_argument("--orbit", type=float, default=6.0, help="seconds of the final turn")
parser.add_argument("--frames", type=int, default=0, help="only the first N frames (testing)")
parser.add_argument("--render-every", type=int, default=1,
                    help="fuse every frame, draw every Nth (long runs)")
parser.add_argument("--nbv-at", type=float, default=None,
                    help="time (s) the floor plan was explored and 3D next-best views began (164 --nbv3d)")
args = parser.parse_args()

OUT_W, OUT_H = 1280, 720
SIDE_W, SIDE_H = 400, 300
VIEW_W, VIEW_H = OUT_W - SIDE_W, OUT_H
BASE_HEIGHT_M = 0.25
TRUNC_GROWS_FROM_M = 1.5


def qrot(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def se3(p):
    T = np.eye(4)
    T[:3, :3] = qrot(p["qx"], p["qy"], p["qz"], p["qw"])
    T[:3, 3] = [p["px"], p["py"], p["pz"]]
    return T


with open(os.path.join(args.run, "visloc_calib.json")) as f:
    calib = json.load(f)["value0"]
T_IMU_CAM = se3(calib["T_imu_cam"][0])
intr = calib["intrinsics"][0]["intrinsics"]
FX, FY, CX, CY = intr["fx"], intr["fy"], intr["cx"], intr["cy"]
IMG_W, IMG_H = calib["resolution"][0]

RUNS = [args.run] + args.also
PATH_COLOURS = [(255, 196, 40), (90, 220, 120), (255, 90, 200), (120, 170, 255)]


def pad_at(run):
    """The drone's first true position (RNE world: x forward, y up, z right)."""
    with open(os.path.join(run, "gt.tum")) as f:
        for line in f:
            if line.strip() and not line.startswith("#"):
                return np.array([float(x) for x in line.split()[1:4]])
    raise SystemExit(f"no pose in {run}/gt.tum")


def load_frames(run, offset):
    traj = []
    with open(os.path.join(run, args.poses)) as f:
        lines = f.readlines()
    for line in lines:
        if line.startswith("#") or not line.strip():
            continue
        v = [float(x) for x in line.split()]
        T = np.eye(4)
        T[:3, :3] = qrot(*v[4:8])
        T[:3, 3] = v[1:4]
        traj.append((v[0], T))
    traj_t = np.array([t for t, _ in traj])
    out = []
    for path in sorted(glob.glob(os.path.join(run, "preview_depth/cam0/*.png")),
                       key=lambda p: int(os.path.basename(p)[:-4])):
        name = os.path.basename(path)
        t = int(name[:-4]) * 1e-9
        i = int(np.argmin(np.abs(traj_t - t)))
        if abs(traj_t[i] - t) > 0.03:
            continue
        out.append((t, os.path.join(run, "preview_rgb/cam0", name), path, offset @ traj[i][1] @ T_IMU_CAM))
    return out


# Each drone's VIO world starts at its body on its pad (x forward, y left,
# z up); the pads all face the same way, so the others' worlds are the
# first's moved by the pads' offset.
frames = []
origin = pad_at(args.run)
for r, run in enumerate(RUNS):
    d = pad_at(run) - origin
    offset = np.eye(4)
    offset[:3, 3] = [d[0], -d[2], d[1]]
    frames += [f + (r,) for f in load_frames(run, offset)]
frames.sort(key=lambda f: (f[0], f[4]))
if args.frames:
    frames = frames[: args.frames]
if not frames:
    raise SystemExit("no frame has both a depth image and a pose")
print(f"{len(frames)} frames")

# The floor: below a ground robot's camera (example 164's rig), or below the
# drone's take-off point (example 165's resting body height, 0.12 m; the VIO
# world's origin is the body at the first frame).
if args.aerial:
    FLOOR_Z = -args.rest_height
else:
    FLOOR_Z = float(np.median([T[2, 3] for _, _, _, T, _ in frames])) - 0.35 - BASE_HEIGHT_M

v, u = np.mgrid[0:IMG_H, 0:IMG_W]
RAY_X = (u - CX) / FX
RAY_Y = (v - CY) / FY


def load_depth(path):
    d = np.asarray(Image.open(path)).astype(np.float32) * 1e-3
    d[(d <= 0.05) | (d > args.max_depth)] = 0.0
    return d


def cloud(depth, T, step=8):
    d = depth[::step, ::step]
    ok = d > 0
    P = np.stack([RAY_X[::step, ::step][ok] * d[ok], RAY_Y[::step, ::step][ok] * d[ok], d[ok]], 1)
    return P @ T[:3, :3].T + T[:3, 3]


# The volume: the extent of every frame's points, with a margin.
lo = np.full(3, np.inf)
hi = np.full(3, -np.inf)
for _, _, dpath, T, _ in frames[::3]:
    P = cloud(load_depth(dpath), T)
    if len(P):
        lo = np.minimum(lo, P.min(0))
        hi = np.maximum(hi, P.max(0))
lo -= 0.2
hi += 0.2
lo[2] = max(lo[2], FLOOR_Z - args.below)
hi[2] = min(hi[2], FLOOR_Z + args.height)
DIMS = np.ceil((hi - lo) / args.voxel).astype(int)
print(f"volume {DIMS} voxels of {args.voxel} m from {lo.round(2)} to {hi.round(2)}")

tsdf = np.ones(DIMS, np.float32)
weight = np.zeros(DIMS, np.float32)
colour = np.zeros(tuple(DIMS) + (3,), np.float32)


def integrate(rgb, depth, T):
    """Fuses one RGB-D frame: every voxel in the frustum's bounding box."""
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
    R, t = T[:3, :3], T[:3, 3]
    C = (X - t) @ R
    z = C[:, 2]
    front = z > 0.05
    u = np.full(len(z), -1)
    v = np.full(len(z), -1)
    u[front] = np.round(C[front, 0] / z[front] * FX + CX).astype(int)
    v[front] = np.round(C[front, 1] / z[front] * FY + CY).astype(int)
    ok = front & (u >= 0) & (u < IMG_W) & (v >= 0) & (v < IMG_H)
    W, z, u, v = W[ok], z[ok], u[ok], v[ok]
    d = depth[v, u]
    sdf = d - z
    # The truncation grows with depth: a floor seen at a grazing angle far
    # away is otherwise a band thinner than a voxel, and breaks into stripes.
    trunc = args.trunc * np.maximum(1.0, d / TRUNC_GROWS_FROM_M)
    keep = (d > 0) & (sdf > -trunc)
    W, sdf, u, v = W[keep], np.minimum(1.0, sdf[keep] / trunc[keep]), u[keep], v[keep]
    a, b, c = W[:, 0], W[:, 1], W[:, 2]
    w0 = weight[a, b, c]
    w1 = np.minimum(w0 + 1.0, 64.0)
    tsdf[a, b, c] = (tsdf[a, b, c] * w0 + sdf) / (w0 + 1.0)
    near = np.abs(sdf) < 1.0
    cw = w0[near]
    colour[a[near], b[near], c[near]] = (
        colour[a[near], b[near], c[near]] * cw[:, None] + rgb[v[near], u[near]]
    ) / (cw[:, None] + 1.0)
    weight[a, b, c] = w1


def surface():
    """The zero crossings below the cut: points, colours and normals."""
    top = min(DIMS[2], math.ceil((FLOOR_Z + args.cut - lo[2]) / args.voxel))
    S = tsdf[:, :, :top]
    Wt = weight[:, :, :top] > 0
    cross = np.zeros(S.shape, bool)
    for axis in range(3):
        a = [slice(None)] * 3
        b = [slice(None)] * 3
        a[axis] = slice(0, -1)
        b[axis] = slice(1, None)
        sa, sb = S[tuple(a)], S[tuple(b)]
        flip = (np.sign(sa) != np.sign(sb)) & Wt[tuple(a)] & Wt[tuple(b)] & (np.abs(sa - sb) < 1.5)
        cross[tuple(a)] |= flip & (np.abs(sa) <= np.abs(sb))
        cross[tuple(b)] |= flip & (np.abs(sb) < np.abs(sa))
    idx = np.argwhere(cross)
    if not len(idx):
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    G = np.stack(np.gradient(tsdf), -1)
    n = G[idx[:, 0], idx[:, 1], idx[:, 2]]
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
    P = lo + (idx + 0.5) * args.voxel
    rgb = colour[idx[:, 0], idx[:, 1], idx[:, 2]]
    return P, rgb, n


CENTRE = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, FLOOR_Z + 0.5])
SPAN = max(hi[0] - lo[0], hi[1] - lo[1])
FOCAL = 0.9 * VIEW_H * args.lens
LIGHT = np.array([0.4, 0.3, 0.85])
LIGHT /= np.linalg.norm(LIGHT)
BACKGROUND = np.array([16, 18, 24], np.float32)


ELEVATION = math.radians(52)


def orbit(azimuth, elevation=ELEVATION):
    dist = 1.05 * SPAN / (2 * math.tan(math.atan(VIEW_W / 2 / FOCAL))) + 1.0
    eye = CENTRE + dist * np.array([math.cos(elevation) * math.cos(azimuth),
                                    math.cos(elevation) * math.sin(azimuth),
                                    math.sin(elevation)])
    fwd = CENTRE - eye
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    down = np.cross(fwd, right)
    return eye, np.stack([right, down, fwd])


def project(R, eye, P):
    C = (P - eye) @ R.T
    z = C[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        return C[:, 0] / z * FOCAL + VIEW_W / 2, C[:, 1] / z * FOCAL + VIEW_H / 2, z


def render_points(P, rgb, n, R, eye):
    """The zero crossings as shaded splats (`--surface points`)."""
    img = np.zeros((VIEW_H, VIEW_W, 3), np.float32)
    img[:] = BACKGROUND
    zbuf = np.full((VIEW_H, VIEW_W), np.inf, np.float32)
    if len(P):
        x, y, z = project(R, eye, P)
        view = P - eye
        facing = np.sign(-(n * view).sum(1))[:, None]
        nn = n * facing
        shade = 0.45 + 0.55 * np.clip(nn @ LIGHT, 0, 1)
        col = np.clip(rgb * shade[:, None], 0, 255)
        size = np.clip(FOCAL * args.voxel / np.maximum(z, 1e-3) * 1.6, 1, 6).astype(int)
        ok = (z > 0.1) & (x > -6) & (x < VIEW_W + 6) & (y > -6) & (y < VIEW_H + 6)
        x, y, z, col, size = x[ok], y[ok], z[ok], col[ok], size[ok]
        order = np.argsort(-z)
        x, y, z, col, size = x[order], y[order], z[order], col[order], size[order]
        xi, yi = np.round(x).astype(int), np.round(y).astype(int)
        for s in np.unique(size):
            m = size == s
            for dy in range(-(s // 2), s - s // 2):
                for dx in range(-(s // 2), s - s // 2):
                    px, py = xi[m] + dx, yi[m] + dy
                    inside = (px >= 0) & (px < VIEW_W) & (py >= 0) & (py < VIEW_H)
                    px, py, pz, pc = px[inside], py[inside], z[m][inside], col[m][inside]
                    # Far to near within this size; a nearer splat of another size wins below.
                    closer = pz < zbuf[py, px]
                    zbuf[py[closer], px[closer]] = pz[closer]
                    img[py[closer], px[closer]] = pc[closer]
    return img


def trilinear(field, X):
    """`field` (voxel grid, optionally with a trailing channel axis) at world points X."""
    g = (X - lo) / args.voxel - 0.5
    i0 = np.floor(g).astype(int)
    f = (g - i0).astype(np.float32)
    i0 = np.clip(i0, 0, DIMS - 2)
    f = np.clip(f, 0, 1)
    out = 0
    for dx in (0, 1):
        wx = f[:, 0] if dx else 1 - f[:, 0]
        for dy in (0, 1):
            wy = f[:, 1] if dy else 1 - f[:, 1]
            for dz in (0, 1):
                wz = f[:, 2] if dz else 1 - f[:, 2]
                w = wx * wy * wz
                v = field[i0[:, 0] + dx, i0[:, 1] + dy, i0[:, 2] + dz]
                out = out + (w[:, None] * v if v.ndim == 2 else w * v)
    return out


def render_raycast(R, eye):
    """Ray casts the TSDF from the view (KinectFusion's rendering): each
    pixel's ray marches through the field, skipping by the distance it
    holds, to the first + to - crossing below the cut; the crossing is
    refined on the trilinear field, shaded by its gradient and coloured by
    the fused colour."""
    img = np.zeros((VIEW_H, VIEW_W, 3), np.float32)
    img[:] = BACKGROUND
    top = min(DIMS[2], math.ceil((FLOOR_Z + args.cut - lo[2]) / args.voxel))
    field = np.where(weight > 0, tsdf, np.float32(1.0))
    field[:, :, top:] = 1.0
    box_hi = np.array([hi[0], hi[1], lo[2] + top * args.voxel])
    v, u = np.mgrid[0:VIEW_H, 0:VIEW_W]
    D = np.stack([(u - VIEW_W / 2) / FOCAL, (v - VIEW_H / 2) / FOCAL, np.ones_like(u, float)], -1).reshape(-1, 3)
    D = D @ R
    D /= np.linalg.norm(D, axis=1, keepdims=True)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / D
        t1 = (lo - eye) * inv
        t2 = (box_hi - eye) * inv
    tn = np.nanmax(np.minimum(t1, t2), 1)
    tf = np.nanmin(np.maximum(t1, t2), 1)
    rays = np.nonzero(tf > np.maximum(tn, 0))[0]
    t = np.maximum(tn[rays], 0) + 1e-3
    prev_t = t.copy()
    prev_s = np.ones(len(rays), np.float32)
    hit_ray, hit_a, hit_b = [], [], []
    while len(rays):
        X = eye + D[rays] * t[:, None]
        g = np.floor((X - lo) / args.voxel).astype(int)
        g = np.clip(g, 0, DIMS - 1)
        s = field[g[:, 0], g[:, 1], g[:, 2]]
        crossed = (s < 0) & (prev_s > 0)
        if crossed.any():
            hit_ray.append(rays[crossed])
            hit_a.append(prev_t[crossed])
            hit_b.append(t[crossed])
        step = np.maximum(0.8 * s * args.trunc, 0.5 * args.voxel)
        keep = ~crossed & (t + step < tf[rays])
        rays, prev_t, prev_s = rays[keep], t[keep], s[keep]
        t = t[keep] + step[keep]
    if not hit_ray:
        return img
    rays = np.concatenate(hit_ray)
    a = np.concatenate(hit_a)
    b = np.concatenate(hit_b)
    sa = trilinear(field, eye + D[rays] * a[:, None])
    sb = trilinear(field, eye + D[rays] * b[:, None])
    for _ in range(4):
        with np.errstate(divide="ignore", invalid="ignore"):
            m = np.where(np.abs(sa - sb) > 1e-6, a + (b - a) * sa / (sa - sb), 0.5 * (a + b))
        m = np.clip(m, np.minimum(a, b), np.maximum(a, b))
        sm = trilinear(field, eye + D[rays] * m[:, None])
        pos = sm > 0
        a, sa = np.where(pos, m, a), np.where(pos, sm, sa)
        b, sb = np.where(pos, b, m), np.where(pos, sb, sm)
    X = eye + D[rays] * m[:, None]
    h = 0.5 * args.voxel
    n = np.stack([trilinear(field, X + h * e) - trilinear(field, X - h * e) for e in np.eye(3)], 1)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
    n *= -np.sign((n * D[rays]).sum(1, keepdims=True))
    rgb = trilinear(colour, X)
    shade = 0.32 + 0.53 * np.clip(n @ LIGHT, 0, 1) + 0.15 * np.clip(-(n * D[rays]).sum(1), 0, 1)
    img.reshape(-1, 3)[rays] = np.clip(rgb * shade[:, None], 0, 255)
    return img


def render_view(R, eye, paths, cams, P=None, rgb=None, n=None):
    """The reconstruction with each run's path (`paths[r]`: points and
    times) and camera (`cams[r]`, None for none)."""
    img = render_points(P, rgb, n, R, eye) if args.surface == "points" else render_raycast(R, eye)
    out = Image.fromarray(img.astype(np.uint8))
    draw = ImageDraw.Draw(out)
    for r, (path_pts, path_t) in enumerate(paths):
        if len(path_pts) < 2:
            continue
        x, y, z = project(R, eye, np.array(path_pts))
        first = PATH_COLOURS[r % len(PATH_COLOURS)]
        split = len(path_pts) if args.nbv_at is None else int(np.searchsorted(path_t, args.nbv_at))
        for lo_i, hi_i, colour_ in ((0, split + 1, first), (split, len(path_pts), (255, 90, 200))):
            pts = [(a, b) for a, b, c in zip(x[lo_i:hi_i], y[lo_i:hi_i], z[lo_i:hi_i]) if c > 0.1]
            if len(pts) > 1:
                draw.line(pts, fill=colour_, width=3)
    for r, cam_T in enumerate(cams):
        if cam_T is None:
            continue
        o = cam_T[:3, 3]
        far = 0.6
        corners = [cam_T[:3, :3] @ np.array([(cu - CX) / FX * far, (cv - CY) / FY * far, far]) + o
                   for cu, cv in ((0, 0), (IMG_W, 0), (IMG_W, IMG_H), (0, IMG_H))]
        x, y, _ = project(R, eye, np.array([o] + corners))
        q = list(zip(x, y))
        for k in range(4):
            draw.line([q[0], q[1 + k]], fill=(80, 230, 255), width=2)
            draw.line([q[1 + k], q[1 + (k + 1) % 4]], fill=(80, 230, 255), width=2)
        if len(cams) > 1:
            # Too small to see over a city: a dot in the drone's colour.
            draw.ellipse([q[0][0] - 6, q[0][1] - 6, q[0][0] + 6, q[0][1] + 6],
                         fill=PATH_COLOURS[r % len(PATH_COLOURS)], outline=(255, 255, 255))
    return out


def turbo_depth(depth):
    t = np.clip(depth / args.max_depth, 0, 1)
    r = np.clip(34.61 + t * (1172.33 - t * (10793.56 - t * (33300.12 - t * (38394.49 - t * 14825.05)))), 0, 255)
    g = np.clip(23.31 + t * (557.33 + t * (1225.33 - t * (3574.96 - t * (1073.77 + t * 707.56)))), 0, 255)
    b = np.clip(27.2 + t * (3211.1 - t * (15327.97 - t * (27814 - t * (22569.18 - t * 6838.66)))), 0, 255)
    img = np.stack([r, g, b], -1)
    img[depth <= 0] = 0
    return Image.fromarray(img.astype(np.uint8))


try:
    FONT = ImageFont.truetype("DejaVuSans.ttf", 18)
    SMALL = ImageFont.truetype("DejaVuSans.ttf", 14)
except OSError:
    FONT = SMALL = ImageFont.load_default()


def compose_many(view, rgb_imgs, caption):
    """Several drones: each one's camera down the left, labelled in its
    path's colour."""
    frame = Image.new("RGB", (OUT_W, OUT_H), (10, 11, 15))
    frame.paste(view, (SIDE_W, 0))
    h = OUT_H // len(rgb_imgs)
    d = ImageDraw.Draw(frame)
    for r, img in enumerate(rgb_imgs):
        if img is not None:
            frame.paste(img.resize((SIDE_W, min(h, SIDE_W * IMG_H // IMG_W))), (0, r * h))
        d.text((10, r * h + 6), f"drone {r + 1}", fill=PATH_COLOURS[r % len(PATH_COLOURS)], font=FONT)
    d.text((SIDE_W + 14, 10), f"{len(rgb_imgs)} drones, one dense reconstruction on visual SLAM poses",
           fill=(255, 255, 255), font=FONT)
    d.text((SIDE_W + 14, 34), caption, fill=(190, 196, 210), font=SMALL)
    d.text((SIDE_W + 14, OUT_H - 26), "TSDF fusion of every drone's RGB-D camera at the pose its "
           "visloc-rs estimated; no ground truth, no LiDAR", fill=(190, 196, 210), font=SMALL)
    return frame


def compose(view, rgb_img, depth, caption):
    frame = Image.new("RGB", (OUT_W, OUT_H), (10, 11, 15))
    frame.paste(view, (SIDE_W, 0))
    if rgb_img is not None:
        frame.paste(rgb_img.resize((SIDE_W, SIDE_H)), (0, 0))
        frame.paste(turbo_depth(depth).resize((SIDE_W, SIDE_H)), (0, SIDE_H))
    d = ImageDraw.Draw(frame)
    d.text((10, 8), "camera", fill=(255, 255, 255), font=FONT)
    d.text((10, SIDE_H + 8), f"depth (0-{args.max_depth:.0f} m)", fill=(255, 255, 255), font=FONT)
    d.text((SIDE_W + 14, 10), "dense reconstruction on visual SLAM poses", fill=(255, 255, 255), font=FONT)
    d.text((SIDE_W + 14, 34), caption, fill=(190, 196, 210), font=SMALL)
    d.text((10, 2 * SIDE_H + 14), "TSDF fusion of the RGB-D camera\nat the pose visloc-rs estimated\n"
           "(stereo-inertial VIO + mapper);\nno ground truth, no LiDAR", fill=(190, 196, 210), font=SMALL)
    return frame


tmp = tempfile.mkdtemp(prefix="tsdf_")
n_out = 0
paths = [([], []) for _ in RUNS]
cams = [None for _ in RUNS]
rgb_imgs = [None for _ in RUNS]
az0 = -math.pi / 2 - 0.5
for k, (t, rgb_path, depth_path, T, r) in enumerate(frames):
    rgb_img = Image.open(rgb_path).convert("RGB")
    depth = load_depth(depth_path)
    integrate(np.asarray(rgb_img, np.float32), depth, T)
    path_pts, path_t = paths[r]
    if args.aerial:
        path_pts.append((T @ np.linalg.inv(T_IMU_CAM))[:3, 3])
    else:
        path_pts.append(T[:3, 3] - np.array([0, 0, 0.35 + BASE_HEIGHT_M]) + np.array([0, 0, 0.02]))
    path_t.append(t)
    cams[r] = T
    rgb_imgs[r] = rgb_img
    if k % args.render_every and k != len(frames) - 1:
        continue
    P, rgb, n = surface() if args.surface == "points" else (None, None, None)
    observed = int((weight > 0).sum())
    az = az0 + 0.35 * k / max(1, len(frames) - 1) * 2 * math.pi
    eye, R = orbit(az)
    view = render_view(R, eye, paths, cams, P, rgb, n)
    caption = f"t = {t:5.1f} s   {observed:,} voxels observed"
    if args.nbv_at is not None:
        caption += "   3D next-best views" if t >= args.nbv_at else "   exploring the floor plan"
    if len(RUNS) > 1:
        compose_many(view, rgb_imgs, caption).save(os.path.join(tmp, f"{n_out:05d}.png"))
    else:
        compose(view, rgb_img, depth, caption).save(os.path.join(tmp, f"{n_out:05d}.png"))
    n_out += 1
    if k % 20 == 0:
        print(f"frame {k}/{len(frames)}: {observed} voxels observed", flush=True)

P, rgb, n = surface() if args.surface == "points" else (None, None, None)
az_end = az0 + 0.35 * 2 * math.pi
turn = int(args.orbit * args.fps)
for j in range(turn):
    eye, R = orbit(az_end + 2 * math.pi * j / turn, math.radians(52 + 10 * math.sin(math.pi * j / turn)))
    view = render_view(R, eye, paths, [None for _ in RUNS], P, rgb, n)
    caption = f"final: {observed:,} voxels observed, {len(frames)} RGB-D frames"
    if len(RUNS) > 1:
        frame = compose_many(view, rgb_imgs, caption)
    else:
        frame = compose(view, rgb_img, depth, caption)
    frame.save(os.path.join(tmp, f"{n_out:05d}.png"))
    n_out += 1

subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps),
                "-i", os.path.join(tmp, "%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                "-crf", "23", "-movflags", "+faststart", args.out], check=True)
Image.open(os.path.join(tmp, f"{n_out - 1:05d}.png")).save(os.path.splitext(args.out)[0] + ".png")
print(f"wrote {args.out} ({n_out} frames)")
