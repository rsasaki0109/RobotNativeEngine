#!/usr/bin/env python3
"""GIF of visual active SLAM in the Dr Johnson room: the robot's camera, and the visloc-rs map growing.

Inputs: an example 113 export with previews (RNE_WAYPOINTS from example 164
--world drjohnson --camera-map --route-out), the visloc-rs online SLAM run
over it (basalt_euroc_online_slam_demo --out-dir SLAM --save-map MAP), and
the Dr Johnson PLY for the floor plan drawn under the map. Each landmark
appears at the time of the first keyframe that saw it; the SLAM trajectory
and the landmarks are put in the RNE world by the rigid fit of the SLAM
trajectory to the export's ground truth.

Usage:
  visual_active_slam_gif.py EXPORT_DIR SLAM_DIR MAP_DIR OUT.gif
"""

import csv
import glob
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

PLY = os.path.join(os.path.dirname(__file__), "..", "assets", "environments",
                   "voxel51_drjohnson_3dgs", "drjohnson_dc_every4.ply")


def wall_grid():
    """Opaque Gaussians 0.15-1.2 m up, counted on a 5 cm grid from (-7, -9)."""
    raw = open(PLY, "rb").read()
    h = raw.index(b"end_header\n") + len(b"end_header\n")
    n = int(raw[:h].split(b"element vertex ")[1].split(b"\n")[0])
    d = np.frombuffer(raw[h:h + n * 14 * 4], dtype="<f4").reshape(n, 14)
    pos = d[:, :3].astype(np.float64)
    opac = 1 / (1 + np.exp(-d[:, 6]))
    qx, qy, qz, qw = 0.40191308385120356, 0.0, 0.5896453610141602, 0.7005599340982157
    r = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                  [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                  [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
    w = (pos @ r.T + np.array([0.0, 1.4536229671489928, 0.0]))[opac > 0.5]
    band = w[(w[:, 1] > 0.15) & (w[:, 1] < 1.2)]
    grid = np.zeros((240, 220))
    ix = ((band[:, 0] + 7) / 0.05).astype(int)
    iz = ((band[:, 2] + 9) / 0.05).astype(int)
    ok = (ix >= 0) & (ix < 220) & (iz >= 0) & (iz < 240)
    np.add.at(grid, (iz[ok], ix[ok]), 1)
    return grid


EXP, SLAM, MAP, OUT = sys.argv[1:5]
def load(p, scale):
    d = {}
    for line in open(p):
        if line.startswith('#') or not line.strip(): continue
        v = [float(x) for x in line.split()]
        d[round(v[0]*scale/1e6)] = np.array(v[1:4])
    return d
est, gt = load(f"{SLAM}/trajectory_online.tum", 1e9), load(f"{EXP}/gt.tum", 1.0)
keys = sorted(set(est) & set(gt)); A = np.array([est[k] for k in keys]); B = np.array([gt[k] for k in keys])
ma, mb = A.mean(0), B.mean(0)
U, _, Vt = np.linalg.svd((B-mb).T @ (A-ma)); D = np.eye(3); D[2,2] = np.sign(np.linalg.det(U @ Vt)); R = U @ D @ Vt
tw = lambda P: (R @ (P - ma).T).T + mb
est_w = {k: tw(v[None])[0] for k, v in est.items()}
img_ts = {int(r['image_id']): int(r['timestamp_ns']) // 1_000_000 for r in csv.DictReader(open(f"{MAP}/images.csv"))}
pts, first = [], []
for line in open(f"{MAP}/sparse/points3D.txt"):
    if line.startswith('#'): continue
    v = line.split()
    track = [int(x) for x in v[8::2]]
    pts.append([float(v[1]), float(v[2]), float(v[3])]); first.append(min(img_ts.get(i, 10**12) for i in track))
pts = tw(np.array(pts)); first = np.array(first)
kf_ts = sorted(set(img_ts.values()))
walls = wall_grid()
x0, z0, res = -7.0, -9.0, 0.05
# map panel bounds
X0, X1, Z0, Z1 = -5.4, 0.9, -6.7, -0.7
PW, PH = 336, 336
scale = min(PW / (X1 - X0), PH / (Z1 - Z0)) * 0.98
ox = (PW - (X1 - X0) * scale) / 2; oz = (PH - (Z1 - Z0) * scale) / 2
def to_px(x, z):  # rotate so the room reads landscape: x right, z down
    return ox + (x - X0) * scale, oz + (z - Z0) * scale
base = Image.new('RGB', (PW, PH), (18, 20, 26)); bd = ImageDraw.Draw(base)
zs, xs = np.nonzero(walls >= 2)
for zi, xi in zip(zs, xs):
    x, z = x0 + (xi + 0.5) * res, z0 + (zi + 0.5) * res
    if X0 <= x <= X1 and Z0 <= z <= Z1:
        px, pz = to_px(x, z); bd.rectangle([px-1, pz-1, px+1, pz+1], fill=(70, 74, 86))
try:
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 16)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
except OSError:
    font = small = ImageFont.load_default()
fixed = sorted(glob.glob(f"{EXP}/preview_fixed/*.png"), key=lambda p: int(os.path.basename(p)[:-4]))
cams = sorted(glob.glob(f"{EXP}/preview_rgb/cam0/*.png"), key=lambda p: int(os.path.basename(p)[:-4]))
cam_ts = np.array([int(os.path.basename(p)[:-4]) for p in cams])
gt_keys = sorted(gt); est_keys = sorted(est_w)
frames = []
for fp in fixed[::3]:
    t_ns = int(os.path.basename(fp)[:-4]); t = t_ns // 1_000_000
    canvas = Image.new('RGB', (784, 336), (12, 13, 17))
    ci = int(np.argmin(np.abs(cam_ts - t_ns)))
    canvas.paste(Image.open(cams[ci]).convert('RGB').resize((448, 336)), (0, 0))
    panel = base.copy(); d = ImageDraw.Draw(panel)
    seen = first <= t
    for p in pts[seen]:
        px, pz = to_px(p[0], p[2]); d.point((px, pz), fill=(80, 210, 230))
    g = [to_px(gt[k][0], gt[k][2]) for k in gt_keys if k <= t]
    if len(g) > 1: d.line(g, fill=(235, 235, 235), width=2)
    e = [to_px(est_w[k][0], est_w[k][2]) for k in est_keys if k <= t]
    if len(e) > 1: d.line(e, fill=(255, 150, 40), width=2)
    if g:
        px, pz = g[-1]; d.ellipse([px-6, pz-6, px+6, pz+6], outline=(255, 70, 70), width=3)
    nkf = sum(1 for k in kf_ts if k <= t) // 2
    d.text((10, 8), f"visloc-rs map", font=font, fill=(240, 240, 240))
    d.text((10, 32), f"{nkf} keyframes, {int(seen.sum())} landmarks", font=small, fill=(200, 230, 240))
    d.text((10, PH - 44), "white: true path  orange: visloc SLAM", font=small, fill=(190, 190, 190))
    d.text((10, PH - 24), "cyan: landmarks", font=small, fill=(120, 210, 230))
    canvas.paste(panel, (448, 0))
    cd = ImageDraw.Draw(canvas)
    cd.text((10, 8), "robot camera: no map, no goals", font=font, fill=(255, 255, 255))
    cd.text((10, 312), f"t = {t/1000:4.1f} s", font=small, fill=(230, 230, 230))
    frames.append(canvas.quantize(colors=64, method=Image.Quantize.MEDIANCUT))
frames[0].save(OUT, save_all=True, append_images=frames[1:], duration=150, loop=0, optimize=True)
frames[len(frames)*3//4].convert('RGB').save(OUT[:-4] + '.png')
print("frames", len(frames), os.path.getsize(OUT))
