#!/usr/bin/env python3
"""GIF of visual active SLAM (Dr Johnson room, ReplicaCAD apartment): the robot's camera, and the visloc-rs map growing.

Inputs: an example 113 export with previews (RNE_WAYPOINTS from example 164
--world drjohnson|replicacad --camera-map --route-out), the visloc-rs online
SLAM run over it (basalt_euroc_online_slam_demo --out-dir SLAM --save-map
MAP), and example 164's --dump of the same run. Each landmark
appears at the time of the first keyframe that saw it; the SLAM trajectory
and the landmarks are put in the RNE world by the rigid fit of the SLAM
trajectory to the export's ground truth.

The map panel is the exploration as the robot saw it (example 164
--dump): what its camera has seen so far, light on dark; the frontiers
(orange), the goal it chose and its path; the camera's field of view; and
the visloc-rs landmarks on top. Each panel frame is matched to the
example 113 camera frame of the nearest pose along the run.

Usage:
  visual_active_slam_gif.py EXPORT_DIR SLAM_DIR MAP_DIR DUMP_DIR OUT.gif
      [--bounds X0,X1,Z0,Z1] [--landscape] [--place room] [--size 448x336]
      [--every N] [--ms 200]

OUT may end in .mp4 instead (H.264 through ffmpeg, full colour; --ms sets
the frame duration there too), which is what social media plays best.

--bounds is the world area the map panel shows (the Dr Johnson room's by
default); --landscape draws world z across, for a long floor plan; --size is
each panel's size.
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

parser = argparse.ArgumentParser()
for name in ("export", "slam", "map", "dump", "out"):
    parser.add_argument(name)
parser.add_argument("--bounds", default="-5.9,1.9,-7.1,1.1")
parser.add_argument("--landscape", action="store_true")
parser.add_argument("--place", default="room")
parser.add_argument("--size", default="448x336")
parser.add_argument("--every", type=int, default=1, help="use every Nth dump step")
parser.add_argument("--ms", type=int, default=200, help="frame duration")
args = parser.parse_args()
EXP, SLAM, MAP, DUMP, OUT = args.export, args.slam, args.map, args.dump, args.out


def load(p, scale):
    d = {}
    for line in open(p):
        if line.startswith("#") or not line.strip():
            continue
        v = [float(x) for x in line.split()]
        d[round(v[0] * scale / 1e6)] = v[1:]
    return d


est, gt = load(f"{SLAM}/trajectory_online.tum", 1e9), load(f"{EXP}/gt.tum", 1.0)
keys = sorted(set(est) & set(gt))
A = np.array([est[k][:3] for k in keys]); B = np.array([gt[k][:3] for k in keys])
ma, mb = A.mean(0), B.mean(0)
U, _, Vt = np.linalg.svd((B - mb).T @ (A - ma)); D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(U @ Vt)); R = U @ D @ Vt
tw = lambda P: (R @ (np.atleast_2d(P) - ma).T).T + mb
img_ts = {int(r["image_id"]): int(r["timestamp_ns"]) // 1_000_000 for r in csv.DictReader(open(f"{MAP}/images.csv"))}
pts, first = [], []
for line in open(f"{MAP}/sparse/points3D.txt"):
    if line.startswith("#"):
        continue
    v = line.split()
    pts.append([float(v[1]), float(v[2]), float(v[3])])
    first.append(min(img_ts.get(int(i), 10 ** 12) for i in v[8::2]))
pts = tw(np.array(pts)); first = np.array(first)

# 113 frames: time (ms), x, z, yaw (113's yaw about +y; 164's is its negative).
gt_keys = sorted(gt)
g113 = np.array([[k, gt[k][0], gt[k][2], -2 * math.atan2(gt[k][4], gt[k][6])] for k in gt_keys])
cams = sorted(glob.glob(f"{EXP}/preview_rgb/cam0/*.png"), key=lambda p: int(os.path.basename(p)[:-4]))
cam_ts = np.array([int(os.path.basename(p)[:-4]) // 1_000_000 for p in cams])

meta = json.load(open(f"{DUMP}/meta.json"))
W, H, RES = meta["width"], meta["height"], meta["resolution"]
OX, OY = meta["origin"][0], meta["origin"][1]
SX, SZ = meta["start"][0], meta["start"][1]
steps = [json.loads(l) for l in open(f"{DUMP}/steps.jsonl")][:: args.every]

X0, X1, Z0, Z1 = (float(v) for v in args.bounds.split(","))
CW, CH = (int(v) for v in args.size.split("x"))
PW, PH = CW, CH
# Panel axes: world (x, z) across and down, or (z, x) with --landscape.
U0, U1, V0, V1 = (Z0, Z1, X0, X1) if args.landscape else (X0, X1, Z0, Z1)
scale = min(PW / (U1 - U0), PH / (V1 - V0))
ou = (PW - (U1 - U0) * scale) / 2; ov = (PH - (V1 - V0) * scale) / 2


def to_px(x, z):
    u, v = (z, x) if args.landscape else (x, z)
    return ou + (u - U0) * scale, ov + (v - V0) * scale


# Grid cells inside the panel, as world positions.
ii, jj = np.meshgrid(np.arange(W), np.arange(H))
wx = SX + OX + (ii + 0.5) * RES; wz = SZ + OY + (jj + 0.5) * RES
inside = (wx >= X0) & (wx <= X1) & (wz >= Z0) & (wz <= Z1)
px_all, pz_all = (a.astype(int) for a in to_px(wx, wz))

try:
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 16)
    small = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
except OSError:
    font = small = ImageFont.load_default()

# Colours the median cut would merge away (small marks), kept exactly.
KEY_COLOURS = [(255, 40, 200), (235, 40, 40), (255, 150, 30), (255, 225, 60), (80, 210, 235), (255, 255, 255), (120, 255, 140), (255, 200, 90)]


def quantize(image):
    cut = image.quantize(colors=96 - len(KEY_COLOURS), method=Image.Quantize.MEDIANCUT)
    palette = cut.getpalette()[: 3 * (96 - len(KEY_COLOURS))] + [c for rgb in KEY_COLOURS for c in rgb]
    reference = Image.new("P", (1, 1))
    reference.putpalette(palette)
    return image.quantize(palette=reference, dither=Image.Dither.NONE)


frames = []
k = 0
# The end held for about 2.4 s.
for n, st in enumerate(steps + [steps[-1]] * max(12, round(2400 / args.ms))):
    done = n >= len(steps)
    x, z, yaw = st["truth"]
    # The 113 frame of the nearest pose, moving forward only.
    best, best_cost = k, 1e9
    for j in range(k, min(k + 120, len(g113))):
        c = math.hypot(g113[j, 1] - x, g113[j, 2] - z) + 0.3 * abs((g113[j, 3] - yaw + math.pi) % math.tau - math.pi)
        if c < best_cost:
            best, best_cost = j, c
    k = best
    t113 = int(g113[k, 0])
    cells = np.fromfile(f"{DUMP}/grid_{st['grid']}.bin", dtype=np.uint8).reshape(H, W)
    panel = np.zeros((PH, PW, 3), np.uint8); panel[:] = (14, 15, 20)
    for value, colour in ((1, (58, 66, 84)), (2, (225, 228, 235))):
        sel = inside & (cells == value)
        panel[np.clip(pz_all[sel], 0, PH - 1), np.clip(px_all[sel], 0, PW - 1)] = colour
    img = Image.fromarray(panel)
    img = img.filter(ImageFilter.MaxFilter(3))
    d = ImageDraw.Draw(img, "RGBA")
    for cx, cy in st["frontiers"]:
        fx, fz = to_px(SX + OX + (cx + 0.5) * RES, SZ + OY + (cy + 0.5) * RES)
        d.rectangle([fx - 1, fz - 1, fx + 1, fz + 1], fill=(255, 150, 30, 255))
    seen = first <= t113
    for p in pts[seen]:
        a, b = to_px(p[0], p[2]); d.point((a, b), fill=(80, 210, 235, 255))
    if st["path"] and not done:
        d.line([to_px(SX + p[0], SZ + p[1]) for p in st["path"]], fill=(255, 225, 60, 255), width=2)
    if st["goal"] and not done:
        a, b = to_px(SX + st["goal"][0], SZ + st["goal"][1])
        d.ellipse([a - 7, b - 7, a + 7, b + 7], outline=(255, 40, 200, 255), width=4)
    rx, rz = to_px(x, z)
    fov, rng = math.pi / 2, 1.4
    wedge = [(rx, rz)] + [to_px(x + rng * math.cos(yaw + a), z + rng * math.sin(yaw + a)) for a in np.linspace(-fov / 2, fov / 2, 12)]
    d.polygon(wedge, fill=(80, 210, 235, 60), outline=(80, 210, 235, 200))
    d.ellipse([rx - 7, rz - 7, rx + 7, rz + 7], fill=(235, 40, 40, 255), outline=(255, 255, 255, 255), width=2)
    state = "DONE: nothing left to see" if done else ("looking around" if st["looking"] else "driving to the next frontier")
    d.text((10, 8), "what the robot has seen", font=font, fill=(240, 240, 240, 255))
    d.text((10, 30), f"{100 * st['coverage']:.0f} % of the {args.place}  |  {int(seen.sum())} visloc landmarks", font=small, fill=(200, 230, 240, 255))
    d.text((10, PH - 42), state, font=font, fill=(255, 200, 90, 255) if not done else (120, 255, 140, 255))
    d.text((10, PH - 20), "orange: frontier  pink: goal  cyan: landmarks", font=small, fill=(180, 180, 180, 255))
    canvas = Image.new("RGB", (CW + PW, CH), (12, 13, 17))
    ci = int(np.argmin(np.abs(cam_ts - t113)))
    canvas.paste(Image.open(cams[ci]).convert("RGB").resize((CW, CH)), (0, 0))
    canvas.paste(img, (CW, 0))
    cd = ImageDraw.Draw(canvas)
    cd.text((10, 8), "robot camera: no map, no goals", font=font, fill=(255, 255, 255))
    cd.text((10, CH - 24), f"t = {st['t']:4.1f} s", font=small, fill=(230, 230, 230))
    frames.append(canvas if OUT.endswith(".mp4") else quantize(canvas))
frames[len(frames) * 3 // 5].convert("RGB").save(OUT[:-4] + ".png")
if OUT.endswith(".mp4"):
    with tempfile.TemporaryDirectory() as tmp:
        for i, frame in enumerate(frames):
            frame.save(f"{tmp}/{i:05d}.png")
        subprocess.run(
            ["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{1000 / args.ms:g}", "-i", f"{tmp}/%05d.png",
             "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", "-preset", "slow", "-movflags", "+faststart", OUT],
            check=True,
        )
else:
    frames[0].save(OUT, save_all=True, append_images=frames[1:], duration=args.ms, loop=0, optimize=True)
print("frames", len(frames), os.path.getsize(OUT))
