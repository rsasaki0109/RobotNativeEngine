#!/usr/bin/env python3
"""MP4 of example 165 `--drones N --meet`: drones correcting each other.

Input is the run's `DIR` (`DIR/droneN/slam/trajectory_{causal,truth}.tum`,
`DIR/droneN/gt.tum`, `DIR/droneN/map/sparse/points3D.txt`) and the run's
log (the example's standard output), whose "met drone J's frame" lines
give the meetings.

Left, the city from above: each drone's visloc-rs landmarks in grey, its
true path faint and its estimate (the pose it steered on) in its colour.
Around each meeting the view zooms onto the drone that was matched and
the clock slows, so the estimate can be seen jumping back onto the truth
(the red line between them is the error). Right, each drone's error
against time, with the meetings marked.

Each drone's trajectories are in its own frame, from its pad; they are
put on the city by a 2D rigid fit of its true path to `gt.tum` (the
truth is used for the picture only).

Usage:
  aerial_meet_video.py DIR RUN.log OUT.mp4 [--fps 20] [--speed 10] [--slow 2]
      [--before 5] [--after 4] [--zoom 14] [--start 0]
"""

import argparse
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
parser.add_argument("--fps", type=float, default=20)
parser.add_argument("--speed", type=float, default=10, help="seconds of flight per second of video")
parser.add_argument("--slow", type=float, default=2, help="the same around a meeting")
parser.add_argument("--before", type=float, default=5, help="seconds slowed before a meeting")
parser.add_argument("--after", type=float, default=4, help="and after it")
parser.add_argument("--zoom", type=float, default=14, help="metres across the zoomed view")
parser.add_argument("--start", type=float, default=0, help="flight time the video starts at")
parser.add_argument("--min-jump", type=float, default=0.25,
                    help="zoom only on meetings that moved the estimate this far (m)")
args = parser.parse_args()

W, H = 1280, 720
MAP = 720
BG = (16, 18, 24)
COLOURS = [(255, 196, 40), (90, 220, 120), (255, 90, 200), (120, 170, 255)]
try:
    FONT = ImageFont.truetype("DejaVuSans.ttf", 20)
    SMALL = ImageFont.truetype("DejaVuSans.ttf", 15)
    BIG = ImageFont.truetype("DejaVuSans-Bold.ttf", 26)
except OSError:
    FONT = SMALL = BIG = ImageFont.load_default()


def load_tum(path):
    d = np.loadtxt(path, comments="#")
    return d[:, 0], d[:, 1:4]


def fit_2d(src, dst):
    """Rotation and shift taking src (N, 2) onto dst (N, 2)."""
    ms, md = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((src - ms).T @ (dst - md))
    r = (u @ vt).T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = (u @ vt).T
    return r, md - r @ ms


drones = []
k = 1
while os.path.isdir(os.path.join(args.dir, f"drone{k}")):
    base = os.path.join(args.dir, f"drone{k}")
    tt, pt = load_tum(os.path.join(base, "slam", "trajectory_truth.tum"))
    tc, pc = load_tum(os.path.join(base, "slam", "trajectory_causal.tum"))
    g = np.loadtxt(os.path.join(base, "gt.tum"), comments="#")
    tg, pg = g[:, 0] * 1e-9, g[:, [1, 3]]  # world x, z (y is up)
    # The slam frame has z up: its x, y are the ground plane.
    idx = np.searchsorted(tg, tt).clip(0, len(tg) - 1)
    r, s = fit_2d(pt[:, :2], pg[idx])
    to_world = lambda p, r=r, s=s: p[:, :2] @ r.T + s
    pts = []
    path = os.path.join(base, "map", "sparse", "points3D.txt")
    if os.path.exists(path):
        with open(path) as f:
            for line in f:
                if line.startswith("#"):
                    continue
                v = line.split()
                pts.append((float(v[1]), float(v[2]), float(v[3])))
    pts = np.array(pts) if pts else np.zeros((0, 3))
    ii = np.searchsorted(tt, tc).clip(0, len(tt) - 1)
    drones.append({
        "tt": tt, "truth": to_world(pt), "tc": tc, "est": to_world(pc),
        "err": np.linalg.norm(pc - pt[ii], axis=1),
        "points": to_world(pts) if len(pts) else np.zeros((0, 2)),
    })
    k += 1
if not drones:
    raise SystemExit(f"no drone1 in {args.dir}")

meetings = []
pattern = re.compile(r"drone (\d+): +([\d.]+)s met drone (\d+)'s frame from (\d+)s: (\d+) inliers")
with open(args.log) as f:
    for line in f:
        m = pattern.match(line)
        if m:
            meetings.append({"i": int(m[1]) - 1, "t": float(m[2]), "j": int(m[3]) - 1,
                             "from": int(m[4]), "inliers": int(m[5])})


def err_at(d, t):
    return float(d["err"][np.searchsorted(d["tc"], t).clip(0, len(d["tc"]) - 1)])


for m in meetings:
    d = drones[m["i"]]
    m["before"] = err_at(d, m["t"] - 1.0)
    m["after"] = err_at(d, m["t"] + 3.0)
    m["focus"] = m["before"] - m["after"] >= args.min_jump

end_t = max(d["tc"][-1] for d in drones)
focus = [m for m in meetings if m["focus"]]

# Video time to flight time: `speed` normally, `slow` around a focused meeting.
times = []
t = args.start
while t <= end_t:
    times.append(t)
    near = any(m["t"] - args.before <= t <= m["t"] + args.after for m in focus)
    t += (args.slow if near else args.speed) / args.fps

# The overview: everything flown, with a margin.
allxy = np.vstack([d["truth"] for d in drones])
lo, hi = allxy.min(0), allxy.max(0)
centre0 = (lo + hi) / 2
span0 = max(hi - lo) * 1.15
pts_all = [(d["points"], i) for i, d in enumerate(drones)]


def view_at(t):
    """Centre and metres across at flight time t: eased into each focused meeting."""
    centre, span = centre0, span0
    for m in focus:
        a = m["t"] - args.before
        b = m["t"] + args.after
        ramp = 2.0
        if a - ramp <= t <= b + ramp:
            w = min(1.0, (t - (a - ramp)) / ramp, ((b + ramp) - t) / ramp)
            w = 0.5 - 0.5 * math.cos(math.pi * max(0.0, w))
            d = drones[m["i"]]
            target = d["truth"][np.searchsorted(d["tt"], m["t"]).clip(0, len(d["tt"]) - 1)]
            # Zoom on a log scale so the overview does not rush past.
            span = math.exp((1 - w) * math.log(span0) + w * math.log(args.zoom))
            centre = (1 - w) * centre0 + w * target
    return centre, span


def plot_panel(img, t, recent):
    draw = ImageDraw.Draw(img)
    x0 = MAP + 30
    draw.text((x0, 24), "Drones correcting each other", font=BIG, fill=(235, 235, 240))
    draw.text((x0, 60), "visloc-rs VIO + pose graph; a meeting matches one drone's",
              font=SMALL, fill=(170, 175, 185))
    draw.text((x0, 79), "camera to a frame another kept, as a pose-graph prior",
              font=SMALL, fill=(170, 175, 185))
    # Error plot.
    px, py, pw, ph = x0 + 40, 140, W - x0 - 70, 300
    ymax = max(1.0, max(float(d["err"].max()) for d in drones) * 1.05)
    draw.rectangle((px, py, px + pw, py + ph), outline=(70, 75, 85))
    for v in np.arange(0, ymax + 1e-9, 0.5):
        y = py + ph - v / ymax * ph
        draw.line((px, y, px + pw, y), fill=(40, 44, 52))
        draw.text((px - 36, y - 8), f"{v:.1f}", font=SMALL, fill=(150, 150, 160))
    for v in range(0, int(end_t) + 1, 60):
        x = px + v / end_t * pw
        draw.text((x - 10, py + ph + 6), f"{v}", font=SMALL, fill=(150, 150, 160))
    draw.text((px + pw - 150, py + ph + 26), "flight time (s)", font=SMALL, fill=(150, 150, 160))
    draw.text((px - 36, py - 30), "estimate error (m)    \u25bc meeting", font=SMALL,
              fill=(150, 150, 160))
    for m in meetings:
        if m["t"] > t:
            continue
        x = px + m["t"] / end_t * pw
        draw.line((x, py, x, py + ph), fill=(110, 110, 130))
        draw.polygon([(x - 7, py - 12), (x + 7, py - 12), (x, py - 2)], fill=COLOURS[m["i"] % 4])
    for i, d in enumerate(drones):
        sel = d["tc"] <= t
        if sel.sum() < 2:
            continue
        xs = px + d["tc"][sel] / end_t * pw
        ys = py + ph - np.minimum(d["err"][sel], ymax) / ymax * ph
        step = max(1, len(xs) // 600)
        draw.line(list(zip(xs[::step], ys[::step])), fill=COLOURS[i % 4], width=2)
    x = px + min(t, end_t) / end_t * pw
    draw.line((x, py, x, py + ph), fill=(230, 230, 235))
    # Legend and current errors.
    y = py + ph + 60
    for i, d in enumerate(drones):
        e = err_at(d, t) if t <= d["tc"][-1] else None
        met = sum(1 for m in meetings if m["t"] <= t and i in (m["i"], m["j"]))
        draw.rectangle((x0, y + 4, x0 + 14, y + 18), fill=COLOURS[i % 4])
        text = f"drone {i + 1}   error {e:.2f} m" if e is not None else f"drone {i + 1}   landed"
        draw.text((x0 + 24, y), text + f"   meetings {met}", font=FONT, fill=(225, 225, 230))
        y += 30
    if recent is not None:
        m = recent
        y += 14
        draw.text((x0, y), f"{m['t']:.1f} s: drone {m['i'] + 1} matched drone {m['j'] + 1}'s",
                  font=FONT, fill=(255, 255, 255))
        draw.text((x0, y + 28), f"frame from {m['from']} s ({m['inliers']} inliers)",
                  font=FONT, fill=(255, 255, 255))
        draw.text((x0, y + 56), f"its error {m['before']:.2f} m -> {m['after']:.2f} m",
                  font=FONT, fill=(255, 120, 110))
    draw.text((x0, H - 34), f"t = {t:5.1f} s", font=FONT, fill=(200, 200, 210))


def render(t):
    img = Image.new("RGB", (W, H), BG)
    draw = ImageDraw.Draw(img)
    centre, span = view_at(t)
    scale = MAP / span

    def to_px(p):
        q = (np.atleast_2d(p) - centre) * scale
        return np.column_stack([MAP / 2 + q[:, 0], MAP / 2 + q[:, 1]])

    pixels = np.asarray(img).copy()
    r = 1 if scale < 20 else 3
    for pts, _ in pts_all:
        if not len(pts):
            continue
        q = to_px(pts).astype(int)
        for dx in range(r):
            for dy in range(r):
                x, y = q[:, 0] + dx, q[:, 1] + dy
                ok = (x >= 0) & (x < MAP) & (y >= 0) & (y < H)
                pixels[y[ok], x[ok]] = (78, 84, 98)
    img = Image.fromarray(pixels)
    draw = ImageDraw.Draw(img)
    recent = None
    for m in meetings:
        if m["t"] <= t:
            recent = m if t - m["t"] < 12 else recent
    for i, d in enumerate(drones):
        c = COLOURS[i % 4]
        st = d["tt"] <= t
        if st.sum() >= 2:
            q = to_px(d["truth"][st])
            step = max(1, len(q) // 1500)
            draw.line([tuple(p) for p in q[::step]] + [tuple(q[-1])],
                      fill=tuple(v // 3 + 30 for v in c), width=2 if scale < 20 else 3)
        se = d["tc"] <= t
        if se.sum() >= 2:
            q = to_px(d["est"][se])
            if scale >= 20:
                # Zoomed: the recent estimate, point by point, so its jumps show.
                keep = d["tc"][se] >= t - 8
                q = q[keep]
                for p in q:
                    draw.ellipse((p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2), fill=c)
            else:
                step = max(1, len(q) // 1500)
                draw.line([tuple(p) for p in q[::step]] + [tuple(q[-1])], fill=c, width=2)
        if t <= d["tc"][-1] and t >= d["tc"][0]:
            e = to_px(d["est"][np.searchsorted(d["tc"], t).clip(0, len(d["tc"]) - 1)])[0]
            g = to_px(d["truth"][np.searchsorted(d["tt"], t).clip(0, len(d["tt"]) - 1)])[0]
            draw.line((e[0], e[1], g[0], g[1]), fill=(255, 70, 60), width=3)
            draw.ellipse((g[0] - 6, g[1] - 6, g[0] + 6, g[1] + 6), outline=(240, 240, 240), width=2)
            draw.ellipse((e[0] - 7, e[1] - 7, e[0] + 7, e[1] + 7), fill=c, outline=(0, 0, 0))
            draw.text((e[0] + 10, e[1] - 22), f"{i + 1}", font=FONT, fill=c)
    # A meeting: a ring on the matched drone and a link to the frame's owner;
    # zoomed, where its estimate was just before and the jump it made.
    for m in focus:
        age = t - m["t"]
        if 0 <= age <= args.after + 1.0 and scale >= 20:
            d = drones[m["i"]]
            c = COLOURS[m["i"] % 4]
            i0 = np.searchsorted(d["tc"], m["t"] - 0.3).clip(0, len(d["tc"]) - 1)
            i1 = np.searchsorted(d["tc"], m["t"] + 1.0).clip(0, len(d["tc"]) - 1)
            g0 = d["truth"][np.searchsorted(d["tt"], d["tc"][i0]).clip(0, len(d["tt"]) - 1)]
            g1 = d["truth"][np.searchsorted(d["tt"], d["tc"][i1]).clip(0, len(d["tt"]) - 1)]
            # The jump, on the truth's own motion over that second.
            a = to_px(d["est"][i0])[0]
            b = to_px(d["est"][i1] - (g1 - g0))[0]
            g = to_px(g0)[0]
            draw.ellipse((a[0] - 9, a[1] - 9, a[0] + 9, a[1] + 9), outline=c, width=3)
            draw.ellipse((g[0] - 6, g[1] - 6, g[0] + 6, g[1] + 6), outline=(240, 240, 240), width=2)
            draw.line((a[0], a[1], b[0], b[1]), fill=(255, 255, 255), width=3)
            ang = math.atan2(b[1] - a[1], b[0] - a[0])
            for s in (2.6, -2.6):
                draw.line((b[0], b[1], b[0] + 14 * math.cos(ang + s), b[1] + 14 * math.sin(ang + s)),
                          fill=(255, 255, 255), width=3)
            draw.text((a[0] + 14, a[1] + 6), f"before: {m['before']:.2f} m off",
                      font=FONT, fill=c)
            draw.text((g[0] + 14, g[1] - 30), "truth", font=FONT, fill=(240, 240, 240))
    for m in meetings:
        age = t - m["t"]
        if 0 <= age < 2.5:
            d, o = drones[m["i"]], drones[m["j"]]
            a = to_px(d["truth"][np.searchsorted(d["tt"], m["t"]).clip(0, len(d["tt"]) - 1)])[0]
            b = to_px(o["truth"][np.searchsorted(o["tt"], m["t"]).clip(0, len(o["tt"]) - 1)])[0]
            rr = 12 + 40 * age
            fade = int(255 * (1 - age / 2.5))
            draw.ellipse((a[0] - rr, a[1] - rr, a[0] + rr, a[1] + rr),
                         outline=(fade, fade, 255), width=3)
            draw.line((a[0], a[1], b[0], b[1]), fill=(fade // 2, fade // 2, fade), width=2)
    # Scale bar.
    bar = 10 ** math.floor(math.log10(span / 4))
    for f in (5, 2):
        if f * bar <= span / 4:
            bar *= f
            break
    draw.line((20, MAP - 30, 20 + bar * scale, MAP - 30), fill=(220, 220, 225), width=3)
    draw.text((20, MAP - 56), f"{bar:g} m", font=SMALL, fill=(220, 220, 225))
    draw.text((20, 16), "true path (faint)  estimate (bright)  error (red)",
              font=SMALL, fill=(170, 175, 185))
    draw.line((MAP, 0, MAP, H), fill=(50, 54, 62), width=2)
    plot_panel(img, t, recent)
    return img


with tempfile.TemporaryDirectory() as tmp:
    for n, t in enumerate(times):
        render(t).save(os.path.join(tmp, f"{n:05d}.png"))
    last = render(end_t)
    for n in range(len(times), len(times) + int(2 * args.fps)):
        last.save(os.path.join(tmp, f"{n:05d}.png"))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps),
                    "-i", os.path.join(tmp, "%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                    "-crf", "23", "-movflags", "+faststart", args.out], check=True)
still = max(focus or meetings or [{"t": end_t}], key=lambda m: m.get("before", 0) - m.get("after", 0))
render(min(end_t, still["t"] + 1.5)).save(os.path.splitext(args.out)[0] + ".png")
print(f"wrote {args.out} ({len(times)} frames, {len(meetings)} meetings, {len(focus)} zoomed)")
