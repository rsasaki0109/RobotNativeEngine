#!/usr/bin/env python3
"""MP4 of example 165 `--city --drones N --meet` in 3D: drones correcting
each other over Shibuya.

Input is the run's `DIR` (`DIR/droneN/gt.tum`,
`DIR/droneN/slam/trajectory_{causal,truth}.tum` and, for the matched
pictures, `DIR/droneN/preview_rgb/cam0`) and the run's log (the example's
standard output), whose "met drone J's frame" lines give the meetings.

The city is drawn by example 165 itself (`--render-views`): PLATEAU's
buildings with their photos and the drones, from a camera this tool
moves. Over it, each drone's true path is pale and its estimate (the pose
it steered on) bright, with the error between them in red; behind a
building a line goes on dimmed. The view turns slowly over the whole
flight; around each meeting that moved an estimate by `--min-jump` or
more it flies down to the drone and the clock slows, so the estimate can
be seen jumping back onto the truth, with the frame that was matched drawn
where the other drone took it. On the right: each drone's error against
time, the meetings, and at a meeting the two camera images matched.

A drone's estimate is put on the city as its true pose plus its error:
each VIO world is x forward, y left, z up from its pad, and every pad
faces RNE's +x.

Usage:
  aerial_meet_3d.py DIR RUN.log OUT.mp4 --city target/plateau/tokyo23_1k
      [--example target/release/examples/165_aerial_active_slam]
      [--fps 20] [--speed 10] [--slow 1.5] [--before 5] [--after 5] [--zoom 14]
"""

import argparse
import glob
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
parser.add_argument("--city", required=True, help="the PLATEAU directory the run flew over")
parser.add_argument("--example", default="target/release/examples/165_aerial_active_slam")
parser.add_argument("--fov", type=float, default=0.75, help="the view's vertical field of view (rad)")
parser.add_argument("--fps", type=float, default=20)
parser.add_argument("--speed", type=float, default=10, help="seconds of flight per second of video")
parser.add_argument("--slow", type=float, default=1.5, help="the same around a meeting")
parser.add_argument("--before", type=float, default=5, help="seconds slowed before a meeting")
parser.add_argument("--after", type=float, default=5, help="and after it")
parser.add_argument("--ramp", type=float, default=4, help="seconds of flight the camera takes to fly in or out")
parser.add_argument("--zoom", type=float, default=14, help="the camera's distance from the drone at a meeting (m)")
parser.add_argument("--min-jump", type=float, default=0.25,
                    help="fly in only on meetings that moved the estimate this far (m)")
parser.add_argument("--end", type=float, default=0, help="stop at this flight time (testing)")
parser.add_argument("--still", type=float, nargs="+", default=[],
                    help="only draw these flight times, as OUT-<t>.png (testing)")
args = parser.parse_args()

OUT_W, OUT_H = 1280, 720
VIEW_W, VIEW_H = 860, 720
COLOURS = [(255, 196, 40), (90, 220, 120), (255, 90, 200), (120, 170, 255)]
FOCAL = VIEW_H / 2 / math.tan(args.fov / 2)
PITCH_RAD = 0.35  # example 165's camera, down from the body's x
try:
    FONT = ImageFont.truetype("DejaVuSans.ttf", 18)
    SMALL = ImageFont.truetype("DejaVuSans.ttf", 14)
    BIG = ImageFont.truetype("DejaVuSans-Bold.ttf", 21)
except OSError:
    FONT = SMALL = BIG = ImageFont.load_default()

# The VIO world (x forward, y left, z up) in RNE's (x forward, y up, z right).
VIO_TO_WORLD = np.array([[1.0, 0, 0], [0, 0, 1.0], [0, -1.0, 0]])


def qmat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_q(m):
    t = np.trace(m)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return np.array([(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s])
    i = int(np.argmax(np.diag(m)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k]) * 2
    q = np.zeros(4)
    q[i] = 0.25 * s
    q[j] = (m[j, i] + m[i, j]) / s
    q[k] = (m[k, i] + m[i, k]) / s
    q[3] = (m[k, j] - m[j, k]) / s
    return q


def at(times, values, t):
    return values[np.searchsorted(times, t).clip(0, len(times) - 1)]


runs = sorted(glob.glob(os.path.join(args.dir, "drone*")), key=lambda p: int(p.split("drone")[-1]))
if not runs:
    raise SystemExit(f"no drone1 in {args.dir}")
drones = []
for run in runs:
    g = np.loadtxt(os.path.join(run, "gt.tum"), comments="#")
    tt = np.loadtxt(os.path.join(run, "slam", "trajectory_truth.tum"), comments="#")
    tc = np.loadtxt(os.path.join(run, "slam", "trajectory_causal.tum"), comments="#")
    tg = g[:, 0] * 1e-9
    truth_v = tt[:, 1:4][np.searchsorted(tt[:, 0], tc[:, 0]).clip(0, len(tt) - 1)]
    off = (tc[:, 1:4] - truth_v) @ VIO_TO_WORLD.T
    gc = g[np.searchsorted(tg, tc[:, 0]).clip(0, len(tg) - 1), 1:4]
    drones.append({"run": run, "tg": tg, "truth": g[:, 1:4], "q": g[:, 4:8], "tc": tc[:, 0],
                   "est": gc + off, "err": np.linalg.norm(off, axis=1)})


def err_at(d, t):
    return float(at(d["tc"], d["err"], t))


def image_at(d, t):
    names = d.setdefault("images", sorted(
        int(os.path.basename(p)[:-4]) for p in glob.glob(os.path.join(d["run"], "preview_rgb/cam0/*.png"))))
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

# ---- The camera (RNE world, Y up): a slow turn, flying down at each meeting. ----
allp = np.vstack([d["truth"] for d in drones])
lo, hi = allp.min(0), allp.max(0)
CENTRE = np.array([(lo[0] + hi[0]) / 2, lo[1] + 5.0, (lo[2] + hi[2]) / 2])
SPAN = max(hi[0] - lo[0], hi[2] - lo[2]) + 40.0
FAR = 0.62 * SPAN / math.tan(args.fov / 2) * VIEW_H / VIEW_W + 20.0
EL_FAR, EL_NEAR = math.radians(50), math.radians(32)


def ease(x):
    return 0.5 - 0.5 * math.cos(math.pi * min(1.0, max(0.0, x)))


def view_at(t):
    """The camera's position and its rows: right, down, forward (world)."""
    az = -2.3 + 0.35 * 2 * math.pi * t / end_t
    target, dist, el = CENTRE, FAR, EL_FAR
    for m in focus:
        a, b = m["t"] - args.before, m["t"] + args.after
        if a - args.ramp <= t <= b + args.ramp:
            w = ease(min((t - (a - args.ramp)) / args.ramp, ((b + args.ramp) - t) / args.ramp))
            d = drones[m["i"]]
            near = at(d["tg"], d["truth"], np.clip(np.linspace(t - 1, t + 1, 9), 0, None)).mean(0)
            target = (1 - w) * CENTRE + w * near
            dist = math.exp((1 - w) * math.log(FAR) + w * math.log(args.zoom))
            el = (1 - w) * EL_FAR + w * EL_NEAR
            az += w * 0.5 * (t - m["t"]) / (args.before + args.after)
    eye = target + dist * np.array([math.cos(el) * math.cos(az), math.sin(el), math.cos(el) * math.sin(az)])
    fwd = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(fwd, [0, 1.0, 0])
    right /= np.linalg.norm(right)
    return eye, np.stack([right, np.cross(fwd, right), fwd])


def project(R, eye, P):
    C = (np.atleast_2d(P) - eye) @ R.T
    z = C[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.column_stack([C[:, 0] / z * FOCAL + VIEW_W / 2, C[:, 1] / z * FOCAL + VIEW_H / 2]), z


def body_cam(q):
    """Example 165's cam0 rotation in the world, for a body at q (x, y, z, w)."""
    def rz(a):
        return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])

    def ry(a):
        return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    return qmat(q) @ rz(-PITCH_RAD) @ ry(-math.pi / 2)


times = []
t = 0.0
while t <= end_t:
    times.append(t)
    near = any(m["t"] - args.before - args.ramp <= t <= m["t"] + args.after + args.ramp for m in focus)
    t += (args.slow if near else args.speed) / args.fps
if args.still:
    times = list(args.still)
draw_times = times + [end_t]
print(f"{len(draw_times)} views to render")

tmp = tempfile.mkdtemp(prefix="meet3d_")
lines = [f"{VIEW_W} {VIEW_H} {args.fov} 600"]
for t in draw_times:
    eye, R = view_at(t)
    # The renderer's camera looks down its -Z with +Y up.
    q = mat_q(np.column_stack([R[0], -R[1], -R[2]]))
    parts = [*eye, *q, t]
    for d in drones:
        if d["tg"][0] <= t <= d["tg"][-1]:
            parts += [*at(d["tg"], d["truth"], t), *at(d["tg"], d["q"], t)]
    lines.append(" ".join(f"{v:.6f}" for v in parts))
with open(os.path.join(tmp, "poses.txt"), "w") as f:
    f.write("\n".join(lines) + "\n")
subprocess.run([args.example, "--city", args.city, "--render-views", os.path.join(tmp, "poses.txt"),
                os.path.join(tmp, "views")], check=True)


def visible(q, z, depth):
    x, y = np.round(q[:, 0]).astype(int), np.round(q[:, 1]).astype(int)
    inside = (z > 0.2) & (x >= 0) & (x < VIEW_W) & (y >= 0) & (y < VIEW_H)
    ok = inside.copy()
    dd = depth[y[inside], x[inside]]
    ok[inside] = ~np.isfinite(dd) | (dd <= 0) | (z[inside] <= dd + 1.0)
    return ok


def dim(c):
    return tuple(int(0.4 * v + 0.6 * b) for v, b in zip(c, (60, 62, 70)))


def polyline(draw, R, eye, depth, P, fill, width):
    """Behind a building the line goes on, dimmed and thinner."""
    q, z = project(R, eye, P)
    ok = visible(q, z, depth)
    run, run_ok = [], None

    def flush():
        if len(run) > 1:
            draw.line(run, fill=fill if run_ok else dim(fill), width=width if run_ok else 1)
    for p, good, front in zip(q, ok, z > 0.2):
        if not front:
            flush()
            run, run_ok = [], None
            continue
        if run_ok is not None and good != run_ok:
            flush()
            run = run[-1:]
        run.append(tuple(p))
        run_ok = good
    flush()


def frustum(draw, R, eye, centre, rot, fill, far, width=2):
    w, h = 640, 480
    f = h / 2 / math.tan(0.6)
    corners = [centre + rot @ np.array([(u - w / 2) / f * far, -(v - h / 2) / f * far, -far])
               for u, v in ((0, 0), (w, 0), (w, h), (0, h))]
    q, z = project(R, eye, np.array([centre] + corners))
    if (z <= 0.2).any():
        return
    q = [tuple(p) for p in q]
    for k in range(4):
        draw.line([q[0], q[1 + k]], fill=fill, width=width)
        draw.line([q[1 + k], q[1 + (k + 1) % 4]], fill=fill, width=width)


def render_view(n, t):
    eye, R = view_at(t)
    out = Image.open(os.path.join(tmp, "views", f"{n}.png")).convert("RGB")
    depth = np.fromfile(os.path.join(tmp, "views", f"{n}.depth"), "<f4").reshape(VIEW_H, VIEW_W)
    draw = ImageDraw.Draw(out)
    close = np.linalg.norm(eye - CENTRE) < 0.5 * FAR
    for i, d in enumerate(drones):
        c = COLOURS[i % 4]
        st = (d["tg"] <= t) & ((d["tg"] >= t - 8) if close else True)
        if st.sum() >= 2:
            P = d["truth"][st][:: max(1, st.sum() // 1500)]
            polyline(draw, R, eye, depth, P, tuple(min(255, v // 2 + 90) for v in c), 2)
        se = d["tc"] <= t
        if se.sum() >= 2:
            if close:
                P = d["est"][se & (d["tc"] >= t - 8)]
                q, z = project(R, eye, P)
                for p in q[z > 0.2]:
                    draw.ellipse((p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2), fill=c)
            else:
                P = d["est"][se][:: max(1, se.sum() // 1500)]
                polyline(draw, R, eye, depth, P, c, 3)
        if d["tc"][0] <= t <= d["tc"][-1]:
            e = at(d["tc"], d["est"], t)
            g = at(d["tg"], d["truth"], t)
            q, z = project(R, eye, np.array([e, g]))
            if (z > 0.2).all():
                (ex, ey), (gx, gy) = q
                draw.line((ex, ey, gx, gy), fill=(255, 60, 50), width=3)
                draw.ellipse((gx - 6, gy - 6, gx + 6, gy + 6), outline=(250, 250, 250), width=2)
                draw.ellipse((ex - 7, ey - 7, ex + 7, ey + 7), fill=c, outline=(0, 0, 0))
                draw.text((ex + 10, ey - 24), f"{i + 1}", font=FONT, fill=c, stroke_width=2,
                          stroke_fill=(0, 0, 0))
    for m in meetings:
        age = t - m["t"]
        if not 0 <= age <= args.after + 1.0:
            continue
        d, o = drones[m["i"]], drones[m["j"]]
        c, co = COLOURS[m["i"] % 4], COLOURS[m["j"] % 4]
        # Where the other drone took the frame that was matched.
        kc = at(o["tg"], o["truth"], m["from"])
        frustum(draw, R, eye, kc, body_cam(at(o["tg"], o["q"], m["from"])), co,
                1.2 if close else 10.0, 1 if close else 2)
        g = at(d["tg"], d["truth"], t)
        q, z = project(R, eye, np.array([g, kc]))
        if (z > 0.2).all():
            fade = max(0.0, 1 - age / (args.after + 1.0))
            draw.line([tuple(q[0]), tuple(q[1])], fill=tuple(int(90 + 165 * fade) for _ in range(3)), width=2)
            draw.text((q[1][0] + 8, q[1][1] + 6), f"drone {m['j'] + 1}'s frame from {m['from']} s",
                      font=SMALL, fill=co, stroke_width=2, stroke_fill=(0, 0, 0))
        if m["focus"] and close and age <= args.after:
            i0 = np.searchsorted(d["tc"], m["t"] - 0.3).clip(0, len(d["tc"]) - 1)
            i1 = np.searchsorted(d["tc"], m["t"] + 1.0).clip(0, len(d["tc"]) - 1)
            g0 = at(d["tg"], d["truth"], d["tc"][i0])
            g1 = at(d["tg"], d["truth"], d["tc"][i1])
            # The jump, carried along with the drone since.
            q, z = project(R, eye, np.array([d["est"][i0] + (g - g0), d["est"][i1] - (g1 - g0) + (g - g0)]))
            if (z > 0.2).all():
                (ax, ay), (bx, by) = q
                draw.ellipse((ax - 10, ay - 10, ax + 10, ay + 10), outline=c, width=3)
                draw.line((ax, ay, bx, by), fill=(255, 255, 255), width=3)
                ang = math.atan2(by - ay, bx - ax)
                for s in (2.6, -2.6):
                    draw.line((bx, by, bx + 14 * math.cos(ang + s), by + 14 * math.sin(ang + s)),
                              fill=(255, 255, 255), width=3)
                draw.text((ax + 14, ay + 8), f"before: {m['before']:.2f} m off", font=FONT, fill=c,
                          stroke_width=2, stroke_fill=(0, 0, 0))
    draw.text((14, 12), "true path (pale)   estimate (bright)   error (red)", font=SMALL,
              fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    draw.text((14, VIEW_H - 26), "Shibuya, Dogenzaka: PLATEAU LOD2 buildings (CC BY 4.0)", font=SMALL,
              fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    return out


def panel(img, t):
    draw = ImageDraw.Draw(img)
    x0 = VIEW_W + 24
    draw.line((VIEW_W, 0, VIEW_W, OUT_H), fill=(50, 54, 62), width=2)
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
        th = tw * 3 // 4
        for k, (dd, tt, label) in enumerate(((drones[m["i"]], m["t"], f"drone {m['i'] + 1} now"),
                                            (drones[m["j"]], m["from"], f"drone {m['j'] + 1} at {m['from']} s"))):
            im = image_at(dd, tt)
            if im is not None:
                img.paste(im.resize((tw, th)), (x0 + k * (tw + 8), y + 20))
                draw.rectangle((x0 + k * (tw + 8), y + 20, x0 + k * (tw + 8) + tw, y + 20 + th),
                               outline=COLOURS[(m["i"] if k == 0 else m["j"]) % 4], width=2)
            draw.text((x0 + k * (tw + 8), y), label, font=SMALL, fill=(200, 200, 210))
    draw.text((x0, OUT_H - 30), f"t = {t:5.1f} s", font=FONT, fill=(200, 200, 210))


def frame(n, t):
    img = Image.new("RGB", (OUT_W, OUT_H), (10, 11, 15))
    img.paste(render_view(n, t), (0, 0))
    panel(img, t)
    return img


if args.still:
    for n, t in enumerate(times):
        frame(n, t).save(f"{os.path.splitext(args.out)[0]}-{t:g}.png")
    raise SystemExit(0)
frames_dir = os.path.join(tmp, "frames")
os.makedirs(frames_dir)
for n, t in enumerate(times):
    frame(n, t).save(os.path.join(frames_dir, f"{n:05d}.png"))
last = frame(len(times), end_t)
for n in range(len(times), len(times) + int(2 * args.fps)):
    last.save(os.path.join(frames_dir, f"{n:05d}.png"))
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps),
                "-i", os.path.join(frames_dir, "%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p",
                "-crf", "32", "-preset", "slow", "-movflags", "+faststart", args.out], check=True)
still = max(focus or meetings or [{"t": end_t}], key=lambda m: m.get("before", 0) - m.get("after", 0))
k = int(np.argmin(np.abs(np.array(times) - (still["t"] + 1.5))))
frame(k, times[k]).save(os.path.splitext(args.out)[0] + ".png")
print(f"wrote {args.out} ({len(times)} frames, {len(meetings)} meetings, {len(focus)} flown in on)")
