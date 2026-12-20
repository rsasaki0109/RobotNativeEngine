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
parser.add_argument("--map", action="store_true",
                    help="show the SLAM: each drone's landmarks and keyframes as they are made, over a "
                         "faint city, and its camera with the landmarks it tracks")
parser.add_argument("--still", type=float, nargs="+", default=[],
                    help="only draw these flight times, as OUT-<t>.png (testing)")
args = parser.parse_args()

OUT_W, OUT_H = 1280, 720
VIEW_W, VIEW_H = (950 if args.map else 860), 720
FEED_W, FEED_H = 320, 240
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
                   "est": gc + off, "err": np.linalg.norm(off, axis=1), "pad": g[0, 1:4],
                   "causal": tc[:, 1:4]})


def load_map(d):
    """The drone's visloc-rs map (`map/sparse`, COLMAP text, and `map/images.csv`):
    its cam0 keyframes (time, centre, rotation, tracked pixels) and landmarks
    (position, first seen), put on the city. The map's world is VIO's up to a
    yaw and a shift (its gauge), fitted on the first 30 s of keyframes to the
    estimate the drone steered on; the pad then places that on the city."""
    base = os.path.join(d["run"], "map")
    stamp = {}
    with open(os.path.join(base, "images.csv")) as f:
        next(f)
        for line in f:
            v = line.split(",")
            stamp[int(v[0])] = int(v[3]) * 1e-9
    rows = [ln for ln in open(os.path.join(base, "sparse", "images.txt")) if not ln.startswith("#")]
    kfs = []
    for head, obs in zip(rows[0::2], rows[1::2]):
        v = head.split()
        if v[8] != "1":
            continue
        qw, qx, qy, qz = map(float, v[1:5])
        r = qmat((qx, qy, qz, qw))
        o = np.array(obs.split(), float).reshape(-1, 3)
        kfs.append((stamp[int(v[0])], -r.T @ np.array(list(map(float, v[5:8]))), r.T,
                    o[o[:, 2] >= 0][:, :2], v[9]))
    kfs.sort(key=lambda k: k[0])
    pts, first = [], []
    for line in open(os.path.join(base, "sparse", "points3D.txt")):
        if line.startswith("#"):
            continue
        v = line.split()
        ids = [int(i) for i in v[8::2]]
        seen = [stamp[i] for i in ids if i in stamp]
        if len(ids) >= 2 and seen:
            pts.append([float(x) for x in v[1:4]])
            first.append(min(seen))
    kt = np.array([k[0] for k in kfs])
    kc = np.array([k[1] for k in kfs])
    sel = kt <= 30.0
    target = at(d["tc"], d["causal"], kt[sel])
    a, b = kc[sel, :2], target[:, :2]
    ma, mb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ma).T @ (b - mb))
    r2 = (u @ vt).T
    if np.linalg.det(r2) < 0:
        vt[-1] *= -1
        r2 = (u @ vt).T
    rot = np.eye(3)
    rot[:2, :2] = r2
    shift = np.append(mb - r2 @ ma, (target[:, 2] - kc[sel, 2]).mean())
    to_world = VIO_TO_WORLD @ rot

    def place(p):
        return d["pad"] + (np.atleast_2d(p) @ rot.T + shift) @ VIO_TO_WORLD.T
    d["kf_t"] = kt
    d["kf_c"] = place(kc)
    d["kf_r"] = [to_world @ k[2] for k in kfs]
    d["kf_px"] = [k[3] for k in kfs]
    d["kf_name"] = [k[4] for k in kfs]
    order = np.argsort(first)
    d["lm"] = place(np.array(pts))[order] if pts else np.zeros((0, 3))
    d["lm_t"] = np.array(first)[order]


if args.map:
    for d in drones:
        load_map(d)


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


def kf_frustum(draw, R, eye, centre, rot, fill, far, width=1):
    """A keyframe's camera (COLMAP's: z forward, y down)."""
    w, h, f = 640, 480, 350.8
    corners = [centre + rot @ np.array([(u - w / 2) / f * far, (v - h / 2) / f * far, far])
               for u, v in ((0, 0), (w, 0), (w, h), (0, h))]
    q, z = project(R, eye, np.array([centre] + corners))
    if (z <= 0.2).any():
        return
    q = [tuple(p) for p in q]
    for k in range(4):
        draw.line([q[0], q[1 + k]], fill=fill, width=width)
        draw.line([q[1 + k], q[1 + (k + 1) % 4]], fill=fill, width=width)


def render_map_view(n, t):
    """The SLAM: the city faint, each drone's landmarks as they are first
    seen (the newest bright), its keyframes, its estimate and the truth."""
    eye, R = view_at(t)
    city = np.asarray(Image.open(os.path.join(tmp, "views", f"{n}.png")).convert("RGB"), np.float32)
    img = 0.22 * city + 0.78 * np.array([12, 14, 20], np.float32)
    close = np.linalg.norm(eye - CENTRE) < 0.5 * FAR
    splat = 3 if close else 2
    layers = []
    for i, d in enumerate(drones):
        k = int(np.searchsorted(d["lm_t"], t, side="right"))
        if not k:
            continue
        P = d["lm"][:k]
        age = t - d["lm_t"][:k]
        c = np.array(COLOURS[i % 4], np.float32)
        fresh = np.clip(1 - age / 4.0, 0, 1)[:, None]
        col = (0.55 * c + 0.1 * 255) * (1 - fresh) + (0.5 * c + 0.5 * 255) * fresh
        layers.append((P, col))
    if layers:
        P = np.vstack([p for p, _ in layers])
        col = np.vstack([c for _, c in layers])
        q, z = project(R, eye, P)
        ok = (z > 0.5) & (q[:, 0] >= 0) & (q[:, 0] < VIEW_W - splat) & (q[:, 1] >= 0) & (q[:, 1] < VIEW_H - splat)
        q, z, col = q[ok], z[ok], col[ok]
        order = np.argsort(-z)
        x, y, col = q[order, 0].astype(int), q[order, 1].astype(int), col[order]
        for dx in range(splat):
            for dy in range(splat):
                img[y + dy, x + dx] = col
    out = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(out)
    for i, d in enumerate(drones):
        c = COLOURS[i % 4]
        kn = int(np.searchsorted(d["kf_t"], t, side="right"))
        step = 4 if close else 6
        for j in range(0, kn, step):
            kf_frustum(draw, R, eye, d["kf_c"][j], d["kf_r"][j], tuple(v // 2 + 20 for v in c),
                       0.3 if close else 2.0)
        if kn:
            kf_frustum(draw, R, eye, d["kf_c"][kn - 1], d["kf_r"][kn - 1], (255, 255, 255),
                       1.2 if close else 5.0, 2)
        st = d["tg"] <= t
        if st.sum() >= 2:
            q, z = project(R, eye, d["truth"][st][:: max(1, st.sum() // 1500)])
            pts = [tuple(p) for p, zz in zip(q, z) if zz > 0.2]
            if len(pts) > 1:
                draw.line(pts, fill=tuple(v // 3 + 40 for v in c), width=1)
        if d["tc"][0] <= t <= d["tc"][-1]:
            e = at(d["tc"], d["est"], t)
            g = at(d["tg"], d["truth"], t)
            q, z = project(R, eye, np.array([e, g]))
            if (z > 0.2).all():
                (ex, ey), (gx, gy) = q
                draw.line((ex, ey, gx, gy), fill=(255, 60, 50), width=3)
                draw.ellipse((gx - 5, gy - 5, gx + 5, gy + 5), outline=(250, 250, 250), width=2)
                draw.ellipse((ex - 7, ey - 7, ex + 7, ey + 7), fill=c, outline=(0, 0, 0))
                draw.text((ex + 10, ey - 24), f"{i + 1}", font=FONT, fill=c, stroke_width=2,
                          stroke_fill=(0, 0, 0))
    recent = None
    for m in meetings:
        age = t - m["t"]
        if not 0 <= age <= args.after + 1.0:
            continue
        recent = m
        d, o = drones[m["i"]], drones[m["j"]]
        # The keyframe of the other drone's that was matched, and the link.
        j = int(np.argmin(np.abs(o["kf_t"] - m["from"])))
        kf_frustum(draw, R, eye, o["kf_c"][j], o["kf_r"][j], COLOURS[m["j"] % 4], 1.5 if close else 8.0, 3)
        g = at(d["tc"], d["est"], t)
        q, z = project(R, eye, np.array([g, o["kf_c"][j]]))
        if (z > 0.2).all():
            fade = max(0.0, 1 - age / (args.after + 1.0))
            draw.line([tuple(q[0]), tuple(q[1])], fill=tuple(int(90 + 165 * fade) for _ in range(3)), width=3)
    draw.text((14, 12), "landmarks (newest bright) and keyframes each drone's visual SLAM made, in its colour",
              font=SMALL, fill=(235, 235, 240), stroke_width=2, stroke_fill=(0, 0, 0))
    draw.text((14, 32), "estimate (dot), truth (ring), error (red); the city is faint, for reference",
              font=SMALL, fill=(190, 196, 210), stroke_width=2, stroke_fill=(0, 0, 0))
    if recent is not None:
        m = recent
        draw.text((14, VIEW_H - 84), f"{m['t']:.1f} s: drone {m['i'] + 1} matched drone {m['j'] + 1}'s "
                  f"keyframe from {m['from']} s ({m['inliers']} inliers)", font=FONT, fill=(255, 255, 255),
                  stroke_width=2, stroke_fill=(0, 0, 0))
        draw.text((14, VIEW_H - 58), f"its error {m['before']:.2f} m -> {m['after']:.2f} m", font=FONT,
                  fill=(255, 120, 110), stroke_width=2, stroke_fill=(0, 0, 0))
    draw.text((14, VIEW_H - 28), f"t = {t:5.1f} s", font=FONT, fill=(230, 230, 235), stroke_width=2,
              stroke_fill=(0, 0, 0))
    return out


def feeds(img, t):
    """Each drone's cam0 at its latest keyframe, with the landmarks it tracks."""
    draw = ImageDraw.Draw(img)
    x0 = VIEW_W
    draw.rectangle((x0, 0, OUT_W, OUT_H), fill=(10, 11, 15))
    for i, d in enumerate(drones):
        y0 = i * FEED_H
        c = COLOURS[i % 4]
        kn = made = int(np.searchsorted(d["kf_t"], t, side="right"))
        # The latest keyframe that tracked something, within a second.
        while kn > 1 and not len(d["kf_px"][kn - 1]) and t - d["kf_t"][kn - 2] < 1.0:
            kn -= 1
        if kn:
            kt = d["kf_t"][kn - 1]
            path = os.path.join(d["run"], "mav0", "cam0", "data", f"{int(round(kt * 1e9))}.png")
            if os.path.exists(path):
                im = Image.open(path).convert("RGB").resize((FEED_W, FEED_H))
                img.paste(im, (x0 + 5, y0))
            sx, sy = FEED_W / 640, FEED_H / 480
            for px, py in d["kf_px"][kn - 1]:
                x, y = x0 + 5 + px * sx, y0 + py * sy
                draw.ellipse((x - 2.5, y - 2.5, x + 2.5, y + 2.5), outline=c, width=1)
        draw.rectangle((x0 + 5, y0, x0 + 5 + FEED_W - 1, y0 + FEED_H - 1), outline=c, width=2)
        nl = int(np.searchsorted(d["lm_t"], t, side="right"))
        e = err_at(d, t) if t <= d["tc"][-1] else None
        lines = [f"drone {i + 1}", f"{made} keyframes  {nl:,} landmarks",
                 f"tracking {len(d['kf_px'][kn - 1]) if kn else 0}"
                 + (f"   error {e:.2f} m" if e is not None else "   landed")]
        for k, text in enumerate(lines):
            draw.text((x0 + 12, y0 + 6 + 18 * k), text, font=SMALL if k else FONT, fill=c if not k else
                      (240, 240, 245), stroke_width=2, stroke_fill=(0, 0, 0))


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
    if args.map:
        img.paste(render_map_view(n, t), (0, 0))
        feeds(img, t)
    else:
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
