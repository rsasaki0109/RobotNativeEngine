#!/usr/bin/env python3
"""Solve every drone of an example 165 `--drones N --meet` run together,
in 6 DoF, after the flight.

In flight each drone's visloc-rs pose graph is 4 DoF (x, y, z, yaw) and
holds only its own loops and the meetings it made; the mapper's bundle
adjustment at the end is 6 DoF but has no meetings and a free gauge. This
tool joins them in one pose graph over all drones:

- nodes: each drone's mapper keyframes (`slam/trajectory_online_kf.tum`);
- odometry: consecutive keyframes' relative pose from the adjustment;
- gauge: each drone's first keyframe where its VIO put it, moved by its
  pad's offset from drone 1's pad (the pads are known), and the keyframes
  of its first `--head` seconds where the drone's own estimate
  (`slam/trajectory_causal.tum`) put them;
- gravity: every keyframe's roll and pitch are the VIO's, which do not
  drift; the adjustment's do, for it has no gravity;
- meetings (`droneN/meetings.txt`, written by the example): the query
  camera in the peer camera's frame, between the keyframes at or before the
  two frames, with a Cauchy loss so a wrong match does little.

Nothing uses the truth. Writes `droneN/slam/trajectory_joint.tum`: every
VIO frame moved with its keyframe, in the drone's own VIO world, like the
other trajectories there.

With `--check`, also places depth points (every 5th `preview_depth/cam0`
frame) at the estimated and the true poses and prints their mean and 90th
percentile distance for the estimate the drone steered on, the mapper
alone (its gauge fitted to that estimate over the first `--head` s) and
the joint solve.

Usage:
  aerial_joint_graph.py DIR [--head 30] [--no-meet] [--check]
"""
import argparse
import glob
import json
import os
import time

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.linalg import splu
from scipy.spatial.transform import Rotation as Rot


def load(path):
    d = np.loadtxt(path, comments="#")
    return d[:, 0], d[:, 1:4], d[:, 4:8]


def pose(p, q):
    m = np.eye(4)
    m[:3, :3] = Rot.from_quat(q).as_matrix()
    m[:3, 3] = p
    return m


def inv(m):
    r = np.eye(4)
    r[:3, :3] = m[:3, :3].T
    r[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return r


def calib(run):
    c = json.load(open(os.path.join(run, "visloc_calib.json")))["value0"]
    t = c["T_imu_cam"][0]
    return pose([t["px"], t["py"], t["pz"]], [t["qx"], t["qy"], t["qz"], t["qw"]]), c["intrinsics"][0]["intrinsics"]


def drones_of(root):
    runs = sorted(glob.glob(os.path.join(root, "drone*")), key=lambda p: int(p.split("drone")[-1]))
    p0 = np.loadtxt(os.path.join(runs[0], "gt.tum"), comments="#")[0, 1:4]
    drones, base = [], 0
    for run in runs:
        d = np.loadtxt(os.path.join(run, "gt.tum"), comments="#")[0, 1:4] - p0
        W_V = np.eye(4)
        W_V[:3, 3] = [d[0], -d[2], d[1]]  # RNE (x, y up, z) into VIO axes (x, y left, z up)
        kt, kp, kq = load(os.path.join(run, "slam", "trajectory_online_kf.tum"))
        vt, vp, vq = load(os.path.join(run, "slam", "trajectory_vio.tum"))
        kf = [pose(p, q) for p, q in zip(kp, kq)]
        vio = [pose(p, q) for p, q in zip(vp, vq)]
        vi = np.searchsorted(vt, kt).clip(0, len(vt) - 1)
        # Start from the mapper's keyframes moved onto the VIO at the first one.
        G = W_V @ vio[vi[0]] @ inv(kf[0])
        drones.append({"run": run, "W_V": W_V, "kt": kt, "kf": kf, "init": [G @ m for m in kf],
                       "vt": vt, "vio": vio, "vi": vi, "base": base})
        base += len(kt)
    return drones, base


def build(drones, args, T_IC):
    edges = []  # (a, b, T_a^-1 T_b, sigma_m, sigma_rad, robust)
    anchors = []  # (node, pose, sigma_m, sigma_rad)
    for d in drones:
        b = d["base"]
        for k in range(len(d["kt"]) - 1):
            edges.append((b + k, b + k + 1, inv(d["kf"][k]) @ d["kf"][k + 1],
                          args.odo_sigma, np.radians(args.odo_deg), False))
        anchors.append((b, d["W_V"] @ d["vio"][d["vi"][0]], 0.05, np.radians(0.5)))
        ct, cp, cq = load(os.path.join(d["run"], "slam", "trajectory_causal.tum"))
        ci = np.searchsorted(ct, d["kt"]).clip(0, len(ct) - 1)
        for k in range(1, len(d["kt"])):
            if d["kt"][k] - d["kt"][0] > args.head:
                break
            anchors.append((b + k, d["W_V"] @ pose(cp[ci[k]], cq[ci[k]]), 0.1, np.radians(1.0)))

    def attach(d, t):
        """The keyframe at or before t, and the body at t in its frame (by the VIO)."""
        k = max(0, int(np.searchsorted(d["kt"], t, side="right")) - 1)
        i = int(np.argmin(np.abs(d["vt"] - t)))
        return d["base"] + k, inv(d["vio"][d["vi"][k]]) @ d["vio"][i]

    meets = 0
    for d in drones if not args.no_meet else []:
        path = os.path.join(d["run"], "meetings.txt")
        if not os.path.exists(path):
            continue
        for line in open(path):
            v = line.split()
            if len(v) < 12:
                continue
            t_q, peer, t_p = int(v[0]) * 1e-9, int(v[1]) - 1, int(v[2]) * 1e-9
            pc_qc = pose([float(x) for x in v[3:6]], [float(x) for x in v[6:10]])
            a, A = attach(drones[peer], t_p)
            b, B = attach(d, t_q)
            edges.append((a, b, A @ T_IC @ pc_qc @ inv(T_IC) @ inv(B),
                          args.meet_sigma, np.radians(args.meet_deg), True))
            meets += 1
    return edges, anchors, meets


def hat(v):
    """The cross-product matrix of each row."""
    z = np.zeros(len(v))
    return np.stack([z, -v[:, 2], v[:, 1], v[:, 2], z, -v[:, 0], -v[:, 1], v[:, 0], z], 1).reshape(-1, 3, 3)


def turn(m):
    return m.transpose(0, 2, 1)


def solve(drones, n, edges, anchors, tilt_sigma):
    """Gauss-Newton to the bottom: an error that grows over a whole flight
    costs almost nothing, so a solver that stops when the cost barely falls
    leaves tenths of a metre in the map.

    Unknowns per keyframe: a turn in its own frame and a shift in the world."""
    a, b = np.array([e[0] for e in edges]), np.array([e[1] for e in edges])
    z = np.array([e[2] for e in edges])
    zr, zt = z[:, :3, :3], z[:, :3, 3]
    ew = 1.0 / np.array([[e[3]] * 3 + [e[4]] * 3 for e in edges])
    robust = np.array([e[5] for e in edges])
    an, am = np.array([k[0] for k in anchors]), np.array([k[1] for k in anchors])
    aw = 1.0 / np.array([[k[2]] * 3 + [k[3]] * 3 for k in anchors])
    # Gravity in each keyframe's body, by the VIO.
    up = np.array([d["vio"][i][2, :3] for d in drones for i in d["vi"]])
    init = np.array([m for d in drones for m in d["init"]])
    R, p = init[:, :3, :3], init[:, :3, 3]

    def entries(row, node, block):
        """Rows from `row` on, one block per entry, against the nodes' unknowns."""
        m, h, _ = block.shape
        rows = row + h * np.arange(m)[:, None, None] + np.arange(h)[None, :, None]
        cols = 6 * node[:, None, None] + np.arange(6)[None, None, :]
        return [np.broadcast_to(x, block.shape).ravel() for x in (rows, cols, block)]

    start, first, step = time.time(), None, np.inf
    for _ in range(100):
        # Edges: position in the first keyframe's frame, then rotation.
        d = np.einsum("nji,nj->ni", R[a], p[b] - p[a])
        turned = Rot.from_matrix(turn(zr) @ turn(R[a]) @ R[b]).as_rotvec()
        re = np.hstack([np.einsum("nji,nj->ni", zr, d - zt), turned]) * ew
        sq = (re ** 2).sum(1)  # Cauchy on the meetings, scale one sigma
        w = np.where(robust, 1.0 / np.sqrt(1.0 + sq), 1.0)[:, None]
        ja, jb = np.zeros((len(a), 6, 6)), np.zeros((len(a), 6, 6))
        jb[:, :3, 3:] = turn(zr) @ turn(R[a])
        ja[:, :3, 3:] = -jb[:, :3, 3:]
        ja[:, :3, :3] = turn(zr) @ hat(d)
        jb[:, 3:, :3] = np.eye(3) + 0.5 * hat(turned)
        ja[:, 3:, :3] = -jb[:, 3:, :3] @ turn(R[b]) @ R[a]
        # Anchors.
        at = np.einsum("nji,nj->ni", am[:, :3, :3], p[an] - am[:, :3, 3])
        ar = Rot.from_matrix(turn(am[:, :3, :3]) @ R[an]).as_rotvec()
        ra = np.hstack([at, ar]) * aw
        jn = np.zeros((len(an), 6, 6))
        jn[:, :3, 3:] = turn(am[:, :3, :3])
        jn[:, 3:, :3] = np.eye(3) + 0.5 * hat(ar)
        # Gravity.
        rg = (R[:, 2, :] - up) / tilt_sigma
        jg = np.zeros((n, 3, 6))
        jg[:, :, :3] = hat(R[:, 2, :]) / tilt_sigma

        cost = 0.5 * (np.where(robust, np.log1p(sq), sq).sum() + (ra ** 2).sum() + (rg ** 2).sum())
        first = cost if first is None else first
        if step < 1e-5:
            break
        m, k = 6 * len(a), 6 * (len(a) + len(an))
        ew_, aw_ = (ew * w)[:, :, None], aw[:, :, None]
        parts = [entries(0, a, ja * ew_), entries(0, b, jb * ew_), entries(m, an, jn * aw_),
                 entries(k, np.arange(n), jg)]
        rows, cols, values = (np.concatenate(x) for x in zip(*parts))
        J = csr_matrix((values, (rows, cols)), (k + 3 * n, 6 * n))
        r = np.concatenate([(re * w).ravel(), ra.ravel(), rg.ravel()])
        x = splu((J.T @ J).tocsc()).solve(-(J.T @ r)).reshape(-1, 6)
        R, p = R @ Rot.from_rotvec(x[:, :3]).as_matrix(), p + x[:, 3:]
        step = np.abs(x).max()
    print(f"cost {first:.1f} -> {cost:.1f} in {time.time() - start:.1f} s"
          + ("" if step < 1e-5 else f", NOT SETTLED: the last step was {step:.1g}"))
    if robust.any():
        print("meeting residuals (sigmas):", np.round(np.sqrt(sq[robust]), 1).tolist())
    return R, p


def write(drones, R, p):
    for d in drones:
        new = np.tile(np.eye(4), (len(d["kt"]), 1, 1))
        new[:, :3, :3] = R[d["base"]: d["base"] + len(d["kt"])]
        new[:, :3, 3] = p[d["base"]: d["base"] + len(d["kt"])]
        V_W = inv(d["W_V"])
        lines = ["# timestamp tx ty tz qx qy qz qw"]
        for i, t in enumerate(d["vt"]):
            k = max(0, int(np.searchsorted(d["kt"], t + 1e-6, side="right")) - 1)
            m = V_W @ new[k] @ inv(d["vio"][d["vi"][k]]) @ d["vio"][i]
            lines.append(f"{t:.6f} " + " ".join(f"{v:.9f}" for v in (*m[:3, 3], *Rot.from_matrix(m[:3, :3]).as_quat())))
        with open(os.path.join(d["run"], "slam", "trajectory_joint.tum"), "w") as f:
            f.write("\n".join(lines) + "\n")
    print(f"wrote {len(drones)} slam/trajectory_joint.tum")


def yaw_gauge(a, b, upto):
    """Yaw R and shift s with R a + s ~ b over a's first `upto` s."""
    sel = a[0] - a[0][0] <= upto
    i = np.searchsorted(b[0], a[0][sel]).clip(0, len(b[0]) - 1)
    pa, pb = a[1][sel], b[1][i]
    ma, mb = pa.mean(0), pb.mean(0)
    u, _, vt = np.linalg.svd((pa[:, :2] - ma[:2]).T @ (pb[:, :2] - mb[:2]))
    if np.linalg.det(vt.T @ u.T) < 0:
        vt[-1] *= -1
    R = np.eye(3)
    R[:2, :2] = vt.T @ u.T
    return R, mb - R @ ma


def check(drones, head):
    from PIL import Image

    names = ("steered on", "mapper alone", "joint")
    for n, d in enumerate(drones, 1):
        T_IC, f = calib(d["run"])
        slam = os.path.join(d["run"], "slam")
        truth = load(os.path.join(slam, "trajectory_truth.tum"))
        causal = load(os.path.join(slam, "trajectory_causal.tum"))
        mapper = load(os.path.join(slam, "trajectory_online.tum"))
        joint = load(os.path.join(slam, "trajectory_joint.tum"))
        R, s = yaw_gauge(mapper, causal, head)
        cases = [(causal, np.eye(3), np.zeros(3)), (mapper, R, s), (joint, np.eye(3), np.zeros(3))]
        errs = [[] for _ in cases]
        rng = np.random.default_rng(0)
        for path in sorted(glob.glob(os.path.join(d["run"], "preview_depth", "cam0", "*.png")))[::5]:
            t = int(os.path.basename(path)[:-4]) * 1e-9
            depth = np.asarray(Image.open(path)).astype(np.float32) * 1e-3
            v, u = np.nonzero((depth > 0.1) & (depth < 35))
            if len(u) < 50:
                continue
            pick = rng.choice(len(u), min(300, len(u)), replace=False)
            u, v = u[pick], v[pick]
            z = depth[v, u]
            X = np.stack([(u - f["cx"]) / f["fx"] * z, (v - f["cy"]) / f["fy"] * z, z], 1)

            def place(traj, R=np.eye(3), s=np.zeros(3)):
                i = int(np.searchsorted(traj[0], t).clip(0, len(traj[0]) - 1))
                if abs(traj[0][i] - t) > 0.03:
                    return None
                m = np.eye(4)
                m[:3, :3] = R @ Rot.from_quat(traj[2][i]).as_matrix()
                m[:3, 3] = R @ traj[1][i] + s
                m = m @ T_IC
                return X @ m[:3, :3].T + m[:3, 3]

            g = place(truth)
            for k, case in enumerate(cases):
                e = place(*case)
                if g is not None and e is not None:
                    errs[k].append(np.linalg.norm(e - g, axis=1))
        cols = []
        for name, e in zip(names, errs):
            if e:
                a = np.concatenate(e)
                cols.append(f"{name} {a.mean():.2f} m (p90 {np.percentile(a, 90):.2f})")
        print(f"drone {n} map error: " + ", ".join(cols))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("dir", help="the run's --out directory")
    ap.add_argument("--head", type=float, default=30.0, help="seconds at the start anchored on the drone's estimate")
    ap.add_argument("--odo-sigma", type=float, default=0.04, help="m per keyframe step")
    ap.add_argument("--odo-deg", type=float, default=0.01, help="turn per keyframe step")
    ap.add_argument("--tilt-deg", type=float, default=0.1, help="the VIO's roll and pitch")
    ap.add_argument("--meet-sigma", type=float, default=0.07, help="m per meeting")
    ap.add_argument("--meet-deg", type=float, default=0.1)
    ap.add_argument("--no-meet", action="store_true", help="leave the meetings out")
    ap.add_argument("--check", action="store_true", help="compare map errors against the truth")
    args = ap.parse_args()
    drones, n = drones_of(args.dir)
    T_IC, _ = calib(drones[0]["run"])
    edges, anchors, meets = build(drones, args, T_IC)
    print(f"{n} keyframes in {len(drones)} drones, {meets} meetings")
    write(drones, *solve(drones, n, edges, anchors, np.radians(args.tilt_deg)))
    if args.check:
        check(drones, args.head)


if __name__ == "__main__":
    main()
