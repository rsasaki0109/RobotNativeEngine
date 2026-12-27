#!/usr/bin/env python3
"""Whether matches are off by as much as walls off the map foretell.

Reads what `--urbannav-lidar SCANS --export-matches OUT` wrote: per scan, how
far its match from the true pose is off, and how far walls a metre out would
put it, and the sides of the point cloud's 2 m columns. Prints, for the real and the simulated scans, the errors in three
groups by the error foretold, the rank correlation of the two, the offsets of
walls and cloud and the rest that explain them best, and how often the truth lies
outside the 99.7 % ellipse. With `--by-part` in the export it adds how far each
part of the scans is off on its own and the error that parts without a point in
common share; with every scan exported, whether the error comes back when the
drive does, and whether the scans' clock is right (an error ahead that grows
with the speed); with `--by-part --revisits-only`, how much of each part's error
is one visit's own. `--rtk` takes the RTK solutions of the drive's own receiver
(`--urbannav-rtk DIR --real --export-solutions OUT`) and says whether they side
with the reference track or with the matches. Needs numpy.
"""

import argparse
import csv
import itertools

import numpy as np

CHI2_997 = 11.62  # 99.7 %, two degrees of freedom


def ranks(v):
    r = np.empty(len(v))
    r[np.argsort(v)] = np.arange(len(v))
    return r


def spearman(a, b):
    return np.corrcoef(ranks(a), ranks(b))[0, 1]


def covariances(m, sigma, cloud, rest):
    own = np.array([[m["own_xx"], m["own_xy"]], [m["own_xy"], m["own_yy"]]])
    walls = np.array([[m["walls_xx"], m["walls_xy"]], [m["walls_xy"], m["walls_yy"]]])
    columns = np.array([[m["cloud_xx"], m["cloud_xy"]], [m["cloud_xy"], m["cloud_yy"]]])
    c = own + sigma**2 * walls + cloud**2 * columns + rest**2 * np.eye(2)[:, :, None]
    return np.moveaxis(c, 2, 0)


def squared(m, c):
    d = np.stack([m["dx"], m["dy"]], 1)
    return np.einsum("ni,nij,nj->n", d, np.linalg.inv(c), d)


def loss(m, p):
    """Negative log likelihood of the errors (Gaussian), up to a constant."""
    c = covariances(m, *p)
    return 0.5 * np.sum(squared(m, c) + np.log(np.linalg.det(c)))


def best(m, walls=True, cloud=False):
    """The offsets of walls and cloud columns and the rest that fit best."""
    grid = itertools.product(np.arange(0, 1.01, 0.1) if walls else [0.0],
                             np.arange(0, 2.01, 0.2) if cloud else [0.0],
                             np.arange(0.02, 0.61, 0.04))
    return min(grid, key=lambda p: loss(m, p))


def outside(m, p):
    return 100 * np.mean(squared(m, covariances(m, *p)) > CHI2_997)


def blocks(m, length_s):
    return np.unique(np.floor(m["tow_s"] / length_s), return_inverse=True)[1]


def spread(m, stat, rng, length_s=20.0, draws=300):
    """5 % and 95 % of `stat` over draws of whole stretches of the drive."""
    b = blocks(m, length_s)
    groups = [np.flatnonzero(b == k) for k in range(b.max() + 1)]
    values = []
    for _ in range(draws):
        pick = np.concatenate([groups[k] for k in rng.integers(len(groups), size=len(groups))])
        values.append(stat({k: v[pick] for k, v in m.items()}))
    return np.nanpercentile(values, [5, 95])


def report(name, m, wall_sigma, rest):
    off = np.hypot(m["dx"], m["dy"])
    told = np.sqrt(m["walls_xx"] + m["walls_yy"])
    print(f"{name}: {len(off)} matches, off by {np.median(off):.2f} m (median), "
          f"{np.sqrt(np.mean(off**2)):.2f} m (RMS); fit {np.median(m['fit']):.2f}")
    forward = np.cos(m["yaw"]) * m["dx"] + np.sin(m["yaw"]) * m["dy"]
    left = np.cos(m["yaw"]) * m["dy"] - np.sin(m["yaw"]) * m["dx"]
    print(f"  on average {m['dx'].mean():+.2f} m east, {m['dy'].mean():+.2f} m north; "
          f"{forward.mean():+.2f} m forward, {left.mean():+.2f} m left; "
          f"{np.degrees(m['dyaw'].mean()):+.2f} deg")
    order = np.argsort(told)
    for part in np.array_split(order, 3):
        rms = lambda v: np.sqrt(np.mean(v[part] ** 2))
        print(f"  foretold {wall_sigma * rms(told):.2f} m: off {rms(off):.2f} m (RMS), "
              f"{np.median(off[part]):.2f} m (median)")
    lo, hi = spread(m, lambda q: spearman(np.sqrt(q["walls_xx"] + q["walls_yy"]),
                                          np.hypot(q["dx"], q["dy"])),
                    np.random.default_rng(0))
    print(f"  rank correlation {spearman(told, off):.2f} ({lo:.2f} to {hi:.2f})")
    given = (wall_sigma, 0.0, rest)
    fits = [("as given", given), ("rest alone", best(m, walls=False)), ("walls, rest", best(m)),
            ("walls, cloud, rest", best(m, cloud=True))]
    for label, p in fits:
        print(f"  {label:18}: walls {p[0]:.2f} m, cloud {p[1]:.2f} m, rest {p[2]:.2f} m; "
              f"-log L {loss(m, p):.1f}; truth outside the 99.7 % ellipse {outside(m, p):.0f} %")
    first = m["tow_s"] < np.median(m["tow_s"])
    for a, b in [(first, ~first), (~first, first)]:
        p = best({k: v[a] for k, v in m.items()})
        o = outside({k: v[b] for k, v in m.items()}, p)
        print(f"  fitted on half the drive: walls {p[0]:.2f} m, rest {p[2]:.2f} m; "
              f"outside on the other half {o:.0f} %")


def rms(v):
    return np.sqrt(np.mean(v**2))


def both(a, b):
    """Errors (east, north) of two kinds in the scans that have both within 1.5 m."""
    _, i, j = np.intersect1d(a["tow_s"], b["tow_s"], return_indices=True)
    da, db = (np.stack([m["dx"][k], m["dy"][k]], 1) for m, k in [(a, i), (b, j)])
    ok = (np.hypot(*da.T) < 1.5) & (np.hypot(*db.T) < 1.5)
    return da[ok], db[ok]


def shared(name, a, b, stretch):
    """Prints the error per axis that two sets of matches have in common."""
    if len(a) < 10:
        return
    root = lambda v: np.sign(v) * np.sqrt(abs(v))
    common = lambda i: np.mean(a[i] * b[i])
    groups = np.array_split(np.arange(len(a)), max(len(a) // stretch, 2))
    rng = np.random.default_rng(0)
    draws = [common(np.concatenate([groups[k] for k in rng.integers(len(groups), size=len(groups))]))
             for _ in range(400)]
    lo, hi = np.percentile(draws, [5, 95])
    print(f"  {name}: {rms(a):.2f} and {rms(b):.2f} m per axis, {root(common(slice(None))):+.2f} m "
          f"shared ({root(lo):+.2f} to {root(hi):+.2f}), "
          f"correlation {common(slice(None)) / (rms(a) * rms(b)):.2f}, {len(a)} pairs")


def revisits(m, within_m=2.0, after_s=120.0):
    """Errors at a place and at the same place on a later visit the same way."""
    t, x, y = m["tow_s"], m["x"], m["y"]
    d = np.stack([m["dx"], m["dy"]], 1)
    ok = np.hypot(*d.T) < 1.5
    pairs = []
    for i in np.flatnonzero(ok):
        far = np.hypot(x - x[i], y - y[i])
        c = np.flatnonzero(ok & (t > t[i] + after_s) & (far < within_m)
                           & (np.cos(m["yaw"] - m["yaw"][i]) > 0.8))
        if len(c):
            pairs.append((i, c[np.argmin(far[c])]))
    i, j = np.array(pairs, int).reshape(-1, 2).T
    return d[i], d[j]


def own_parts(kinds):
    """Prints how much of each part's error differs between a visit and the
    last one within 5 m, over two minutes before: the visit's own. Over the
    root of two, it is one visit's. Needs `--by-part --revisits-only`."""
    of = {k: dict(zip(m["tow_s"], np.stack([m["dx"], m["dy"]], 1))) for k, m in kinds.items()}
    m = kinds["real"]
    t, x, y = m["tow_s"], m["x"], m["y"]
    pairs = []
    for i in range(len(t)):
        far = np.hypot(x - x[i], y - y[i])
        c = np.flatnonzero((t[i] - t > 120) & (far < 5))
        if len(c):
            pairs.append((t[i], t[c[np.argmin(far[c])]]))
    if len(pairs) < 100 or len(pairs) < len(t) / 3:
        return
    print("a visit's own error, per axis (it differs from the last visit's by root two of it):")
    for k, off in of.items():
        two = [(off[i], off[j]) for i, j in pairs if i in off and j in off]
        d = np.array([a - b for a, b in two if max(np.hypot(*a), np.hypot(*b)) < 1.5])
        own = lambda v: np.sqrt(np.mean(v ** 2) / 2)
        groups = np.array_split(np.arange(len(d)), max(len(d) // 10, 2))
        rng = np.random.default_rng(0)
        lo, hi = np.percentile([own(d[np.concatenate([groups[g] for g in rng.integers(len(groups), size=len(groups))])])
                                for _ in range(400)], [2.5, 97.5])
        print(f"  {k}: {own(d):.2f} m ({lo:.2f} to {hi:.2f}), {len(d)} pairs")


def with_clock(name, m):
    """Prints how the error along the car's heading grows with its speed: a
    clock off by so many seconds, which no map can cause. Needs every scan."""
    t, at = m["tow_s"], np.stack([m["x"], m["y"]], 1)
    if np.median(np.diff(t)) > 1.5:
        return
    speed = np.hypot(*(np.gradient(at, axis=0) / np.gradient(t)[:, None]).T)
    ahead = m["dx"] * np.cos(m["yaw"]) + m["dy"] * np.sin(m["yaw"])
    minutes = (t - 282340.0) / 60
    x = np.stack([np.ones(len(t)), speed, speed * minutes], 1)
    fit = lambda k: np.linalg.lstsq(x[k], ahead[k], rcond=None)[0]
    blocks = np.unique(t // 60, return_inverse=True)[1]
    groups = [np.flatnonzero(blocks == k) for k in range(blocks.max() + 1)]
    rng = np.random.default_rng(0)
    draws = np.array([fit(np.concatenate([groups[k] for k in rng.integers(len(groups), size=len(groups))]))
                      for _ in range(400)])
    (_, clock, drift), (low, high) = fit(slice(None)), np.percentile(draws, [2.5, 97.5], axis=0)
    print(f"{name}: ahead of the truth by {1e3 * clock:+.0f} ms x speed ({1e3 * low[1]:+.0f} to "
          f"{1e3 * high[1]:+.0f}) mid-drive, changing by {1e6 * drift / 60:+.0f} ppm "
          f"({1e6 * low[2] / 60:+.0f} to {1e6 * high[2] / 60:+.0f}): add both to the clock of --mounting")


def with_rtk(kinds, path, clock_s):
    """Prints whether RTK fixed solutions side with the track or the matches."""
    with open(path, newline="") as f:
        fixes = [r for r in csv.DictReader(f) if r["kind"] == "fixed"]
    t = np.array([float(r["tow_s"]) for r in fixes])
    e = np.array([[float(r["dx"]), float(r["dy"])] for r in fixes])
    right = np.hypot(*e.T) < 1.0
    print(f"RTK: {len(t)} fixed solutions, {100 * np.mean(~right):.1f} % over 1 m off the "
          f"track and left out; the rest {np.median(np.hypot(*e[right].T)):.2f} m off (median)")
    t, e = t[right], e[right] - np.median(e[right], axis=0)

    def paired(m):
        at = m["tow_s"] + clock_s
        i = np.clip(np.searchsorted(t, at), 1, len(t) - 1)
        i -= np.abs(at - t[i - 1]) < np.abs(at - t[i])
        return np.abs(t[i] - at) < 0.6, i

    m = kinds["real"]
    d = np.stack([m["dx"], m["dy"]], 1)
    near, i = paired(m)
    ok = np.hypot(*d.T) < 1.5
    a, b = d[near & ok], e[i[near & ok]]
    slope = lambda k: np.sum(a[k] * b[k]) / np.sum(a[k] ** 2)
    stretch = np.unique(m["tow_s"][near & ok] // 20, return_inverse=True)[1]
    groups = [np.flatnonzero(stretch == k) for k in range(stretch.max() + 1)]
    rng = np.random.default_rng(0)
    draws = [slope(np.concatenate([groups[k] for k in rng.integers(len(groups), size=len(groups))]))
             for _ in range(400)]
    print(f"  {len(a)} scans with a fix, in {len(groups)} stretches of 20 s: matches {rms(a):.2f} m "
          f"off per axis ({rms(d[ok & ~near]):.2f} m elsewhere)")
    print(f"  RTK follows the matches off the track by {slope(slice(None)):.2f} of their error "
          f"({np.percentile(draws, 5):.2f} to {np.percentile(draws, 95):.2f}; 1: the track is "
          f"off, 0: the map)")
    big = np.hypot(*a.T) > 0.3
    print(f"  where matches are over 0.3 m off ({big.sum()} scans, "
          f"{len(np.unique(stretch[big]))} stretches): RTK {np.median(np.hypot(*b[big].T)):.2f} m "
          f"off the track, {np.median(np.hypot(*(a - b)[big].T)):.2f} m off the match (medians)")
    if "buildings" in kinds and "cloud" in kinds:
        fixed = [{k: v[paired(kinds[n])[0]] for k, v in kinds[n].items()}
                 for n in ("buildings", "cloud")]
        shared("buildings / cloud, with a fix", *both(*fixed), 8)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("matches")
    p.add_argument("--wall-error", type=float, default=0.42, help="wall offset, m")
    p.add_argument("--rest", type=float, default=0.03, help="error of the rest, m")
    p.add_argument("--rtk", help="solutions of --export-solutions")
    p.add_argument("--clock", type=float, default=0.461, help="the scans' clock, s (--mounting)")
    a = p.parse_args()
    with open(a.matches, newline="") as f:
        rows = list(csv.DictReader(f))
    kinds = {kind: {k: np.array([float(r[k]) for r in rows if r["kind"] == kind])
                    for k in rows[0] if k != "kind"}
             for kind in dict.fromkeys(r["kind"] for r in rows)}
    for kind in ["real", "simulated"]:
        if kind not in kinds:
            continue
        m = kinds[kind]
        report(f"{kind}, all", m, a.wall_error, a.rest)
        used = m["usable"] > 0
        if 30 <= used.sum() < len(used):
            report(f"{kind}, usable", {k: v[used] for k, v in m.items()}, a.wall_error, a.rest)
        with_clock(kind, m)
    others = [k for k in kinds if k not in ("real", "simulated")]
    if others:
        print("parts of the scans on their own, off per axis (RMS):")
    for k in others:
        print(f"  {k}: {rms(np.hypot(kinds[k]['dx'], kinds[k]['dy'])) / np.sqrt(2):.2f} m")
    for one, two in [("buildings", "cloud"), ("low", "high"), ("even eighths", "odd eighths")]:
        for of in ["", "simulated "]:
            if of + one in kinds and of + two in kinds:
                shared(f"{of}{one} / {two}", *both(kinds[of + one], kinds[of + two]), 8)
    shared("two visits within 2 m", *revisits(kinds["real"]), 10)
    if others:
        own_parts(kinds)
    if a.rtk:
        with_rtk(kinds, a.rtk, a.clock)


if __name__ == "__main__":
    main()
