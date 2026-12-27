#!/usr/bin/env python3
"""What the map has against what the drive's beams meet (example 152).

    python3 urbannav_beams.py BASE.bin [CHANGED.bin ...] [--trunks NAME=FILE ...]

BASE.bin is `--urbannav-lidar ... --export-beams BASE.bin` without
`--sim-vehicles` or `--street-changes`: the beams' ends in the street as mapped.
By what they end on there, the script gives the share of the real returns more
than 1 m nearer, within 1 m, 1-3 m beyond and further beyond, on each half of the
drive; and the same for the simulated beams of each CHANGED.bin (same
`--scan-step`). `--street-changes` was fitted on the first half with it.

With --trunks it finds the posts in the real scans (places 0.6-2.4 m above the
road that stop beams, with free space around them) and gives how many of the
trunks (`OUT.trunks` of `--export-beams OUT`) have one within some distance,
against the same trunks moved 5 m, which is chance. It wants BASE.bin with
`--scan-step 4`.
"""
import argparse

import numpy as np

KINDS = ["terrain", "building", "trunk", "leaves", "low", "mid", "high"]
SENSOR_M = 1.93  # above the road
CELL_M = 0.2


def beams(path):
    return np.fromfile(path, "<f4").reshape(-1, 12).astype("f8")


def shares(source, base, seen, part):
    """Per kind: share of `seen` nearer, within 1 m, 1-3 m beyond, beyond that."""
    out = []
    for kind in range(len(KINDS)):
        k = part & (source == kind) & (base >= 2.5) & (base < 40) & (seen >= 2.5) & (seen <= 60)
        d = (seen - base)[k]
        edges = [-np.inf, -1, 1, 3, np.inf]
        out.append(np.histogram(d, edges)[0] / max(len(d), 1))
    return out


def compare(base, changed):
    source, mapped = base[:, 1], base[:, 2]
    first = base[:, 0] < np.median(base[:, 0])
    for part, name in ((first, "first half"), (~first, "second half")):
        print(f"{name}: nearer / within 1 m / 1-3 m beyond / further")
        rows = [("real", base[:, 3])] + [(f, beams(f)[:, 2]) for f in changed]
        for label, seen in rows:
            print(f"  {label}")
            for kind, share in zip(KINDS, shares(source, mapped, seen, part)):
                print(f"    {kind:9}", " / ".join(f"{v:.2f}" for v in share))


def box(a, r):
    """Sum over the square of half-width `r` cells around each cell."""
    c = np.pad(a.cumsum(0, dtype="f8").cumsum(1), ((1, 0), (1, 0)))
    n, m = a.shape
    i0, i1 = np.clip(np.arange(n) - r, 0, n), np.clip(np.arange(n) + r + 1, 0, n)
    j0, j1 = np.clip(np.arange(m) - r, 0, m), np.clip(np.arange(m) + r + 1, 0, m)
    return c[i1][:, j1] - c[i0][:, j1] - c[i1][:, j0] + c[i0][:, j0]


def posts(base):
    """Where beams end on something thin, and the cells looked at."""
    base = base[(base[:, 3] >= 2.5) & (base[:, 3] <= 60)]
    real, (ox, oy, _, dx, dy, dz) = base[:, 3], base[:, 4:10].T
    flat = np.hypot(dx, dy)
    x0, y0 = ox.min() - 32, oy.min() - 32
    shape = (int((ox.max() + 32 - x0) / CELL_M) + 1, int((oy.max() + 32 - y0) / CELL_M) + 1)
    passed, stopped = np.zeros(shape, "i4"), np.zeros(shape, "i4")

    def count(into, m, r):
        i = ((ox[m] + dx[m] / flat[m] * r - x0) / CELL_M).astype(int)
        j = ((oy[m] + dy[m] / flat[m] * r - y0) / CELL_M).astype(int)
        np.add.at(into, (i, j), 1)

    end = real * flat
    for r in np.arange(2.5, 25, CELL_M):
        z = SENSOR_M + r / flat * dz
        count(passed, (z > 0.6) & (z < 2.4) & (end > r + 0.4), r)
    m = (base[:, 11] > 0.6) & (base[:, 11] < 2.4) & (end < 25)
    count(stopped, m, end[m])
    here = box(stopped, 1)
    ring_s, ring_p = box(stopped, 3) - box(stopped, 2), box(passed, 3) - box(passed, 2)
    thin = (here >= 5) & (here > passed) & (ring_s < 0.15 * (ring_s + ring_p)) & (ring_p >= 30)
    at = np.argwhere(thin & (stopped > 0))
    at = at[np.argsort(-here[at[:, 0], at[:, 1]], kind="stable")]
    taken, found = set(), []
    for i, j in at:
        if not any((i + a, j + b) in taken for a in range(-3, 4) for b in range(-3, 4)):
            taken.add((i, j))
            found.append((x0 + (i + 0.5) * CELL_M, y0 + (j + 0.5) * CELL_M))
    looked = (box(passed, 5) + box(stopped, 5)) / 121 >= 10
    return np.array(found), looked, (x0, y0)


def trunks(base, files):
    found, looked, (x0, y0) = posts(base)
    print(f"{len(found)} posts in the real scans; trunks with one within:")
    for name, path in (f.split("=", 1) for f in files):
        t = np.fromfile(path, "<f4").reshape(-1, 5).astype("f8")
        i, j = ((t[:, 0] - x0) / CELL_M).astype(int), ((t[:, 1] - y0) / CELL_M).astype(int)
        k = (i >= 0) & (j >= 0) & (i < looked.shape[0]) & (j < looked.shape[1])
        t = t[k][looked[i[k], j[k]]]
        listed = np.abs(t[:, 4] - 0.3) > 1e-4  # an inferred trunk is 0.3 m thick
        for part, which in ((~listed, "inferred"), (listed, "register")):
            at = t[part, :2]
            if len(at) == 0:
                continue
            turn = np.arange(len(at)) * 2.4
            aside = at + 5 * np.c_[np.cos(turn), np.sin(turn)]
            near = [np.array([np.hypot(*(found - p).T).min() for p in q]) for q in (at, aside)]
            print(f"  {name}, {which} ({len(at)}):",
                  "; ".join(f"{r} m {(near[0] < r).mean():.0%} (chance {(near[1] < r).mean():.0%})"
                            for r in (0.5, 1, 2)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("base")
    p.add_argument("changed", nargs="*")
    p.add_argument("--trunks", nargs="+", default=[], metavar="NAME=FILE")
    a = p.parse_args()
    base = beams(a.base)
    if a.trunks:
        trunks(base, a.trunks)
    else:
        compare(base, a.changed)


if __name__ == "__main__":
    main()
