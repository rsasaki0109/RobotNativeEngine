#!/usr/bin/env python3
"""How far the real walls stand from PLATEAU's, along the UrbanNav drive.

Reads what `--urbannav-lidar SCANS --export-walls OUT` writes and finds, per
scan and building side, the plane the real returns lie on, as an offset from
the model's wall along its normal (positive: the real wall is farther from the
car). An error of the car's pose moves walls too, so two checks take it out:
different buildings on the same side of one scan (a pose error moves both
alike), and the same wall on two visits a minute or more apart (its own offset
comes back, the pose's error does not).

    python3 examples/152_plateau_gnss_navigation/urbannav_walls.py target/urbannav/walls.bin

Needs numpy.
"""

import sys

import numpy as np

# Beams used: on near-vertical faces, above the cars, not grazing them.
MAX_NORMAL_UP, MIN_HEIGHT_M, MIN_COSINE = 0.3, 2.5, 0.25
# Largest offset looked for, m; fewest beams of a wall; the share of them that
# must lie within BAND_M of the plane.
REACH_M, MIN_BEAMS, BAND_M, MIN_SHARE = 3.0, 60, 0.3, 0.45
VISIT_GAP_S = 60.0


def spread(values):
    """Standard deviation from the median absolute value about zero."""
    return 1.4826 * np.median(np.abs(values)) if len(values) else float("nan")


def planes(rows):
    """(time, building, side, offset) of each wall one scan shows clearly."""
    tow, building, real, model, _, _, height, cosine, up, east, north = rows.T
    offset = (real - model) * np.abs(cosine)
    ok = ((np.abs(up) < MAX_NORMAL_UP) & (height > MIN_HEIGHT_M)
          & (np.abs(cosine) > MIN_COSINE) & (np.abs(offset) < REACH_M))
    side = np.round(np.degrees(np.arctan2(north, east)) / 45).astype(int) % 8
    keys = np.column_stack([tow, building, side])[ok]
    offset = offset[ok]
    walls, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    order = np.argsort(inverse.ravel(), kind="stable")
    starts = np.concatenate([[0], np.cumsum(counts)])
    found = []
    for k in np.flatnonzero(counts >= MIN_BEAMS):
        v = offset[order[starts[k]:starts[k + 1]]]
        bins, edges = np.histogram(v, np.arange(-REACH_M - 0.1, REACH_M + 0.11, 0.2))
        near = v[np.abs(v - (edges[bins.argmax()] + 0.1)) < BAND_M]
        if len(near) > MIN_SHARE * len(v):
            found.append((*walls[k], np.median(near)))
    return np.array(found)


def main():
    p = planes(np.fromfile(sys.argv[1], "<f4").reshape(-1, 11).astype(float))
    names = np.unique(p[:, 1:3], axis=0)
    of_wall = [p[(p[:, 1:3] == n).all(axis=1)] for n in names]
    each = np.array([np.median(w[:, 3]) for w in of_wall])
    print(f"{len(p)} sightings of {len(names)} walls: offset median {np.median(each):+.2f} m, "
          f"p10 {np.percentile(each, 10):+.2f}, p90 {np.percentile(each, 90):+.2f}, "
          f"spread {spread(each - np.median(each)):.2f} m")
    pairs = {}
    for tow in np.unique(p[:, 0]):
        v = p[p[:, 0] == tow]
        for a in range(len(v)):
            for b in range(a):
                if v[a, 2] == v[b, 2] and v[a, 1] != v[b, 1]:
                    key = (*v[a, 1:3], *v[b, 1:3])
                    pairs.setdefault(key, []).append(v[a, 3] - v[b, 3])
    apart = np.array([np.median(d) for d in pairs.values()])
    print(f"{len(pairs)} pairs of buildings on the same side of a scan: "
          f"spread {spread(apart) / np.sqrt(2):.2f} m per wall")
    visits = []
    for w in of_wall:
        groups = np.split(w[:, 3], np.flatnonzero(np.diff(w[:, 0]) > VISIT_GAP_S) + 1)
        if len(groups) > 1:
            visits.append([np.median(g) for g in groups[:2]])
    visits = np.array(visits)
    if len(visits) > 2:
        print(f"{len(visits)} walls visited twice: offsets correlate {np.corrcoef(visits.T)[0, 1]:.2f}, "
              f"differ by {spread(visits[:, 0] - visits[:, 1]):.2f} m (spread)")


if __name__ == "__main__":
    main()
