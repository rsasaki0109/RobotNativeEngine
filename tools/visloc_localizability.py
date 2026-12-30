#!/usr/bin/env python3
"""Where a visloc-rs camera localizes in the Dr Johnson room, and routes that keep it localized.

The camera-based half of `docs/PLAN_ACTIVE_SLAM.md` P4, measured with visloc-rs
rather than a model. Three steps, each reading what the previous one wrote:

  field  Reads the localizability grid example 113 rendered
         (`--localizability-grid`: one left-camera image per pose of a 0.25 m
         grid, eight headings) and visloc-rs `basalt_euroc_localize_demo`'s
         result over it, and writes `field.csv`: per pose, whether the
         camera localized within 0.3 m of the pose it was rendered at.
  plan   Plans, over that grid, between pairs of positions where the camera
         localizes, two routes: the shortest, and one where a metre on which
         the camera (looking along the direction of travel) does not localize
         costs `1 + WEIGHT` metres. Prints the predicted blind metres of both
         and writes each route's poses every 5 cm (`x,z,yaw`), for example
         113's `RNE_POSES`.
  eval   Reads the localizer's result over those routes, rendered and
         localized in turn, and prints per pair how much of each route
         localized and its longest stretch without a fix.

Map frame to RNE world: fitted once, on the map's own SLAM trajectory against
the map episode's ground truth (rotation and translation, no scale), and
applied unchanged to every localization.

Usage (paths as in `docs/PLAN_ACTIVE_SLAM.md`):
  visloc_localizability.py field SLAM_TUM MAP_GT_TUM GRID_DIR LOC_DIR FIELD_CSV
  visloc_localizability.py plan FIELD_CSV OUT_DIR [--weight W] [--pairs N] [--seed S]
  visloc_localizability.py eval SLAM_TUM MAP_GT_TUM ROUTES_DIR N
"""

from __future__ import annotations

import argparse
import csv
import heapq
import itertools
import math
import random
from pathlib import Path

import numpy as np

STEP_M = 0.25
HEADINGS = 8
CORRECT_M = 0.3
ROUTE_SPACING_M = 0.05


def load_tum(path: Path, seconds_per_unit: float) -> dict[int, np.ndarray]:
    """Positions by timestamp in milliseconds."""
    poses = {}
    for line in path.read_text().splitlines():
        if line.startswith("#") or not line.strip():
            continue
        v = [float(x) for x in line.split()]
        poses[round(v[0] * seconds_per_unit * 1e3)] = np.array(v[1:4])
    return poses


def map_to_world(slam_tum: Path, map_gt_tum: Path):
    """Rigid transform taking the map frame onto RNE world positions."""
    estimate = load_tum(slam_tum, 1.0)
    truth = load_tum(map_gt_tum, 1e-9)
    keys = sorted(set(estimate) & set(truth))
    a = np.array([estimate[k] for k in keys])
    b = np.array([truth[k] for k in keys])
    ma, mb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((b - mb).T @ (a - ma))
    d = np.eye(3)
    d[2, 2] = np.sign(np.linalg.det(u @ vt))
    r = u @ d @ vt
    return lambda p: r @ (p - ma) + mb


def localizations(loc_dir: Path, to_world) -> dict[int, np.ndarray]:
    """World positions of the localizer's fixes, by timestamp in nanoseconds."""
    fixes = {}
    for line in (loc_dir / "localization.tum").read_text().splitlines():
        if line.startswith("#") or not line.strip():
            continue
        v = [float(x) for x in line.split()]
        fixes[round(v[0] * 1e9)] = to_world(np.array(v[1:4]))
    return fixes


def rendered_poses(grid_dir: Path) -> dict[int, tuple[float, float, float]]:
    with open(grid_dir / "grid.csv") as f:
        return {
            int(r["timestamp_ns"]): (float(r["x"]), float(r["z"]), float(r["yaw"]))
            for r in csv.DictReader(f)
        }


def correct(pose, fix) -> bool:
    return fix is not None and math.hypot(fix[0] - pose[0], fix[2] - pose[1]) < CORRECT_M


def field(args) -> None:
    to_world = map_to_world(args.slam_tum, args.map_gt_tum)
    poses = rendered_poses(args.grid_dir)
    fixes = localizations(args.loc_dir, to_world)
    good = wrong = 0
    with open(args.field_csv, "w") as out:
        out.write("x,z,yaw,localized\n")
        for t, pose in sorted(poses.items()):
            ok = correct(pose, fixes.get(t))
            good += ok
            wrong += t in fixes and not ok
            out.write(f"{pose[0]},{pose[1]},{pose[2]},{int(ok)}\n")
    print(f"{len(poses)} poses: {good} localized, {wrong} localized wrongly")


class Field:
    def __init__(self, path: Path):
        self.ok = {}
        with open(path) as f:
            for r in csv.DictReader(f):
                k = round(float(r["yaw"]) / (math.tau / HEADINGS)) % HEADINGS
                self.ok[(round(float(r["x"]), 3), round(float(r["z"]), 3), k)] = int(r["localized"])
        self.cells = {(x, z) for x, z, _ in self.ok}

    def at(self, cell, heading) -> int:
        return self.ok.get((cell[0], cell[1], heading), 0)


def heading(dx: float, dz: float) -> int:
    # Example 113 turns the base by `Quat::from_rotation_y(yaw)`, which takes
    # its forward axis +x to (cos yaw, 0, -sin yaw).
    return round(math.atan2(-dz, dx) / (math.tau / HEADINGS)) % HEADINGS


MOVES = [(dx, dz) for dx in (-1, 0, 1) for dz in (-1, 0, 1) if (dx, dz) != (0, 0)]


def plan_route(f: Field, a, b, weight: float):
    """Dijkstra over (cell, heading of arrival); returns [(cell, heading)]."""
    dist = {(a, -1): 0.0}
    prev = {}
    queue = [(0.0, a, -1)]
    end = None
    while queue:
        d, cell, k = heapq.heappop(queue)
        if d > dist.get((cell, k), math.inf) + 1e-9:
            continue
        if cell == b:
            end = (cell, k)
            break
        for dx, dz in MOVES:
            nxt = (round(cell[0] + dx * STEP_M, 3), round(cell[1] + dz * STEP_M, 3))
            if nxt not in f.cells:
                continue
            nk = heading(dx, dz)
            cost = STEP_M * math.hypot(dx, dz) * (1 + weight * (1 - f.at(nxt, nk)))
            if d + cost < dist.get((nxt, nk), math.inf):
                dist[(nxt, nk)] = d + cost
                prev[(nxt, nk)] = (cell, k)
                heapq.heappush(queue, (d + cost, nxt, nk))
    route = [end]
    while route[-1] in prev:
        route.append(prev[route[-1]])
    return route[::-1]


def route_stats(f: Field, route) -> tuple[float, float]:
    length = blind = 0.0
    for (c0, _), (c1, k1) in zip(route, route[1:]):
        step = math.hypot(c1[0] - c0[0], c1[1] - c0[1])
        length += step
        blind += step * (1 - f.at(c1, k1))
    return length, blind


def write_poses(route, path: Path) -> None:
    with open(path, "w") as out:
        for (c0, _), (c1, _) in zip(route, route[1:]):
            dx, dz = c1[0] - c0[0], c1[1] - c0[1]
            yaw = math.atan2(-dz, dx)
            n = max(1, round(math.hypot(dx, dz) / ROUTE_SPACING_M))
            for j in range(n):
                t = j / n
                out.write(f"{c0[0] + t * dx:.3f},{c0[1] + t * dz:.3f},{yaw:.4f}\n")


def plan(args) -> None:
    f = Field(args.field_csv)
    seen = sorted(c for c in f.cells if any(f.at(c, k) for k in range(HEADINGS)))
    pairs = []
    for a, b in itertools.combinations(seen[::3], 2):
        if math.hypot(a[0] - b[0], a[1] - b[1]) < 1.5:
            continue
        short, aware = plan_route(f, a, b, 0.0), plan_route(f, a, b, args.weight)
        pairs.append((a, b, short, aware, route_stats(f, short), route_stats(f, aware)))
    n = len(pairs)
    print(
        f"{n} pairs, predicted: shortest {sum(p[4][0] for p in pairs) / n:.2f} m long, "
        f"{sum(p[4][1] for p in pairs) / n:.2f} m blind; aware "
        f"{sum(p[5][0] for p in pairs) / n:.2f} m long, {sum(p[5][1] for p in pairs) / n:.2f} m blind"
    )
    chosen = random.Random(args.seed).sample(pairs, args.pairs)
    args.out_dir.mkdir(parents=True, exist_ok=True)
    for i, (a, b, short, aware, s, w) in enumerate(chosen):
        print(f"pair {i}: {a} -> {b}: shortest {s[0]:.2f} m ({s[1]:.2f} blind), aware {w[0]:.2f} m ({w[1]:.2f} blind)")
        write_poses(short, args.out_dir / f"{i}_short.txt")
        write_poses(aware, args.out_dir / f"{i}_aware.txt")


def evaluate(args) -> None:
    to_world = map_to_world(args.slam_tum, args.map_gt_tum)
    totals = {"short": [0, 0], "aware": [0, 0]}
    for i in range(args.pairs):
        row = []
        for tag in ("short", "aware"):
            poses = rendered_poses(args.routes_dir / f"{i}_{tag}")
            fixes = localizations(args.routes_dir / f"{i}_{tag}_loc", to_world)
            ok = [correct(poses[t], fixes.get(t)) for t in sorted(poses)]
            gap = run = 0
            for o in ok:
                run = 0 if o else run + 1
                gap = max(gap, run)
            totals[tag][0] += sum(ok)
            totals[tag][1] += len(ok)
            row.append(
                f"{tag} {len(ok) * ROUTE_SPACING_M:.2f} m: {sum(ok)}/{len(ok)} localized, "
                f"longest gap {gap * ROUTE_SPACING_M:.2f} m"
            )
        print(f"pair {i}: " + " | ".join(row))
    for tag, (good, n) in totals.items():
        print(f"{tag}: {good}/{n} images localized ({100 * good / n:.0f} %)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("field")
    for name in ("slam_tum", "map_gt_tum", "grid_dir", "loc_dir", "field_csv"):
        p.add_argument(name, type=Path)
    p.set_defaults(run=field)
    p = sub.add_parser("plan")
    p.add_argument("field_csv", type=Path)
    p.add_argument("out_dir", type=Path)
    p.add_argument("--weight", type=float, default=3.0)
    p.add_argument("--pairs", type=int, default=8)
    p.add_argument("--seed", type=int, default=1)
    p.set_defaults(run=plan)
    p = sub.add_parser("eval")
    for name in ("slam_tum", "map_gt_tum", "routes_dir"):
        p.add_argument(name, type=Path)
    p.add_argument("pairs", type=int)
    p.set_defaults(run=evaluate)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
