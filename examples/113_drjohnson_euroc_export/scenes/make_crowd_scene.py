#!/usr/bin/env python3
"""Generate a crowded RNE_WALKER_SCENE: groups of standing people (guests).

Groups of 2-5 are placed by seeded rejection sampling inside rectangular
zones, each person at least `--clear` metres from the robot's path (from a
recorded ground truth, `gt_s.tum`: RNE world x, z in columns 2 and 4) and
0.45 m from everyone else. People in a group face its middle (talking) or,
for spectators, a point of interest such as a parade's street, with some
turned to a companion. Walking people (commuters) can be added by portals.

    python3 make_crowd_scene.py --gt RUN/gt_s.tum --out party.walkers.toml \\
        --zone -3.7,-5.7,0.2,-2.1:circle --count 36 --clear 0.55 \\
        --area -3.7,-5.7,0.2,-2.1 --minglers 4 --seed 3
"""
import argparse
import math
import random


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gt", required=True, help="robot ground truth, TUM (x, z = columns 2, 4)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--zone", action="append", required=True,
                    help="x0,z0,x1,z1:circle or x0,z0,x1,z1:watch=X,Z (spectators facing X,Z)")
    ap.add_argument("--count", type=int, required=True, help="standing people")
    ap.add_argument("--clear", type=float, default=0.6, help="metres from the robot's path")
    ap.add_argument("--area", default=None, help="x0,z0,x1,z1 kept by walking people")
    ap.add_argument("--obstacle", action="append", default=[], help="name=x0,z0,x1,z1")
    ap.add_argument("--minglers", type=int, default=0, help="visitors walking between the groups")
    ap.add_argument("--commuter", action="append", default=[],
                    help="x0,z0,x1,z1: a walker passing between two portals")
    ap.add_argument("--singles", action="store_true",
                    help="when no more groups fit, fill up to --count with people standing alone")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--comment", default="")
    args = ap.parse_args()
    rng = random.Random(args.seed)

    path = []
    for line in open(args.gt):
        if line.strip() and not line.startswith("#"):
            f = line.split()
            path.append((float(f[1]), float(f[3])))
    path = path[::5]
    boxes = [tuple(map(float, o.split("=")[1].split(","))) for o in args.obstacle]

    def free(x, z, people):
        if min(math.hypot(x - px, z - pz) for px, pz in path) < args.clear:
            return False
        if any(b[0] - 0.3 < x < b[2] + 0.3 and b[1] - 0.3 < z < b[3] + 0.3 for b in boxes):
            return False
        return all(math.hypot(x - p[0], z - p[1]) >= 0.45 for p in people)

    zones = []
    for text in args.zone:
        rect, kind = text.split(":")
        x0, z0, x1, z1 = map(float, rect.split(","))
        watch = tuple(map(float, kind.split("=")[1].split(","))) if kind.startswith("watch=") else None
        zones.append(((x0, z0, x1, z1), watch, (x1 - x0) * (z1 - z0)))
    total_area = sum(z[2] for z in zones)

    people, groups = [], []
    tries = 0
    while len(people) < args.count and tries < 20000:
        tries += 1
        pick = rng.uniform(0, total_area)
        for (x0, z0, x1, z1), watch, area in zones:
            if pick <= area:
                break
            pick -= area
        size = min(rng.choice((2, 3, 3, 4, 4, 5)), args.count - len(people))
        cx, cz = rng.uniform(x0, x1), rng.uniform(z0, z1)
        radius = 0.3 + 0.06 * size
        turn = rng.uniform(0, math.tau)
        members = []
        for m in range(size):
            a = turn + math.tau * m / size + rng.uniform(-0.25, 0.25)
            r = radius * rng.uniform(0.85, 1.15)
            x, z = cx + r * math.cos(a), cz + r * math.sin(a)
            if (x0 <= x <= x1 and z0 <= z <= z1) and free(x, z, people + members):
                members.append((x, z))
        size = len(members)
        if size >= 2:
            talker = rng.randrange(size) if watch is not None and rng.random() < 0.6 else None
            for m, (x, z) in enumerate(members):
                if watch is None:
                    face = (cx, cz)
                elif m == talker:
                    face = members[(m + 1) % size]
                else:
                    face = (watch[0] + rng.uniform(-1.5, 1.5), watch[1] + rng.uniform(-1.5, 1.5))
                people.append((x, z))
                groups.append(((x, z), face))

    tries = 0
    while args.singles and len(people) < args.count and tries < 20000:
        tries += 1
        pick = rng.uniform(0, total_area)
        for (x0, z0, x1, z1), watch, area in zones:
            if pick <= area:
                break
            pick -= area
        x, z = rng.uniform(x0, x1), rng.uniform(z0, z1)
        if free(x, z, people):
            face = watch if watch is not None else min(
                people, key=lambda p: math.hypot(p[0] - x, p[1] - z), default=(x + 1.0, z))
            people.append((x, z))
            groups.append(((x, z), face))

    out = [f"# {line}" for line in args.comment.splitlines()]
    out.append(f"# Generated by make_crowd_scene.py (seed {args.seed}): {len(groups)} standing people.")
    out.append("")
    if args.area:
        out.append("area = [%s]" % ", ".join(args.area.split(",")))
        out.append("")
    for o in args.obstacle:
        name, rect = o.split("=")
        out += ["[[obstacle]]", f'name = "{name}"', "box = [%s]" % ", ".join(rect.split(",")), ""]
    for k, (x, z) in enumerate(people[:: max(1, len(people) // 6)][:6]):
        if args.minglers:
            out += ["[[poi]]", f'name = "group {k}"', "stand = [%.2f, %.2f]" % (x, z),
                    "face = [%.2f, %.2f]" % (x, z), "dwell_s = [5.0, 10.0]", "chat = true", ""]
    for k, c in enumerate(args.commuter):
        x0, z0, x1, z1 = map(float, c.split(","))
        out += ["[[portal]]", f'name = "c{k}a"', "at = [%.2f, %.2f]" % (x0, z0), "",
                "[[portal]]", f'name = "c{k}b"', "at = [%.2f, %.2f]" % (x1, z1), ""]
    walkers = []
    for (x, z), face in groups:
        walkers.append(['role = "guest"', "at = [%.2f, %.2f]" % (x, z), "face = [%.2f, %.2f]" % face])
    for _ in range(args.minglers):
        walkers.append(['role = "visitor"'])
    for k, _ in enumerate(args.commuter):
        walkers.append(['role = "commuter"', f'portals = ["c{k}a", "c{k}b"]'])
    for w in walkers:
        out += ["[[walker]]"] + w + [""]
    open(args.out, "w").write("\n".join(out))
    print(f"{len(walkers)} walkers ({len(groups)} standing) -> {args.out}")


if __name__ == "__main__":
    main()
