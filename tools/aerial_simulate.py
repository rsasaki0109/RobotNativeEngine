#!/usr/bin/env python3
"""Compares planners of example 165 over many simulated flights.

Every variant (a name, a build of the example, and more of its options) flies
the same seeds, a few flights at a time. Then each is set against the first:
the mean over the seeds of the difference, plus or minus its standard error.
One flight says little (they differ by some 3 points in what they see), and
the best of several variants is partly luck: fly it again on fresh seeds.

    tools/aerial_simulate.py OUT --seeds 0-11 \\
        now=target/release/examples/165_aerial_active_slam \\
        rare="target/release/examples/165_aerial_active_slam --revisit-after 350"

A flight whose log in OUT/NAME.SEED is complete is not flown again.
"""

import argparse
import math
import pathlib
import re
import shlex
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

REST_S = 10.1  # the log's clock starts with the rest on the pads
MEASURES = {
    "at150": "seen 150 s after the start (%)",
    "at200": "seen 200 s after the start (%)",
    "seen": "seen when explored (%)",
    "end": "explored after (s)",
    "live": "estimate error (m)",
    "solved": "error left by a joint solve (m)",
    "met": "revisits that met",
    "hits": "collisions",
}


def measure(log: str) -> dict[str, float] | None:
    """What a flight's log says, or None if it did not get to its end."""
    end = re.search(r"3D surface seen ([\d.]+)% of the observable .* explored at (\d+)s", log)
    solved = [float(v) for v in re.findall(r"a joint solve should leave ([\d.]+) m", log)]
    flown = [int(v) for v in re.findall(r"(\d+) collisions", log)]
    if not end or not solved or len(solved) != len(flown):
        return None
    seen = [(0.0, 0.0)] + [
        (float(t) - REST_S, float(s))
        for t, s in re.findall(r"([\d.]+)s 3D surface seen +([\d.]+)%; view", log)
    ]
    explored = (float(end[2]) - REST_S, float(end[1]))
    seen = sorted(p for p in seen if p[0] < explored[0]) + [explored]
    live = [float(v) for v in re.findall(r"estimate error mean ([\d.]+) m", log)]
    return {
        "at150": at(seen, 150.0),
        "at200": at(seen, 200.0),
        "seen": explored[1],
        "end": explored[0],
        "live": sum(live) / len(live),
        "solved": sum(solved) / len(solved),
        "met": log.count("met drone "),
        "hits": sum(flown),
    }


def at(curve: list[tuple[float, float]], t: float) -> float:
    """The curve's value at `t`, straight between its points."""
    for (t0, a), (t1, b) in zip(curve, curve[1:]):
        if t <= t1:
            return a + (b - a) * (t - t0) / (t1 - t0) if t1 > t0 else b
    return curve[-1][1]


def mean_error(values: list[float]) -> tuple[float, float]:
    """The mean and its standard error (nan for a single value)."""
    n = len(values)
    mean = sum(values) / n
    if n < 2:
        return mean, math.nan
    return mean, math.sqrt(sum((v - mean) ** 2 for v in values) / (n - 1) / n)


def seeds(text: str) -> list[int]:
    """`3`, `0-11` or `0-3,8`."""
    out: list[int] = []
    for part in text.split(","):
        first, _, last = part.partition("-")
        out += range(int(first), int(last or first) + 1)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("out", type=pathlib.Path)
    parser.add_argument("variants", nargs="+", metavar="NAME=COMMAND")
    parser.add_argument("--seeds", type=seeds, default=seeds("0-11"))
    parser.add_argument("--jobs", type=int, default=4, help="flights at a time")
    parser.add_argument("--city", default="target/plateau/tokyo23_1k")
    parser.add_argument("--drones", type=int, default=3)
    args = parser.parse_args()
    variants = dict(v.split("=", 1) for v in args.variants)

    def fly(job: tuple[int, str]) -> tuple[str, int, dict[str, float] | None]:
        seed, name = job
        run = args.out / f"{name}.{seed}"
        log = run / "log"
        found = measure(log.read_text()) if log.exists() else None
        if found is None:
            run.mkdir(parents=True, exist_ok=True)
            with log.open("w") as file:
                subprocess.run(
                    [*shlex.split(variants[name]), "--city", args.city]
                    + ["--drones", str(args.drones), "--meet"]
                    + ["--simulate", str(seed), "--out", str(run)],
                    stdout=file,
                    stderr=subprocess.STDOUT,
                    check=False,
                )
            found = measure(log.read_text())
        return name, seed, found

    flown: dict[str, dict[int, dict[str, float]]] = {name: {} for name in variants}
    failed = 0
    with ThreadPoolExecutor(args.jobs) as pool:
        for name, seed, found in pool.map(fly, [(s, n) for s in args.seeds for n in variants]):
            if found is None:
                failed += 1
                print(f"{name}.{seed} did not finish: see its log", file=sys.stderr)
            else:
                flown[name][seed] = found
    base = next(iter(variants))
    for name, runs in flown.items():
        if not runs:
            continue
        print(f"{name}: {len(runs)} flights")
        both = [s for s in runs if s in flown[base]]
        for key, label in MEASURES.items():
            mean, error = mean_error([r[key] for r in runs.values()])
            line = f"  {label:34} {mean:7.2f} +- {error:.2f}"
            if name != base and both:
                more, error = mean_error([runs[s][key] - flown[base][s][key] for s in both])
                line += f"   against {base}: {more:+.2f} +- {error:.2f}"
            print(line)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
