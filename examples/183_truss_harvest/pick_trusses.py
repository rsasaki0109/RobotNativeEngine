"""Harvests ripe trusses with nothing but the color pictures of the camera on the hand.

    python3 pick_trusses.py EXAMPLE MODEL.pt REPORTS [--seeds 2001 2002 ...]
    python3 pick_trusses.py --sum REPORTS

EXAMPLE is the built program of example 183. MODEL.pt is what `find_fruit.py` of example
181 learned from pictures of this one, where a "fruit" is a truss whose fruits are all
ripe, and a "cut" the place to hold its stalk:

    EXAMPLE --dataset DATA --seed 1001 --houses 32 --stills 25 --samples 4
    python3 ../181_mandarin_harvest/find_fruit.py train DATA MODEL.pt --steps 3000

For each seed a greenhouse grows that the network has not seen. This program knows where
its hand is and that the row is beside the aisle. It is told neither where a truss is nor
how deep the picture is: it goes along the aisle, takes a truss that is ripe all over,
looks again from three places on its way, reckons where the lines of sight to its stalk
meet, and closes the jaws there. What came of it is judged by the example and kept in
REPORTS, one file a greenhouse, which `--replay` of the example plays again.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "181_mandarin_harvest"))

WIDE, HIGH = 384, 216
FOCAL = 0.5 * HIGH / math.tan(math.radians(30.0))
# Where a stalk is held, from the camera: right, up and back.
GRIP = np.array([0.0, -0.050, -0.165])
AHEAD = -math.pi / 2
# How far from the middle of the aisle stalks are held, more or less.
ROW_M, ROW_OFF_M = 0.64, 0.06
# The cart looks from here to there, a step at a time.
FROM_Z, TO_Z, STEP_M = 0.45, -3.45, 0.3
# How sure a mark must be to begin with a truss, and on the way to it.
SURE, SURE_CUT, SURE_ON_THE_WAY = 0.35, 0.30, 0.12
# The jaws are longer toward the camera than beyond the grip: they go in so much deeper.
DEEPER_M = 0.005
# And so much lower than the mark, where the stalk hangs down rather than leans away.
LOWER_M = 0.006
# After the stem was in the way, or the jaws got nothing, the next try differs by this.
ANOTHER_M = 0.008


class Example:
    """The arm in the example."""

    def __init__(self, program: Path, seed: int, samples: int):
        command = [str(program), "--serve", "--seed", str(seed), "--width", str(WIDE)]
        command += ["--samples", str(samples)]
        self.run = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        self.asked: list[dict] = []

    def ask(self, what: dict) -> dict:
        if "can" not in what:
            self.asked.append(what)
        self.run.stdin.write((json.dumps(what) + "\n").encode())
        self.run.stdin.flush()
        return json.loads(self.run.stdout.readline())

    def look(self, stand: np.ndarray, **more) -> tuple[dict, np.ndarray | None]:
        answer = self.ask({"look": stand.tolist()} | more)
        if "size_px" not in answer:
            return answer, None
        data = self.run.stdout.read(WIDE * HIGH * 3)
        return answer, np.frombuffer(data, dtype=np.uint8).reshape(HIGH, WIDE, 3)

    def can(self, ways: list[np.ndarray]) -> bool:
        return self.ask({"can": [way.tolist() for way in ways]})["can"]

    def close(self) -> None:
        self.run.stdin.close()
        self.run.wait()


def rotation(stand: np.ndarray) -> np.ndarray:
    """From the camera to the world: a turn to the left and a dip."""
    (a, b), (c, d) = [(math.cos(x), math.sin(x)) for x in (stand[3], -stand[4])]
    return np.array([[a, 0, b], [0, 1, 0], [-b, 0, a]]) @ np.array([[1, 0, 0], [0, c, -d], [0, d, c]])


def to_picture(stand: np.ndarray, at: np.ndarray) -> np.ndarray:
    """Pixel and depth of a place."""
    p = rotation(stand).T @ (at - stand[:3])
    deep = max(-p[2], 1e-3)
    return np.array([WIDE / 2 + FOCAL * p[0] / deep, HIGH / 2 - FOCAL * p[1] / deep, deep])


def line_of_sight(stand: np.ndarray, u: float, v: float) -> np.ndarray:
    way = rotation(stand) @ np.array([(u - WIDE / 2) / FOCAL, -(v - HIGH / 2) / FOCAL, -1.0])
    return way / np.linalg.norm(way)


def holding(at: np.ndarray, turn: float, dip: float) -> np.ndarray:
    stand = np.array([0, 0, 0, AHEAD + turn, dip], dtype=float)
    stand[:3] = at - rotation(stand) @ GRIP
    return stand


def off(stand: np.ndarray, right: float, up: float, back: float) -> np.ndarray:
    moved = stand.copy()
    moved[:3] += rotation(stand) @ np.array([right, up, back])
    return moved


def gripping(at: np.ndarray, turn: float, dip: float, deeper: float) -> np.ndarray:
    return off(holding(at, turn, dip), 0.0, -LOWER_M, -DEEPER_M - deeper)


def steps(at: np.ndarray, turn: float, dip: float) -> list[np.ndarray]:
    """Where the hand looks from on its way: to both sides first, which tells how far."""
    by = ((0.08, 0.02, 0.26), (-0.07, 0.03, 0.20), (0.0, 0.015, 0.11))
    return [off(holding(at, turn, dip), *b) for b in by]


def meet(sights: list[tuple[np.ndarray, np.ndarray]]) -> np.ndarray:
    """Where lines of sight to a place pass nearest, if it is about where the row is."""
    a = np.diag([1.0 / ROW_OFF_M**2, 0.0, 0.0])
    b = a @ np.array([ROW_M, 0.0, 0.0])
    at = None
    for _ in range(8):
        left, right = a.copy(), b.copy()
        for stand, mark in sights:
            way = line_of_sight(stand, *mark)
            flat = np.eye(3) - np.outer(way, way)
            deep = 0.4 if at is None else max(to_picture(stand, at)[2], 0.05)
            # A pixel or so, which is the less the nearer.
            weight = 1.0 / (1.2 * deep / FOCAL) ** 2
            if at is not None and len(sights) > 2:
                # A mark that is off from where the others say is likely another stalk.
                miss = np.linalg.norm(to_picture(stand, at)[:2] - mark)
                weight /= 1.0 + (miss / 2.5) ** 2
            left += weight * flat
            right += weight * flat @ stand[:3]
        at = np.linalg.solve(left, right)
    return at


class Picker:
    def __init__(self, example: Example, find):
        self.example, self.find = example, find
        self.tries: list[dict] = []
        # Where a stalk was held, or nothing came of it twice: not to be tried again.
        self.left: list[np.ndarray] = []
        self.failed: list[np.ndarray] = []
        self.ran_into: list[tuple[np.ndarray, float]] = []
        # Where to reach deeper or less deep next time.
        self.learned: list[tuple[np.ndarray, float]] = []

    def look(self, stand: np.ndarray, **more) -> tuple[dict, np.ndarray, np.ndarray]:
        answer, picture = self.example.look(stand, **more)
        if picture is None:
            return answer, np.zeros((0, 5)), np.zeros((0, 3))
        boxes, cuts = self.find(picture)
        return answer, boxes[boxes[:, 4] > SURE], cuts[cuts[:, 2] > SURE_ON_THE_WAY]

    def choose(self, stand: np.ndarray, boxes: np.ndarray, cuts: np.ndarray) -> np.ndarray | None:
        """The mark of the ripe truss in the near row that shows best."""
        best = []
        for left, top, right, low, sure in boxes:
            wide, high = right - left, low - top
            for u, v, mark in cuts[cuts[:, 2] > SURE_CUT]:
                # Its stalk comes from just above it.
                if not (left - 0.5 * wide < u < right + 0.5 * wide):
                    continue
                if not (-1.6 * wide < v - top < 0.8 * wide):
                    continue
                at = meet([(stand, np.array([u, v]))])
                size = high * to_picture(stand, at)[2] / FOCAL
                # A truss of a row behind would be too small for this one.
                if not (0.17 < size < 0.5 and 0.6 < at[1] < 1.1):
                    continue
                if any(np.linalg.norm(at - other) < 0.08 for other in self.left):
                    continue
                best.append((sure + 0.5 * mark - 0.5 * abs(at[2] - stand[2]), u, v))
        return np.array(max(best)[1:]) if best else None

    def deeper(self, at: np.ndarray) -> float:
        return sum(by for p, by in self.learned if np.linalg.norm(p - at) < 0.06)

    def side(self, at: np.ndarray, ahead: int = 0) -> tuple[float, float] | None:
        """A side to come from that the arm can, and where nothing was hit yet."""
        hit = [turn for p, turn in self.ran_into if np.linalg.norm(p - at) < 0.06]
        deeper = self.deeper(at)
        for turn in (0.0, 0.25, -0.25, 0.45, -0.45):
            if any(abs(turn - t) < 0.2 for t in hit):
                continue
            for dip in (0.1, 0.25):
                if self.example.can([*steps(at, turn, dip)[ahead:], gripping(at, turn, dip, deeper)]):
                    return turn, dip
        return None

    def attempt(self, start: np.ndarray) -> str:
        """Looks from here and goes for a truss. Says how that ended."""
        went, boxes, cuts = self.look(start)
        if not went["reached"]:
            return "cannot look from there"
        mark = self.choose(start, boxes, cuts)
        if mark is None:
            return "nothing ripe in reach"
        sights = [(start, mark)]
        at = meet(sights)
        side = self.side(at)
        if side is None:
            self.left.append(at)
            return "no way there"
        turn, dip = side
        deeper = self.deeper(at)
        touched, told = None, {"looks": 1}
        for k in range(3):
            ahead = [*steps(at, turn, dip)[k:], gripping(at, turn, dip, deeper)]
            went, boxes, cuts = self.look(
                ahead[0], open=k > 0, then=[way.tolist() for way in ahead[1:]]
            )
            touched = went.get("touched")
            if touched or not went["reached"]:
                break
            u, v, deep = to_picture(ahead[0], at)
            # A first guess of the depth is off, and so is where it is seen next.
            loose = FOCAL * (0.07 if k == 0 else 0.03) / deep
            near = [(math.hypot(x - u, y - v), x, y) for x, y, _ in cuts]
            if near and min(near)[0] < loose:
                sights.append((ahead[0], np.array(min(near)[1:])))
                at = meet(sights)
            told["looks"] += 1
        told |= {"reached": went["reached"], "marks": len(sights), "at": at.tolist(), "turn": turn, "dip": dip}
        answer = {}
        # Two lines of sight will do if the last is from near.
        if touched is None and went["reached"] and len(sights) >= 2:
            answer = self.example.ask({"grip": gripping(at, turn, dip, deeper).tolist()})
            touched = answer.get("touched")
        grips = "truth" in answer
        if not grips:
            left = self.example.ask({"leave": True})
            answer["others_pressed_n"] = left["others_pressed_n"]
        told |= {"grips": grips, "holds": answer.get("holds", False), "touched": touched}
        told |= {"truth": answer.get("truth"), "time_s": answer.get("time_s")}
        self.tries.append(told)
        again = any(np.linalg.norm(at - other) < 0.08 for other in self.failed)
        if touched:
            # A stem is behind the stalk: less deep will do. Else from another side.
            if touched == "stem":
                self.learned.append((at, -ANOTHER_M))
            else:
                self.ran_into.append((at, turn))
            (self.left if again else self.failed).append(at)
            return f"ran into {touched}"
        if grips and not told["holds"]:
            self.learned.append((at, ANOTHER_M))
        (self.left if told["holds"] or again else self.failed).append(at)
        return "holds" if told["holds"] else "has nothing" if grips else "turned around"


def harvest(args: argparse.Namespace, seed: int) -> None:
    import torch
    from find_fruit import find, load

    torch.set_num_threads(1)
    net = load(args.model)
    args.reports.mkdir(parents=True, exist_ok=True)
    example = Example(args.example, seed, args.samples)
    picker = Picker(example, lambda picture: find(net, picture))
    z = FROM_Z
    while z >= TO_Z - 1e-9:
        # Again from the same place until nothing ripe is left there.
        for _ in range(5):
            ended = picker.attempt(np.array([0.06, 0.82, z, AHEAD, 0.28]))
            print(f"{seed} {z:5.2f} {ended}", flush=True)
            if ended in ("nothing ripe in reach", "cannot look from there"):
                break
        z -= STEP_M
    left = example.ask({"rest": True})
    told = {"seed": seed, "tries": picker.tries, "rest": left, "asked": example.asked}
    (args.reports / f"house-{seed:05}.json").write_text(json.dumps(told))
    example.close()


def summary(folder: Path) -> dict:
    houses = [json.loads(f.read_text()) for f in sorted(folder.glob("house-*.json"))]
    tries = [t for house in houses for t in house["tries"]]
    came = [t["truth"] for t in tries if t["grips"]]
    cut = [t for t in came if t["cut"]]
    offs = [np.abs(t["nearest"]["off_m"]) * 1000 for t in came if t["nearest"]]
    offs = np.array([o for o in offs if o.max() < 60]).reshape(-1, 3)
    middle = np.median(offs, axis=0) if len(offs) else np.zeros(3)
    return {
        "greenhouses": len(houses),
        "ripe_in_reach": sum(house["rest"]["ripe_at_first"] for house in houses),
        "still_ripe": sum(house["rest"]["ripe_left"] for house in houses),
        "tries": len(tries),
        "ran_into_something": sum(bool(t["touched"]) for t in tries),
        "turned_around": sum(not t["grips"] and not t["touched"] for t in tries),
        "closed_the_jaws": len(came),
        "cut": len(cut),
        "cut_ripe": sum(t["ripe"] for t in cut),
        "cut_red_but_not_quite_ripe": sum(t["red"] and not t["ripe"] for t in cut),
        "cut_too_early": sum(not t["red"] for t in cut),
        "in_the_tray": sum(t["in_tray"] for t in cut),
        "blades_also_in": {
            what: sum(what in t["also_cut"] for t in came) for what in ("fruit", "other stalk", "stem")
        },
        "others_pressed_over_10_n": sum(t["others_pressed_n"] > 10 for t in came),
        "own_pressed_n_median": float(np.median([t["own_pressed_n"] for t in cut])) if cut else None,
        "off_median_mm_right_up_back": middle.round(1).tolist(),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("example", type=Path, nargs="?")
    parser.add_argument("model", type=Path, nargs="?")
    parser.add_argument("reports", type=Path, nargs="?")
    parser.add_argument("--seeds", type=int, nargs="+", default=[2001])
    parser.add_argument("--samples", type=int, default=4)
    parser.add_argument("--sum", type=Path, help="only sum up these reports")
    args = parser.parse_args()
    if args.sum is None:
        if args.reports is None:
            parser.error("needs the example, a model and a folder for reports")
        for seed in args.seeds:
            harvest(args, seed)
    print(json.dumps(summary(args.sum or args.reports), indent=1))


if __name__ == "__main__":
    main()
