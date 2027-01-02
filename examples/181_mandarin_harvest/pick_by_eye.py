"""Picks mandarins with nothing but the color pictures of the camera on the hand.

    python3 pick_by_eye.py EXAMPLE MODEL.pt REPORTS [--seeds 2001 2002 ...]
    python3 pick_by_eye.py --sum REPORTS

EXAMPLE is the built program of example 181 and MODEL.pt what `find_fruit.py`
learned. For each seed a tree grows that the network has not seen. This program
knows where its hand is, how large mandarins are about, and how far it may reach;
it is told neither where a fruit is nor how deep the picture is. It looks at the
tree, takes the fruit that is easiest to come at, looks again from four places
on its way, reckons from all of them where the fruit hangs, and closes the hand
there. What came of it is judged by the example and kept in REPORTS, one file a
tree, which `--replay` of the example plays again.

With `--arm` the hand is on an arm of true size, on a deck that drives and lifts.
Then it only gets where the arm does. Thin twigs and other fruits give way to it;
it stops at wood of 4 mm and more, and where they press back with more than 5 N.
The program feels that, and tries the fruit from another side or leaves it.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
from pathlib import Path

import numpy as np

WIDE, HIGH = 384, 216
FOCAL = 0.5 * HIGH / math.tan(math.radians(30.0))
# The middle of a well held fruit, from the camera: right, up and back.
GRIP = np.array([0.0, -0.045, -0.122])
# Half the width of a mandarin, and how much that differs.
RADIUS, RADIUS_OFF = 0.0285, 0.002
# Up from the middle to where the stalk is cut, by the radius and in meters.
TOP, CUT = 0.84 * 0.93, 0.007
# Blades a little high leave some stalk; a little low they cut the peel.
RAISED = 0.0035
SURE, SURE_CUT = 0.35, 0.35


class Example:
    """The hand in the example."""

    def __init__(self, program: Path, seed: int, weather: str, arm: bool = False):
        command = [str(program), "--serve", "--seed", str(seed), "--width", str(WIDE)]
        command += ["--weather", weather] + ["--arm"] * arm
        self.arm = arm
        self.run = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def ask(self, what: dict) -> dict:
        self.run.stdin.write((json.dumps(what) + "\n").encode())
        self.run.stdin.flush()
        return json.loads(self.run.stdout.readline())

    def look(
        self, stand: np.ndarray, time_s: float, blades_rad: float, then: list[np.ndarray]
    ) -> tuple[dict, np.ndarray | None]:
        """Goes there, to go on to `then`, and takes a picture if it got there."""
        ask = {"look": stand.tolist(), "time_s": time_s, "blades_rad": blades_rad}
        answer = self.ask(ask | {"then": [s.tolist() for s in then]})
        if "size_px" not in answer:
            return answer, None
        data = self.run.stdout.read(WIDE * HIGH * 3)
        return answer, np.frombuffer(data, dtype=np.uint8).reshape(HIGH, WIDE, 3)

    def can(self, ways: list[np.ndarray]) -> bool:
        return not self.arm or self.ask({"can": [way.tolist() for way in ways]})["can"]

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


def holding(at: np.ndarray, turn: float, dip: float) -> np.ndarray:
    stand = np.array([0, 0, 0, turn, dip], dtype=float)
    stand[:3] = at - rotation(stand) @ GRIP
    return stand


def off(stand: np.ndarray, right: float, up: float, back: float) -> np.ndarray:
    moved = stand.copy()
    moved[:3] += rotation(stand) @ np.array([right, up, back])
    return moved


class Sight:
    """A fruit in one picture: its box, and its cut mark if there is one."""

    def __init__(self, stand: np.ndarray, box: np.ndarray, cuts: np.ndarray):
        self.stand = stand
        self.middle = np.array([box[0] + box[2], box[1] + box[3]]) / 2
        self.wide, self.high, self.sure = box[2] - box[0], box[3] - box[1], float(box[4])
        self.cut = None
        fits = [
            (abs(u - self.middle[0]), (u, v))
            for u, v, sure in cuts
            if sure > SURE_CUT
            and abs(u - self.middle[0]) < 0.5 * self.wide
            and -0.5 * self.high < v - box[1] < 0.35 * self.high
        ]
        if fits:
            self.cut = np.array(min(fits)[1])

    def guess(self) -> np.ndarray:
        """Where it is if it is as wide as most."""
        deep = 2 * FOCAL * RADIUS / self.wide
        (u, v) = self.middle
        p = np.array([(u - WIDE / 2) * deep / FOCAL, -(v - HIGH / 2) * deep / FOCAL, -deep])
        return self.stand[:3] + rotation(self.stand) @ p


def reckon(sights: list[Sight], start: np.ndarray) -> np.ndarray:
    """Middle and radius of the fruit that fit all sights best."""

    def misses(x: np.ndarray) -> np.ndarray:
        at, radius = x[:3], x[3]
        rows = [(radius - RADIUS) / RADIUS_OFF]
        for sight in sights:
            u, v, deep = to_picture(sight.stand, at)
            # Leaves before a fruit move the middle of its box and make it small.
            loose = 1.0 + 0.06 * sight.wide
            rows += [(sight.middle[0] - u) / loose, (sight.middle[1] - v) / loose]
            rows.append((sight.wide - 2 * FOCAL * radius / deep) / (1.0 + 0.10 * sight.wide))
            if sight.cut is not None:
                u, v, _ = to_picture(sight.stand, at + np.array([0, TOP * radius + CUT, 0]))
                rows += list((sight.cut - [u, v]) / 1.2)
        rows = np.array(rows)
        # Far misses count less.
        far = np.maximum(np.abs(rows), 2.0)
        return np.where(np.abs(rows) > 2, np.sign(rows) * np.sqrt(4 * far - 4), rows)

    x, damp = np.append(start, RADIUS), 1e-3
    now = misses(x)
    for _ in range(60):
        slope = np.stack([(misses(x + step) - now) / 1e-6 for step in 1e-6 * np.eye(4)], axis=1)
        normal = slope.T @ slope
        step = np.linalg.solve(normal + damp * np.diag(np.diag(normal)), -slope.T @ now)
        then = misses(x + step)
        if then @ then < now @ now:
            x, now, damp = x + step, then, max(damp / 5, 1e-9)
            if np.abs(step).max() < 1e-7:
                break
        else:
            damp *= 8
    return x


def reachable(p: np.ndarray) -> bool:
    return p[2] > 0.42 and 0.75 < p[1] < 1.5 and abs(p[0]) < 0.75


def ways_in(at: np.ndarray, others: list[np.ndarray]) -> list[tuple[float, float]]:
    """Turns and dips to come from, past the other fruits in sight, the best first."""
    best = []
    for turn in (-0.45, -0.2, 0.0, 0.2, 0.45):
        for dip in (0.1, 0.2, 0.32):
            stand = holding(at, turn, dip)
            back = rotation(stand)[:, 2]
            cost = abs(turn - 0.6 * at[0]) + 0.5 * abs(dip - 0.2)
            for other in others:
                for start, thick in ((at + 0.03 * back, 0.055), (stand[:3], 0.042)):
                    along = max((other - start) @ back, 0.0)
                    gap = np.linalg.norm(other - start - along * back) - thick - RADIUS
                    cost += 4.0 * (gap < 0) + max(0.0, 1.0 - gap / 0.03) * 0.3
            best.append((cost, turn, dip))
    return [(turn, dip) for _, turn, dip in sorted(best)]


def steps(at: np.ndarray, turn: float, dip: float) -> list[np.ndarray]:
    """Where the hand looks from on its way: to the sides first, which tells how far it is."""
    by = ((0.07, 0.0, 0.34), (-0.05, 0.03, 0.25), (0.0, 0.0, 0.16), (0.0, 0.0, 0.06))
    return [off(holding(at, turn, dip), *b) for b in by]


def by_color(picture: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Orange patches, each to be cut a little above its middle."""
    from find_fruit import by_color as patches

    boxes = patches(picture)
    boxes[:, 4] = 1.0
    wide = boxes[:, 2] - boxes[:, 0]
    over = boxes[:, 1] - wide * (CUT - 0.07 * 0.84 * RADIUS) / (2 * RADIUS)
    return boxes, np.stack([(boxes[:, 0] + boxes[:, 2]) / 2, over, boxes[:, 4]], axis=1)


class Picker:
    def __init__(self, example: Example, find):
        self.find = find
        self.example, self.time_s, self.tries = example, 0.0, []
        # Where something went wrong, not to be tried again.
        self.left: list[np.ndarray] = []
        # Where the hand ran into something, and from which side it came.
        self.ran_into: list[tuple[np.ndarray, float, float]] = []

    def look(
        self, stand: np.ndarray, blades_rad: float = 0.02, then: list[np.ndarray] = ()
    ) -> tuple[dict, list[Sight]]:
        answer, picture = self.example.look(stand, self.time_s, blades_rad, then)
        if picture is None:
            return answer, []
        boxes, cuts = self.find(picture)
        return answer, [Sight(stand, box, cuts) for box in boxes if box[4] > SURE]

    def side(self, at: np.ndarray, others: list[np.ndarray]) -> tuple[float, float] | None:
        """The best side to come from that the arm can, and where nothing was hit yet."""
        hit = [(t, d) for p, t, d in self.ran_into if np.linalg.norm(p - at) < 0.05]
        if len(hit) > 2:
            return None
        for turn, dip in ways_in(at, others):
            if any(abs(turn - t) < 0.3 and abs(dip - d) < 0.15 for t, d in hit):
                continue
            if self.example.can([*steps(at, turn, dip), holding(at, turn, dip)]):
                return turn, dip
        return None

    def choose(self, sights: list[Sight]) -> Sight | None:
        """The fruit that shows best and is near."""
        best = []
        for k, sight in enumerate(sights):
            at = sight.guess()
            if sight.cut is None or not reachable(at) or sight.wide < 9:
                continue
            if any(np.linalg.norm(at - other) < 0.07 for other in self.left):
                continue
            shape = abs(sight.high / sight.wide - 0.86)
            deep = np.linalg.norm(at - sight.stand[:3])
            best.append((sight.sure - shape - 0.5 * deep, k))
        return sights[max(best)[1]] if best else None

    def attempt(self, start: np.ndarray) -> str:
        """Looks from here and goes for a fruit. Says how that ended."""
        went, sights = self.look(start)
        if went.get("struck_before") and self.tries:
            self.tries[-1]["struck_back"] = self.tries[-1]["struck_back"] or went["struck_before"]
        first = self.choose(sights)
        if first is None:
            self.example.ask({"leave": True})
            return "nothing in reach"
        found, x = [first], np.append(first.guess(), RADIUS)
        side = self.side(x[:3], [s.guess() for s in sights if s is not first])
        if side is None:
            self.left.append(x[:3].copy())
            self.example.ask({"leave": True})
            return "no way there"
        turn, dip = side
        ways, drives, grips, hit = [start], [went], True, None
        for k in range(4):
            ahead = steps(x[:3], turn, dip)[k:] + [holding(x[:3], turn, dip)]
            stand, back = ahead[0], (0.34, 0.25, 0.16, 0.06)[k]
            went, seen = self.look(stand, 0.25 if back < 0.2 else 0.02, ahead[1:])
            if not went["reached"]:
                grips = False
                break
            ways.append(np.array(went.get("stopped", stand)))
            drives.append(went)
            self.time_s += went.get("took_s", 0.8)
            hit = went.get("touched")
            if hit:
                break
            u, v, deep = to_picture(stand, x[:3])
            wide = 2 * FOCAL * x[3] / deep
            near = [
                (math.hypot(s.middle[0] - u, s.middle[1] - v) / wide, k)
                for k, s in enumerate(seen)
                if 0.5 < s.wide / wide < 1.7
            ]
            # A first guess of the depth is off, and so is where it is seen next.
            if near and min(near)[0] < (1.3 if len(found) == 1 else 0.7):
                found.append(seen[min(near)[1]])
                x = reckon(found, x[:3])
            elif len(found) < 3:
                grips = False
                break
        cuts = sum(s.cut is not None for s in found)
        grips = bool(grips and not hit and cuts >= 2 and reachable(x[:3] + [0, 0, 0.02]))
        answer = {"holds": False}
        if grips:
            stand = off(holding(x[:3], turn, dip), 0.0, RAISED, 0.0)
            answer = self.example.ask({"grip": stand.tolist()})
            hit = answer.get("touched")
            if answer.get("reached", True):
                ways.append(np.array(answer.get("stopped", stand)))
                drives.append(answer)
            grips = not hit and answer.get("reached", True)
        if not grips:
            left = self.example.ask({"leave": True})
            answer |= {name: left.get(name) for name in ("struck_back", "felt")}
        holds = answer["holds"]
        if hit:
            self.ran_into.append((x[:3].copy(), turn, dip))
        elif not holds:
            self.left.append(x[:3].copy())
        self.time_s += 7.8 if holds else 4.4 if grips else 1.3
        self.tries.append(
            {
                "ways": [way.tolist() for way in ways],
                "took_s": [went.get("took_s", 0.8) for went in drives],
                "shoulders": [went.get("shoulder") for went in drives],
                "open": [went.get("open", False) for went in drives],
                "seen_next_to": [went.get("truth") for went in drives],
                "grips": grips,
                "holds": holds,
                "struck_back": answer.get("struck_back"),
                "touched": hit,
                "sights": len(found),
                "cut_marks": cuts,
                "truth": answer.get("truth"),
                "felt": answer.get("felt"),
            }
        )
        if hit:
            return f"ran into {hit}"
        return "holds" if holds else "gripped and has nothing" if grips else "turned around"


def places() -> list[np.ndarray]:
    """Where the hand looks at the tree from."""
    return [
        np.array([x, y, 1.42, -0.25 * x, 0.25])
        for y in (1.25, 1.45)
        for x in (0.0, 0.35, -0.35)
    ]


def harvest(args: argparse.Namespace, seed: int) -> None:
    import torch
    from find_fruit import find, load

    torch.set_num_threads(1)
    net = None if args.color else load(args.model)
    args.reports.mkdir(parents=True, exist_ok=True)
    example = Example(args.example, seed, args.weather, args.arm)
    picker = Picker(example, by_color if args.color else lambda picture: find(net, picture))
    idle, k = 0, 0
    most = (5 if args.arm else 3) * args.grips
    while sum(t["grips"] for t in picker.tries) < args.grips and k < 2 * most:
        if len(picker.tries) >= most:
            break
        ended = picker.attempt(places()[k % len(places())])
        print(seed, k, ended, flush=True)
        k += 1
        told = {"seed": seed, "weather": args.weather, "arm": args.arm, "tries": picker.tries}
        text = json.dumps(told, indent=1)
        (args.reports / f"tree-{seed:05}.json").write_text(text)
        idle = idle + 1 if ended in ("nothing in reach", "no way there") else 0
        if idle == 2 * len(places()):
            break
    example.close()


def summary(folder: Path) -> dict:
    tries = [t for f in sorted(folder.glob("tree-*.json")) for t in json.loads(f.read_text())["tries"]]
    grips = [t for t in tries if t["grips"]]
    had = [t["truth"] for t in grips if t["holds"]]
    near = [t["truth"] for t in grips if t["truth"]]
    offs = np.abs([t["off_m"] for t in near]) * 1000 if near else np.zeros((1, 3))
    clean = [t for t in had if not t["hurts"]]
    return {
        "trees": len(list(folder.glob("tree-*.json"))),
        "turned_around": len(tries) - len(grips),
        "of_those_ran_into_fruit_or_wood": sum(bool(t.get("touched")) for t in tries),
        "grips": len(grips),
        "no_fruit_in_hand": len(grips) - len(near),
        "picked": len(had),
        "picked_unhurt": len(clean),
        "struck_on_the_way_back": sum(bool(t.get("struck_back")) for t in tries),
        "of_those_past_everything": sum(not t["struck_twigs"] and not t["struck_fruits"] for t in clean),
        # Green twigs are thinner than this, and would bend.
        "of_those_through_a_fruit_or_wood_of_4_mm": sum(
            t["struck_fruits"] > 0 or t["thickest_twig_m"] > 0.004 for t in clean
        ),
        "not_between_fingers": sum(not t["between_fingers"] for t in near),
        "stalk_not_cut": sum(t["stub_m"] is None for t in near),
        "off_median_mm_right_up_back": np.median(offs, axis=0).round(1).tolist(),
        "off_most_mm_right_up_back": offs.max(axis=0).round(1).tolist(),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("example", type=Path, nargs="?")
    parser.add_argument("model", type=Path, nargs="?")
    parser.add_argument("reports", type=Path, nargs="?")
    parser.add_argument("--seeds", type=int, nargs="+", default=[2001])
    parser.add_argument("--grips", type=int, default=4, help="times to close the hand for a tree")
    parser.add_argument("--weather", choices=["dry", "rain", "snow"], default="dry")
    parser.add_argument("--color", action="store_true", help="go by orange patches, not the model")
    parser.add_argument("--arm", action="store_true", help="the hand is on an arm")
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
