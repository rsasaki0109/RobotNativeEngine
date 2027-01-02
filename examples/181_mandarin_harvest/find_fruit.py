"""Learns to find mandarins and where to cut their stalks, from rendered
pictures alone, and tests that on trees it has not seen and on photos.

    python3 find_fruit.py train DATA MODEL.pt [--takes 70] [--steps 3000]
    python3 find_fruit.py test DATA MODEL.pt
    python3 find_fruit.py photos FOLDER MODEL.pt
    python3 find_fruit.py show MODEL.pt OUTPUT.png PICTURE...

DATA is what the example writes, for instance with `--dataset DATA --seed 1001
--episodes 70 --stills 12 --picks 3 --hz 4 --samples 6 --width 384`. FOLDER has
photos and a `boxes.json`: a list of `[file, [[left, top, width, height], ...]]`.
Needs PyTorch, NumPy and Pillow. The same seed gives the same model on the same
machine.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image, ImageDraw
from torch import nn

WIDE, HIGH = 384, 216
STEP = 4
# Fruits smaller than this, or that show less, are neither asked for nor wrong.
LEAST_PX = 7
LEAST_SHOWN = 0.25
CUT_WITHIN_M = 1.0


class Block(nn.Module):
    def __init__(self, n: int):
        super().__init__()
        self.body = nn.Sequential(
            nn.Conv2d(n, n, 3, padding=1, bias=False),
            nn.BatchNorm2d(n),
            nn.ReLU(),
            nn.Conv2d(n, n, 3, padding=1, bias=False),
            nn.BatchNorm2d(n),
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return F.relu(x + self.body(x))


def down(a: int, b: int) -> nn.Sequential:
    return nn.Sequential(
        nn.Conv2d(a, b, 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(b), nn.ReLU()
    )


class Finder(nn.Module):
    """Maps at a quarter of the size: fruit, its size and place, and cuts."""

    def __init__(self) -> None:
        super().__init__()
        sizes = [24, 40, 72, 112, 160]
        self.stages = nn.ModuleList()
        last = 3
        for k, n in enumerate(sizes):
            blocks = [] if k == 0 else [Block(n) for _ in range(2)]
            self.stages.append(nn.Sequential(down(last, n), *blocks))
            last = n
        self.sides = nn.ModuleList(nn.Conv2d(n, 48, 1) for n in sizes[1:])
        self.join = nn.ModuleList(Block(48) for _ in sizes[1:])
        self.head = nn.Sequential(nn.Conv2d(48, 48, 3, padding=1), nn.ReLU(), nn.Conv2d(48, 6, 1))
        with torch.no_grad():
            self.head[-1].bias[[0, 5]] = -4.0

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        x = (x - 0.4) / 0.25
        seen = []
        for stage in self.stages:
            x = stage(x)
            seen.append(x)
        up = None
        for side, join, x in reversed(list(zip(self.sides, self.join, seen[1:]))):
            x = side(x)
            if up is not None:
                x = x + F.interpolate(up, size=x.shape[-2:], mode="nearest")
            up = join(x)
        return self.head(up)


class Takes:
    """Pictures and labels of a folder, read once."""

    def __init__(self, folder: Path, count: int | None = None, skips_far: bool = False):
        self.pictures, self.labels = [], []
        for file in sorted(folder.glob("episode-*/episode.json"))[:count]:
            for k, frame in enumerate(json.loads(file.read_text())["frames"]):
                picture = Image.open(file.parent / f"rgb-{k:04}.png").convert("RGB")
                assert picture.size == (WIDE, HIGH), picture.size
                self.pictures.append(np.asarray(picture))
                self.labels.append(labels(frame, skips_far))


def labels(frame: dict, skips_far: bool = False) -> dict[str, np.ndarray]:
    """Boxes with whether they count, and cuts with whether they are seen. A cut that is
    too far is wrong to mark, or if `skips_far`, like one that is not seen."""
    boxes, cuts = [], []
    for fruit in frame["fruits"]:
        left, top, right, low = fruit["box_px"]
        big = min(right - left, low - top) >= LEAST_PX
        boxes.append([left, top, right, low, big and fruit["shows"] >= LEAST_SHOWN])
        cut = fruit["cut"]
        near = cut and cut["depth_m"] < CUT_WITHIN_M
        if cut and (near or skips_far):
            mm_a_px = 1000 * cut["depth_m"] / frame["camera"]["fx_px"]
            seen = near and cut["seen"]
            cuts.append([*cut["px"], seen, fruit["number"] == frame["target"], mm_a_px])
    return {
        "boxes": np.array(boxes, dtype=np.float32).reshape(-1, 5),
        "cuts": np.array(cuts, dtype=np.float32).reshape(-1, 5),
    }


def vary(picture: np.ndarray, marks: dict, chance: np.random.Generator):
    """Another crop, mirror, color and sharpness of the same picture."""
    boxes, cuts = marks["boxes"].copy(), marks["cuts"].copy()
    size = math.exp(chance.uniform(math.log(0.5), math.log(1.9)))
    x, y = [chance.uniform(min(0, a), max(0, a)) for a in (WIDE - WIDE / size, HIGH - HIGH / size)]
    image = Image.fromarray(picture).transform(
        (WIDE, HIGH), Image.Transform.AFFINE, (1 / size, 0, x, 0, 1 / size, y), Image.Resampling.BILINEAR
    )
    moved = (np.asarray(image, dtype=np.float32) / 255.0).copy()
    boxes[:, [0, 2]] = (boxes[:, [0, 2]] - x) * size
    boxes[:, [1, 3]] = (boxes[:, [1, 3]] - y) * size
    cuts[:, 0], cuts[:, 1] = (cuts[:, 0] - x) * size, (cuts[:, 1] - y) * size
    whole = np.maximum((boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1]), 1.0)
    boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, WIDE)
    boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, HIGH)
    w, h = boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1]
    boxes[:, 4] *= (w * h > 0.3 * whole) & (np.minimum(w, h) >= LEAST_PX)
    boxes = boxes[(w > 1) & (h > 1)]
    if chance.random() < 0.5:
        moved = moved[:, ::-1].copy()
        boxes[:, [0, 2]] = WIDE - boxes[:, [2, 0]]
        cuts[:, 0] = WIDE - cuts[:, 0]
    gray = moved.mean(axis=2, keepdims=True)
    moved = gray + (moved - gray) * chance.uniform(0.5, 1.4)
    moved = moved * chance.uniform(0.8, 1.2, 3).astype(np.float32)
    moved = np.clip(moved * chance.uniform(0.6, 1.5), 0, 1) ** chance.uniform(0.7, 1.4)
    if chance.random() < 0.3:
        small = Image.fromarray((moved * 255).astype(np.uint8))
        part = chance.uniform(0.4, 0.9)
        small = small.resize((int(WIDE * part), int(HIGH * part))).resize((WIDE, HIGH))
        moved = np.asarray(small, dtype=np.float32) / 255.0
    moved = moved + chance.normal(0, chance.uniform(0, 0.04), moved.shape)
    return np.clip(moved, 0, 1).astype(np.float32), {"boxes": boxes, "cuts": cuts}


def wanted(marks: dict) -> tuple[np.ndarray, np.ndarray]:
    """What the maps are to be, and how much each place counts."""
    w, h = WIDE // STEP, HIGH // STEP
    maps = np.zeros((6, h, w), dtype=np.float32)
    counts = np.ones((3, h, w), dtype=np.float32)
    counts[1] = 0
    row, column = np.mgrid[0:h, 0:w]
    for left, top, right, low, good in marks["boxes"]:
        x, y = (left + right) / 2 / STEP, (top + low) / 2 / STEP
        i, j = min(int(x), w - 1), min(int(y), h - 1)
        if not good:
            a, b = int(left / STEP), int(top / STEP)
            counts[0, b : int(low / STEP) + 1, a : int(right / STEP) + 1] = 0
            continue
        spread = max(0.14 * (right - left + low - top) / 2 / STEP, 0.7)
        bell = np.exp(-((row - j) ** 2 + (column - i) ** 2) / (2 * spread**2))
        maps[0] = np.maximum(maps[0], bell)
        maps[1:5, j, i] = [math.log(right - left), math.log(low - top), x - i, y - j]
        counts[:2, j, i] = 1
    for x, y, seen, *_ in marks["cuts"]:
        x, y = x / STEP, y / STEP
        if not (0 <= x < w and 0 <= y < h):
            continue
        off = (row + 0.5 - y) ** 2 + (column + 0.5 - x) ** 2
        if seen:
            maps[5] = np.maximum(maps[5], np.exp(-off / (2 * 0.8**2)))
        else:
            counts[2][off < 9] = 0
    return maps, counts


def spots_loss(guess: torch.Tensor, want: torch.Tensor, counts: torch.Tensor, sure: float):
    """Focal loss on a map of bells."""
    p = torch.sigmoid(guess).clamp(1e-5, 1 - 1e-5)
    middle = want > sure
    hit = -((1 - p) ** 2) * p.log() * middle * want
    miss = -((1 - want) ** 4) * p**2 * (1 - p).log() * ~middle
    return ((hit + miss) * counts).sum() / middle.sum().clamp(min=1)


def train(args: argparse.Namespace) -> None:
    torch.manual_seed(args.seed)
    chance = np.random.default_rng(args.seed)
    takes = Takes(args.data, args.takes, args.skip_far)
    net = Finder()
    print(f"{len(takes.pictures)} pictures, {sum(p.numel() for p in net.parameters())} weights")
    learn = torch.optim.AdamW(net.parameters(), lr=args.rate, weight_decay=1e-4)
    plan = torch.optim.lr_scheduler.OneCycleLR(learn, args.rate, args.steps, pct_start=0.1)
    begin, mean = time.time(), None
    for step in range(1, args.steps + 1):
        batch = []
        for k in chance.integers(0, len(takes.pictures), args.batch):
            picture, marks = vary(takes.pictures[k], takes.labels[k], chance)
            batch.append((picture.transpose(2, 0, 1), *wanted(marks)))
        picture, maps, counts = (torch.from_numpy(np.stack(part)) for part in zip(*batch))
        guess = net(picture)
        fruit = spots_loss(guess[:, 0], maps[:, 0], counts[:, 0], 0.999)
        cut = spots_loss(guess[:, 5], maps[:, 5], counts[:, 2], 0.8)
        here = counts[:, 1:2]
        off = (guess[:, 1:5] - maps[:, 1:5]).abs() * here
        loss = fruit + cut + off.sum() / here.sum().clamp(min=1)
        learn.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 10.0)
        learn.step()
        plan.step()
        mean = loss.item() if mean is None else 0.98 * mean + 0.02 * loss.item()
        if step % 100 == 0:
            print(f"{step} loss {mean:.3f} {time.time() - begin:.0f} s", flush=True)
    torch.save(net.state_dict(), args.model)


def peaks(heat: torch.Tensor, least: float) -> torch.Tensor:
    top = F.max_pool2d(heat[None, None], 3, 1, 1)[0, 0]
    return ((heat == top) & (heat > least)).nonzero()


@torch.no_grad()
def find(net: Finder, picture: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Boxes and cuts in a picture, each with how sure it is, surest first."""
    x = torch.from_numpy(picture.transpose(2, 0, 1).astype(np.float32) / 255.0)[None]
    maps = net(x)[0]
    fruit, cut = torch.sigmoid(maps[0]), torch.sigmoid(maps[5])
    boxes = []
    for j, i in peaks(fruit, 0.05).tolist():
        w, h, x, y = maps[1:5, j, i].tolist()
        w, h, x, y = math.exp(min(w, 7)), math.exp(min(h, 7)), (i + x) * STEP, (j + y) * STEP
        boxes.append([x - w / 2, y - h / 2, x + w / 2, y + h / 2, fruit[j, i].item()])
    cuts = []
    around = F.pad(cut[None, None], (1, 1, 1, 1))[0, 0]
    for j, i in peaks(cut, 0.1).tolist():
        part = around[j : j + 3, i : i + 3]
        shift = torch.tensor([-1.0, 0.0, 1.0])
        x = (part.sum(0) * shift).sum() / part.sum()
        y = (part.sum(1) * shift).sum() / part.sum()
        cuts.append([(i + 0.5 + x.item()) * STEP, (j + 0.5 + y.item()) * STEP, cut[j, i].item()])
    boxes = np.array(boxes, dtype=np.float32).reshape(-1, 5)
    boxes = boxes[np.argsort(-boxes[:, 4])]
    kept: list[np.ndarray] = []
    for box in boxes:
        if all(overlap(box, other) < 0.5 for other in kept):
            kept.append(box)
    cuts = np.array(cuts, dtype=np.float32).reshape(-1, 3)
    return np.array(kept, dtype=np.float32).reshape(-1, 5), cuts[np.argsort(-cuts[:, 2])]


def overlap(a: np.ndarray, b: np.ndarray) -> float:
    w = min(a[2], b[2]) - max(a[0], b[0])
    h = min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0
    area = lambda box: (box[2] - box[0]) * (box[3] - box[1])
    return float(w * h / (area(a) + area(b) - w * h))


def by_color(picture: np.ndarray) -> np.ndarray:
    """What one finds by color alone: orange patches, the larger the surer."""
    hsv = np.asarray(Image.fromarray(picture).convert("HSV"), dtype=np.int32)
    mask = (hsv[..., 0] > 7) & (hsv[..., 0] < 32) & (hsv[..., 1] > 140) & (hsv[..., 2] > 90)
    mask, boxes = mask.copy(), []
    for row, column in np.argwhere(mask):
        if not mask[row, column]:
            continue
        mask[row, column] = False
        todo, cells = [(row, column)], []
        while todo:
            y, x = todo.pop()
            cells.append((y, x))
            for v, u in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= v < mask.shape[0] and 0 <= u < mask.shape[1] and mask[v, u]:
                    mask[v, u] = False
                    todo.append((v, u))
        ys, xs = zip(*cells)
        boxes.append([min(xs), min(ys), max(xs) + 1, max(ys) + 1, len(cells)])
    boxes = np.array(boxes, dtype=np.float32).reshape(-1, 5)
    boxes = boxes[np.minimum(boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1]) >= LEAST_PX]
    return boxes[np.argsort(-boxes[:, 4])]


def score(found: list[np.ndarray], true: list[np.ndarray], least: float = 0.5) -> dict[str, float]:
    """Average precision, and the best balance of found and right."""
    marks, total = [], 0
    for boxes, truth in zip(found, true):
        total += int(truth[:, 4].sum())
        taken = set()
        for box in boxes:
            fits = [(overlap(box, t), k) for k, t in enumerate(truth) if k not in taken and t[4]]
            best, k = max(fits, default=(0.0, -1))
            if best >= least:
                taken.add(k)
                marks.append((box[4], 1))
            elif not any(covered(box, t) for t in truth if not t[4]):
                marks.append((box[4], 0))
    marks.sort(key=lambda mark: -mark[0])
    right = np.cumsum([mark[1] for mark in marks])
    precision = right / np.arange(1, len(marks) + 1)
    recall = right / max(total, 1)
    fall = np.maximum.accumulate(precision[::-1])[::-1]
    both = 2 * precision * recall / np.maximum(precision + recall, 1e-9)
    at = int(both.argmax())
    return {
        "fruits": total,
        "ap50": float(np.sum(np.diff(recall, prepend=0.0) * fall)),
        "found": float(recall[at]),
        "right": float(precision[at]),
        "from": float(marks[at][0]),
    }


def covered(box: np.ndarray, other: np.ndarray) -> bool:
    """Whether most of a box is on one that does not count."""
    w = min(box[2], other[2]) - max(box[0], other[0])
    h = min(box[3], other[3]) - max(box[1], other[1])
    return w > 0 and h > 0 and w * h > 0.4 * (box[2] - box[0]) * (box[3] - box[1])


def cuts_off(net: Finder, takes: Takes, sure: float = 0.35) -> dict[str, float]:
    """How many of the cuts in sight it finds, how many of its marks are right,
    and how far those are off across the view. Each mark fits one cut at most;
    a mark by a cut that is hidden is neither right nor wrong."""
    total, right, wrong, targets, of_targets, off_px, off_mm = 0, 0, 0, 0, 0, [], []
    for picture, marks in zip(takes.pictures, takes.labels):
        true = [cut for cut in marks["cuts"] if 0 <= cut[0] < WIDE and 0 <= cut[1] < HIGH]
        seen = [cut for cut in true if cut[2]]
        total += len(seen)
        targets += sum(bool(cut[3]) for cut in seen)
        left = list(range(len(seen)))
        for u, v, mark in find(net, picture)[1]:
            if mark <= sure:
                continue
            far, k = min(
                ((math.hypot(seen[k][0] - u, seen[k][1] - v), k) for k in left), default=(1e9, -1)
            )
            if far < 4:
                left.remove(k)
                right += 1
                of_targets += bool(seen[k][3])
                off_px.append(far)
                off_mm.append(far * seen[k][4])
            elif not any(math.hypot(x - u, y - v) < 8 for x, y, clear, *_ in true if not clear):
                wrong += 1
    return {
        "cuts": total,
        "found": right / max(total, 1),
        "right": right / max(right + wrong, 1),
        "targets": targets,
        "targets_found": of_targets / max(targets, 1),
        "median_px": float(np.median(off_px)) if off_px else math.nan,
        "median_mm": float(np.median(off_mm)) if off_mm else math.nan,
        "most_mm": float(np.max(off_mm)) if off_mm else math.nan,
    }


def load(path: Path) -> Finder:
    net = Finder()
    net.load_state_dict(torch.load(path, weights_only=True))
    return net.eval()


def test(args: argparse.Namespace) -> None:
    takes = Takes(args.data)
    net = load(args.model)
    true = [marks["boxes"] for marks in takes.labels]
    print("finder", score([find(net, picture)[0] for picture in takes.pictures], true))
    print("color ", score([by_color(picture) for picture in takes.pictures], true))
    print("cuts  ", cuts_off(net, takes))


def fit(photo: Image.Image) -> tuple[np.ndarray, float]:
    """A photo in the size of the pictures, with gray beside it."""
    size = min(WIDE / photo.width, HIGH / photo.height)
    small = photo.convert("RGB").resize((round(photo.width * size), round(photo.height * size)))
    whole = Image.new("RGB", (WIDE, HIGH), (100, 100, 100))
    whole.paste(small, (0, 0))
    return np.asarray(whole), size


def photos(args: argparse.Namespace) -> None:
    net, pictures, true = load(args.model), [], []
    for name, boxes in json.loads((args.data / "boxes.json").read_text()):
        picture, size = fit(Image.open(args.data / name))
        pictures.append(picture)
        rows = []
        for x, y, w, h in boxes:
            w, h = w * size, h * size
            rows.append([x * size, y * size, x * size + w, y * size + h, min(w, h) >= LEAST_PX])
        true.append(np.array(rows, dtype=np.float32).reshape(-1, 5))
    print("finder", score([find(net, picture)[0] for picture in pictures], true))
    print("color ", score([by_color(picture) for picture in pictures], true))


def drawn(net: Finder, picture: np.ndarray, sure: float = 0.35) -> Image.Image:
    image = Image.fromarray(picture).resize((2 * WIDE, 2 * HIGH), Image.Resampling.LANCZOS)
    pen = ImageDraw.Draw(image)
    boxes, cuts = find(net, picture)
    for box in boxes[boxes[:, 4] > sure]:
        pen.rectangle([2 * float(x) for x in box[:4]], outline=(0, 220, 255), width=2)
    for x, y, _ in cuts[cuts[:, 2] > sure]:
        x, y = 2 * float(x), 2 * float(y)
        pen.line([x - 9, y, x + 9, y], fill=(255, 30, 60), width=3)
        pen.line([x, y - 9, x, y + 9], fill=(255, 30, 60), width=3)
    return image


def show(args: argparse.Namespace) -> None:
    net = load(args.model)
    images = [drawn(net, fit(Image.open(path))[0]) for path in args.pictures]
    across = math.ceil(math.sqrt(len(images)))
    rows = math.ceil(len(images) / across)
    sheet = Image.new("RGB", (across * 2 * WIDE, rows * 2 * HIGH))
    for k, image in enumerate(images):
        sheet.paste(image, (k % across * 2 * WIDE, k // across * 2 * HIGH))
    sheet.save(args.output)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parts = parser.add_subparsers(required=True)
    part = parts.add_parser("train")
    part.add_argument("data", type=Path)
    part.add_argument("model", type=Path)
    part.add_argument("--takes", type=int, help="only the first so many takes")
    part.add_argument("--skip-far", action="store_true", help="no mark is wrong far away")
    part.add_argument("--steps", type=int, default=3000)
    part.add_argument("--batch", type=int, default=8)
    part.add_argument("--rate", type=float, default=2e-3)
    part.add_argument("--seed", type=int, default=0)
    part.set_defaults(run=train)
    for name, run in (("test", test), ("photos", photos)):
        part = parts.add_parser(name)
        part.add_argument("data", type=Path)
        part.add_argument("model", type=Path)
        part.set_defaults(run=run)
    part = parts.add_parser("show")
    part.add_argument("model", type=Path)
    part.add_argument("output", type=Path)
    part.add_argument("pictures", type=Path, nargs="+")
    part.set_defaults(run=show)
    args = parser.parse_args()
    args.run(args)


if __name__ == "__main__":
    main()
