"""Takes the street's form and colours, what stands on it and the scans, for Blender.

python3 scripts/street_film/street.py shibuya
"""

import sys, argparse
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).parents[1]))
import render_chase_scene as R, render_drive_scene as drive, painted_walls

area = sys.argv[1]
R.lay_walls = lambda *a: R.TRUNKS.append(trunks(*a))
R.tint = lambda c: c
kept = {}


def trunks(buildings, survey, middle):
    c = np.fromfile(buildings, "<f4").reshape(-1, 3, 3)
    side = np.linalg.norm(c - np.roll(c, 1, axis=1), axis=2).min(1)
    kept["survey"] = survey
    return c[side < painted_walls.TRUNK_M]


# Keep a sharp picture of the street and a denser one.
old = R.filled


def filled(total, count, sigmas):
    if total.shape[-1] == 3:
        kept["raw"] = (total.copy(), count.copy())
    return old(total, count, sigmas)


R.filled = filled
real = R.lay_ground


def lay(xyz, rgb, way):
    gone = real(xyz, rgb, way)
    kept["all"] = (xyz, rgb, gone)
    return gone


R.lay_ground = lay
R.load(argparse.Namespace(area=area, overlay=Path(f"target/near/{area}/overlay.json")))
lift = drive.LIFT[0]
G = R.GROUND
mid, fit = G["form"]
xyz, rgb, gone = kept["all"]
over = xyz[:, 2] - R.ground_at(xyz[:, :2])
near = np.hypot(*(xyz[:, :2] - mid).T) < 70
stand = near & (over > 0.2) & (over < 14)
pts, of, _ = drive.PILED
trunk = R.TRUNKS[0]
np.savez(
    f"target/chase-assets/street-{area}.npz",
    lift=lift,
    mid=mid,
    fit=fit,
    low=G["low"],
    fine=G["fine"],
    colour=G["colour"].astype(np.float32),
    count=kept["raw"][1],
    xyz=(xyz[stand] - [0, 0, lift]).astype(np.float32),
    rgb=rgb[stand],
    over=over[stand].astype(np.float32),
    piled=(pts - [0, 0, lift]).astype(np.float32),
    of=of,
    scans=(drive.SCANS[0] - [0, 0, lift]).astype(np.float32),
    starts=drive.STARTS,
    trunks=trunk,
)
print(
    area,
    "lift",
    lift,
    "stand",
    stand.sum(),
    "piled",
    len(pts),
    "trunk",
    len(trunk) / 12,
    "colour",
    G["colour"].shape,
    "filled",
    (kept["raw"][1] > 0).mean(),
)
