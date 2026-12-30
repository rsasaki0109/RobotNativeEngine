"""Walks MPFB people: joint angles of normal gait over the stride."""

import math
import numpy as np
from mathutils import Quaternion, Vector

CYCLE = np.arange(0, 101, 5) / 100
# Sagittal angles over a stride from heel strike, degrees (normal adult gait).
HIP = [30, 28, 25, 21, 16, 11, 6, 1, -4, -8, -10, -9, -5, 3, 12, 19, 25, 29, 31, 31, 30]
KNEE = [5, 11, 16, 18, 16, 12, 9, 6, 5, 7, 12, 22, 38, 52, 60, 61, 54, 38, 20, 7, 5]
ANKLE = [0, -5, -4, 0, 3, 5, 6, 8, 9, 10, 7, -3, -14, -17, -12, -5, 0, 2, 2, 1, 0]


def at(table, u):
    return math.radians(float(np.interp(u % 1.0, CYCLE, table)))


def turn(axis, a):
    return Quaternion(axis, a)


X = Vector((1, 0, 0))
Y = Vector((0, 1, 0))
Z = Vector((0, 0, 1))


def pose(rig, phase, walk=1.0, seed=0.0, look=0.0):
    """People face -Y in their own frame. `phase` in strides, `walk` 0 stands."""
    want = {}
    # Rotation about +X by a positive angle swings a hanging limb toward +Y (back).
    for side, p in (("l", phase), ("r", phase + 0.5)):
        h, k, a = (at(t, p) * walk for t in (HIP, KNEE, ANKLE))
        out = 0.02 if side == "l" else -0.02
        want["thigh_" + side] = turn(X, -h) @ turn(Y, out)
        want["calf_" + side] = turn(X, -h + k) @ turn(Y, out)
        want["foot_" + side] = turn(X, -h + k - a) @ turn(Z, (0.1 if side == "l" else -0.1))
        swing = math.radians(19) * math.cos(2 * math.pi * (p + 0.5)) * walk + math.radians(3)
        s = 1 if side == "l" else -1
        b = rig.data.bones["upperarm_" + side]
        rest = (b.tail_local - b.head_local).normalized()
        down = rest.rotation_difference(Vector((s * 0.14, 0.02, -1)).normalized())
        bend = math.radians(14) + walk * max(0, swing) * 0.7 + math.radians(4)
        want["upperarm_" + side] = turn(X, -swing) @ down
        fore = rig.data.bones["lowerarm_" + side]
        along = (
            (fore.tail_local - fore.head_local)
            .normalized()
            .rotation_difference(Vector((s * 0.07, 0.02, -1)).normalized())
        )
        want["lowerarm_" + side] = turn(X, -swing - bend) @ along
        want["hand_" + side] = turn(X, -swing - bend - 0.08) @ along
    sway = math.sin(2 * math.pi * phase) * walk
    want["pelvis"] = turn(Z, 0.07 * math.cos(2 * math.pi * phase) * walk) @ turn(Y, 0.03 * sway)
    want["spine_01"] = turn(X, -0.02) @ turn(Z, 0)
    want["spine_02"] = turn(X, -0.03 * walk) @ turn(Z, -0.05 * math.cos(2 * math.pi * phase) * walk)
    want["spine_03"] = turn(X, -0.04 * walk) @ turn(Z, -0.09 * math.cos(2 * math.pi * phase) * walk)
    want["neck_01"] = turn(Z, look * 0.4)
    want["head"] = turn(Z, look) @ turn(X, 0.03)
    # Fingers a little bent.
    whole = {}
    heads = {}
    for b in rig.data.bones:
        parent = b.parent.name if b.parent else None
        over = whole[parent] if parent else Quaternion()
        d = want.get(b.name)
        if d is None:
            d = over
            if any(f in b.name for f in ("index", "middle", "ring", "pinky")):
                rest = b.matrix_local.to_quaternion()
                d = over @ rest @ turn(X, 0.28) @ rest.inverted()
        whole[b.name] = d
        heads[b.name] = (
            (heads[parent] + over @ (b.head_local - b.parent.head_local))
            if parent
            else b.head_local.copy()
        )
        rest = b.matrix_local.to_quaternion()
        pb = rig.pose.bones[b.name]
        pb.rotation_mode = "QUATERNION"
        pb.rotation_quaternion = rest.inverted() @ over.inverted() @ d @ rest
    # The lower foot stands on the ground.
    low = 1e9
    for s in "lr":
        b = rig.data.bones["foot_" + s]
        h = b.head_local
        for p in (Vector((h.x, h.y + 0.05, 0.0)), Vector((h.x, h.y - 0.15, 0.0))):
            low = min(low, (heads[b.name] + whole[b.name] @ (p - h)).z)
    return -low
