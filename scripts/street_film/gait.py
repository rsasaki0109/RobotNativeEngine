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


def reach(rig, bone, to):
    """Turns a limb from how it hangs at rest to point along `to`."""
    b = rig.data.bones[bone]
    return (b.tail_local - b.head_local).normalized().rotation_difference(Vector(to).normalized())


def arms(rig, want, act, t, speak, down, seed):
    """What the hands do while standing: hold a phone, talk along, rest in front."""
    if act == "phone":
        want["upperarm_r"] = reach(rig, "upperarm_r", (-0.16, -0.22, -0.95))
        fore = reach(rig, "lowerarm_r", (0.42, -0.80, 0.30 + 0.10 * down))
        want["lowerarm_r"] = fore
        want["hand_r"] = fore
    elif act == "talk":
        for side, s in (("l", 1), ("r", -1)):
            # The one who speaks moves the hands; the others hold them in front.
            beat = 0.5 + 0.5 * math.sin(3.1 * t + seed + s) * math.sin(1.3 * t + 2 * seed)
            lift = speak * (0.25 + 0.55 * beat) * (1.0 if s < 0 else 0.6)
            up = Vector((s * 0.20, 0.02 - 0.16 * lift, -0.96))
            fore = Vector((-s * (0.50 - 0.45 * lift), -0.62, -0.55 + 1.0 * lift))
            want["upperarm_" + side] = reach(rig, "upperarm_" + side, up)
            want["lowerarm_" + side] = reach(rig, "lowerarm_" + side, fore)
            want["hand_" + side] = want["lowerarm_" + side]


def pose(rig, phase, walk=1.0, look=0.0, act="walk", t=0.0, speak=0.0, down=0.0, seed=0.0):
    """People face -Y in their own frame. `phase` in strides, `walk` 0 stands.

    `act` is what they do while standing ("talk", "phone", "wait"), `t` the time, s,
    `speak` and `down` (0 to 1) how much they talk and look at the phone."""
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
        hang = rest.rotation_difference(Vector((s * 0.14, 0.02, -1)).normalized())
        bend = math.radians(14) + walk * max(0, swing) * 0.7 + math.radians(4)
        want["upperarm_" + side] = turn(X, -swing) @ hang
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
    nod = 0.03 + 0.42 * down
    if act != "walk":
        # Nobody stands quite still: the weight shifts, the chest breathes.
        shift = math.sin(0.55 * t + seed) + 0.5 * math.sin(0.23 * t + 2.3 * seed)
        breath = 0.012 * math.sin(1.5 * t + seed)
        want["pelvis"] = turn(Y, 0.025 * shift) @ turn(Z, 0.04 * shift)
        want["spine_02"] = turn(X, breath) @ turn(Y, -0.02 * shift)
        want["spine_03"] = turn(X, breath + 0.05 * down) @ turn(Z, 0.25 * look - 0.02 * shift)
        for side, s in (("l", 1), ("r", -1)):
            want["thigh_" + side] = turn(Y, 0.05 * s + 0.025 * shift) @ turn(X, 0.02 * s)
            want["calf_" + side] = turn(Y, 0.02 * s + 0.025 * shift) @ turn(X, 0.02 * s)
            want["foot_" + side] = turn(Z, 0.16 * s)
        arms(rig, want, act, t, speak, down, seed)
        nod += speak * 0.06 * math.sin(4.3 * t + seed) + 0.04 * math.sin(0.9 * t + seed)
        look += 0.10 * math.sin(0.7 * t + 1.7 * seed)
    want["neck_01"] = turn(Z, look * 0.4) @ turn(X, 0.4 * nod)
    want["head"] = turn(Z, look) @ turn(X, nod)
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
