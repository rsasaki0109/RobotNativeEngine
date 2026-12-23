"""Check the shipped meshes against RobotSim.scene() in body space. Requires numpy and node."""

from pathlib import Path
import json
import struct
import subprocess
import re

import numpy as np

HERE = Path(__file__).resolve().parent
LIMIT = 0.020
EPS = 1e-6
STEP = 0.010


def read(path):
    raw = path.read_bytes()
    magic, version, size, n, tag = struct.unpack_from("<4sIII4s", raw)
    assert (magic, version, size, tag) == (b"glTF", 2, len(raw), b"JSON")
    doc = json.loads(raw[20 : 20 + n])
    assert doc["asset"]["version"] == "2.0"
    assert not set(doc).intersection(
        ["animations", "skins", "extensionsUsed", "extensionsRequired"]
    )
    assert doc["scenes"][doc.get("scene", 0)]["nodes"] == [0]
    assert len(doc["nodes"]) == len(doc["meshes"]) == len(doc["buffers"]) == 1
    assert doc["nodes"][0].keys() <= {"mesh", "name"} and doc["nodes"][0]["mesh"] == 0
    assert "uri" not in doc["buffers"][0] and all("bufferView" in i for i in doc.get("images", []))
    length, tag = struct.unpack_from("<I4s", raw, 20 + n)
    assert tag == b"BIN\x00" and length == len(raw) - 28 - n

    def get(i):
        a = doc["accessors"][i]
        v = doc["bufferViews"][a["bufferView"]]
        dtype = {5126: "<f4", 5123: "<u2"}[a["componentType"]]
        cols = {"VEC3": 3, "SCALAR": 1}[a["type"]]
        offset = 28 + n + v.get("byteOffset", 0) + a.get("byteOffset", 0)
        return np.frombuffer(raw, dtype, a["count"] * cols, offset).reshape(-1, cols)

    meshes = []
    for prim in doc["meshes"][0]["primitives"]:
        assert prim["mode"] == 4
        pbr = doc["materials"][prim["material"]]["pbrMetallicRoughness"]
        assert 0 <= pbr["metallicFactor"] <= 1 and 0 < pbr["roughnessFactor"] <= 1
        ids = get(prim["indices"]).reshape(-1, 3)
        p, normals = [
            get(prim["attributes"][key]).astype(float)[ids] for key in ("POSITION", "NORMAL")
        ]
        assert np.allclose(np.linalg.norm(normals, axis=2), 1, atol=EPS)
        cross = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
        assert (np.einsum("ij,ikj->ik", cross, normals) > 0).all(), path
        meshes.append(p[:, :, [0, 2, 1]] * [1, -1, 1])
    return np.vstack(meshes)


def frame(part):
    x, y, z, w = part["quat"]
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * (w * k + k @ k)


def distance(p, part):
    """Signed distance to the actual convex solid, including the cylinder's local Y axis."""
    v = (p - part["pos"]) @ frame(part)
    kind = part["kind"]
    if kind == "ball":
        return np.linalg.norm(v, axis=-1) - part["size"][0]
    if kind == "cylinder":
        v = np.stack((np.hypot(v[..., 0], v[..., 2]), v[..., 1]), axis=-1)
    else:
        assert kind == "box"
    q = abs(v) - part["size"]
    return np.linalg.norm(q.clip(min=0), axis=-1) + np.minimum(q.max(axis=-1), 0)


def check_outside(t, parts):
    # A triangle with all corners inside one convex offset is entirely inside.
    # Bisect triangles spanning multiple parts until each has such a certificate.
    for _ in range(24):
        if not len(t):
            return
        d = np.stack([distance(t, part) for part in parts])
        worst = d.min(axis=0)
        assert worst.max() <= LIMIT + EPS, (
            "outside",
            worst.max(),
            t.reshape(-1, 3)[worst.argmax()],
        )
        t = t[d.max(axis=2).min(axis=0) > LIMIT + EPS]
        if not len(t):
            return
        i = np.linalg.norm(t - np.roll(t, -1, axis=1), axis=2).argmax(axis=1)
        a, b, c = t[np.arange(len(t))[:, None], (i[:, None] + np.arange(3)) % 3].transpose(1, 0, 2)
        m = (a + b) / 2
        t = np.concatenate((np.stack((a, m, c), 1), np.stack((m, b, c), 1)))
    raise AssertionError("Unresolved spanning triangles")


def samples(part):
    """Cover all faces, rims and corners, including the undersides."""

    def line(r):
        return np.linspace(-r, r, 1 + int(np.ceil(2 * r / STEP)))

    size = part["size"]

    def circle(r):
        return np.linspace(0, 2 * np.pi, 1 + 4 * int(np.ceil(np.pi * r / (2 * STEP))))

    def local():
        if part["kind"] == "box":
            for i in range(3):
                a, b = np.meshgrid(line(size[(i + 1) % 3]), line(size[(i + 2) % 3]))
                for side in [-1, 1]:
                    yield np.roll(
                        np.column_stack((np.full(a.size, size[i] * side), a.ravel(), b.ravel())),
                        i,
                        axis=1,
                    )
        elif part["kind"] == "ball":
            r = size[0]
            a, b = np.meshgrid(circle(r), circle(r) / 2)
            yield r * np.stack(
                (np.sin(a) * np.sin(b), np.cos(a) * np.sin(b), np.cos(b)), 2
            ).reshape(-1, 3)
        else:
            r, h = size
            a, y = np.meshgrid(circle(r), line(h))
            yield np.stack((r * np.sin(a), y, r * np.cos(a)), 2).reshape(-1, 3)
            a, rho = np.meshgrid(circle(r), np.linspace(0, r, 1 + int(np.ceil(r / STEP))))
            for sign in (-1, 1):
                yield np.stack(
                    (rho * np.sin(a), np.full_like(a, h * sign), rho * np.cos(a)), 2
                ).reshape(-1, 3)

    for points in local():
        yield points @ frame(part).T + part["pos"]


def dot(a, b):
    return np.einsum("...i,...i->...", a, b)


def covered(points, tri):
    """Exact point to triangle distance, grouped spatially to bound memory."""
    lo, hi = points.min(0), points.max(0)
    limit = LIMIT + EPS
    tri = tri[((tri.max(1) >= lo - limit) & (tri.min(1) <= hi + limit)).all(1)]
    if len(tri) * len(points) > 80000 and len(points) > 8:
        axis = (hi - lo).argmax()
        left = points[:, axis] < (lo[axis] + hi[axis]) / 2
        if left.any() and not left.all():
            covered(points[left], tri)
            covered(points[~left], tri)
            return
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    relative = points[:, None] - tri[:, 0]
    inside = dot(relative, normal) ** 2 <= limit**2 * dot(normal, normal)
    edge_hit = np.zeros(len(points), dtype=bool)
    for i in range(3):
        edge = tri[:, (i + 1) % 3] - tri[:, i]
        rel = points[:, None] - tri[:, i]
        inside &= dot(rel, np.cross(normal, edge)) >= 0
        u = (dot(rel, edge) / dot(edge, edge)).clip(0, 1)
        v = rel - u[:, :, None] * edge
        edge_hit |= (dot(v, v) <= limit**2).any(1)
    missing = ~(inside.any(1) | edge_hit)
    assert not missing.any(), ("uncovered", points[missing][0])


def contact(t, axis, sign, height, lo, hi, coverage, edge):
    """Require the contact plane at the right location across the whole working footprint.

    A point at the correct height is insufficient. Check the coplanar area, both
    spans and the outline, allowing only edge rounding or gaps between ribs.
    """
    h = t[:, :, axis] * sign
    assert abs(h.max() - height) < EPS
    face = t[(abs(h - height) < EPS).all(1)]
    square_m = np.cross(face[:, 1] - face[:, 0], face[:, 2] - face[:, 0])[:, axis].sum() * sign / 2
    xy = np.delete(face, axis, axis=2).reshape(-1, 2)
    assert np.all(abs(xy.min(0) - lo) <= edge + EPS)
    assert np.all(abs(xy.max(0) - hi) <= edge + EPS)
    area = np.prod(np.subtract(hi, lo))
    assert coverage * area <= square_m <= area + EPS, (height, square_m, area)


def main():
    scene = json.loads(subprocess.check_output(["node", HERE / "scene.cjs"]))
    tops = {s["name"]: s for s in scene["layout"]["surfaces"]}
    files = {p.stem: read(p) for p in sorted((HERE.parent / "models").glob("*.glb"))}
    size = sum((HERE.parent / "models" / (key + ".glb")).stat().st_size for key in files)
    count = sum(map(len, files.values()))
    assert count <= 250000 and size <= 8000000, (count, size)
    used = set()
    drawn = 0
    for body in scene["bodies"]:
        name, parts = body["name"], body["parts"]
        key = re.sub(" (left|right|1|2)$", "", name).replace(" ", "_")
        used.add(key)
        t = files[key]
        drawn += len(t)
        if name.endswith(" right"):
            t = t * [1, -1, -1]
        print(name, len(t), flush=True)
        check_outside(t, parts)
        for part in parts:
            for p in samples(part):
                for other in parts:
                    if other is not part:
                        p = p[distance(p, other) >= -EPS]
                if len(p):
                    covered(p, t)
        if name in tops:
            top = tops[name]
            contact(t, 2, 1, top["height_m"], top["min"], top["max"], 0.95, 0.005)
        if name == "floor":
            p = np.array(parts[0]["pos"])
            half = np.array(parts[0]["size"])
            contact(t, 2, 1, p[2] + half[2], (p - half)[:2], (p + half)[:2], 0.999, 0)
        if name.startswith("robot finger"):
            x, y, z = parts[0]["size"]
            cx, cy, cz = parts[0]["pos"]
            sign = -1 if name.endswith("left") else 1
            contact(t, 1, sign, y + sign * cy, [cx - x, cz - z], [cx + x, cz + z], 0.9, 0.0002)
    assert used == set(files) and drawn <= 250000
    print(f"{count} triangles ({drawn} instanced), {size} bytes")


if __name__ == "__main__":
    main()
