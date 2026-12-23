"""Small indexed, single-node GLB writer. Construction coordinates are millimetres, Z up."""

from collections import defaultdict
from contextlib import contextmanager
from math import sin, cos, radians
from pathlib import Path
import json
import struct
import zlib

import numpy as np


def png(pixels):
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

    h, w = pixels.shape[:2]
    header = struct.pack(">IIBBBBB", w, h, 8, 2 if pixels.ndim == 3 else 0, 0, 0, 0)
    raw = b"".join(b"\0" + row.tobytes() for row in pixels.astype("u1"))
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(raw, 9))
        + chunk(b"IEND", b"")
    )


def rotation(axis, degrees):
    m = np.eye(3)
    i, j = (axis + 1) % 3, (axis + 2) % 3
    c, s = cos(radians(degrees)), sin(radians(degrees))
    m[i, i] = m[j, j] = c
    m[i, j], m[j, i] = -s, s
    return m


def grid(rows, cols):
    a = np.arange(rows * cols).reshape(rows, cols)[:-1, :-1].ravel()
    return np.column_stack((a, a + 1, a + cols + 1, a, a + cols + 1, a + cols)).reshape(-1, 3)


class Model:
    def __init__(self, textures):
        self.textures = textures
        self.parts = defaultdict(list)
        self.origin = np.zeros(3)
        self.frame = np.eye(3)

    @contextmanager
    def at(self, x=0, y=0, z=0, yaw=0, pitch=0, roll=0):
        old = self.origin, self.frame
        self.origin = self.origin + self.frame @ [x, y, z]
        self.frame = self.frame @ rotation(2, yaw) @ rotation(1, pitch) @ rotation(0, roll)
        yield
        self.origin, self.frame = old

    def add(self, mat, p, n, faces):
        p = np.asarray(p).reshape(-1, 3) @ self.frame.T + self.origin
        n = np.asarray(n).reshape(-1, 3) @ self.frame.T
        self.parts[mat].append((p, n, np.asarray(faces).reshape(-1, 3)))

    def box(self, mat, x, y, z, w, d, h, r=0, steps=1):
        """Six grids projected onto the Minkowski sum of a box and a sphere."""
        half = np.array([w, d, h]) / 2
        assert min(half) > r >= 0
        core = half - r
        for axis in range(3):
            i, j = (axis + 1) % 3, (axis + 2) % 3

            def spans(k):
                side = core[k] + np.linspace(0, r, steps + 1 if r else 1)
                return np.r_[-side[::-1], side]

            u, v = np.meshgrid(spans(i), spans(j))
            f = grid(*u.shape)
            for sign in (-1, 1):
                p = np.empty((u.size, 3))
                p[:, i], p[:, j], p[:, axis] = u.ravel(), sign * v.ravel(), sign * half[axis]
                if r:
                    q = p.clip(-core, core)
                    n = p - q
                    n /= np.linalg.norm(n, axis=1)[:, None]
                    p = q + r * n
                else:
                    n = np.zeros_like(p)
                    n[:, axis] = sign
                self.add(mat, p + [x, y, z], n, f)

    def drum(self, mat, x, y, z, r, h, edge=0, axis=2, count=32, r2=None):
        """Turned cylinder or frustum with smoothly shaded sides and rolled rims."""
        r2 = r if r2 is None else r2
        assert min(r, r2, h / 2) > edge >= 0
        m = [rotation(1, 90), rotation(0, -90), np.eye(3)][axis]
        t = np.arange(count) * 2 * np.pi / count
        ring = np.column_stack((np.cos(t), np.sin(t), np.zeros(count)))
        up = np.array([0, 0, 1])
        mid = np.array([x, y, z])
        slope = (r - r2) / (h - 2 * edge)
        side = (ring + slope * up) / np.hypot(1, slope)
        base = np.arange(1, count - 1)
        cap = np.column_stack((base * 0, base, base + 1))
        profile = []
        for sign, rad in ((-1, r), (1, r2)):
            end = sign * up * h / 2
            p = (rad - edge) * ring + end
            n = np.broadcast_to(sign * up, p.shape)
            self.add(mat, p @ m.T + mid, n @ m.T, cap if sign > 0 else cap[:, ::-1])
            if edge and sign < 0:
                profile.append((p, n))
            profile.append((ring * rad + end - edge * sign * up, side))
            if edge and sign > 0:
                profile.append((p, n))
        p, n = map(np.vstack, zip(*profile))
        a = np.arange(len(p) - count)
        b = a + 1 - (a % count == count - 1) * count
        f = np.column_stack((a, b, b + count, a, b + count, a + count))
        self.add(mat, p @ m.T + mid, n @ m.T, f)

    def save(self, name):
        data = bytearray()
        views, access, prims, mats, images = [], [], [], [], []

        def view(raw):
            data.extend(bytes(-len(data) % 4))
            views.append(dict(buffer=0, byteOffset=len(data), byteLength=len(raw)))
            data.extend(raw)
            return len(views) - 1

        def attr(a, kind="VEC3"):
            a = a.astype("<u2" if kind == "SCALAR" else "<f4")
            desc = dict(
                bufferView=view(a.tobytes()),
                componentType=5123 if kind == "SCALAR" else 5126,
                count=len(a),
                type=kind,
            )
            if kind == "VEC3":
                desc.update(min=a.min(axis=0).tolist(), max=a.max(axis=0).tolist())
            access.append(desc)
            return len(access) - 1

        tex = {}
        triangles = 0
        for (mat, color, rough, metal, texture), pieces in self.parts.items():
            pbr = dict(
                baseColorFactor=[(v / 255) ** 2.2 for v in bytes.fromhex(color)] + [1],
                roughnessFactor=rough,
                metallicFactor=metal,
            )
            mats.append(dict(name=mat, pbrMetallicRoughness=pbr))
            if mat.startswith("Leaf "):
                mats[-1]["doubleSided"] = True
            ps, ns, fs = zip(*pieces)
            p, n = map(np.vstack, (ps, ns))
            starts = np.cumsum([0] + list(map(len, ps)))
            f = np.vstack([a + b for a, b in zip(fs, starts)])
            triangles += len(f)
            # Weld across patches only where the shading normals agree.
            vertices, indices = np.unique(
                np.round(np.column_stack((p, n)), 7), axis=0, return_inverse=True
            )
            assert len(vertices) < 65536
            p, n = vertices[:, :3], vertices[:, 3:]

            def y_up(a):
                return a[:, [0, 2, 1]] * [1, 1, -1]

            attrs = dict(POSITION=attr(y_up(p) / 1000), NORMAL=attr(y_up(n)))
            if texture:
                if texture not in tex:
                    tex[texture] = len(images)
                    images.append(
                        dict(mimeType="image/png", bufferView=view(self.textures[texture]))
                    )
                pbr["baseColorTexture"] = dict(index=tex[texture])
                if texture == "floor":
                    uv = (p[:, :2] + 500) / [11000, 9000]
                elif texture == "reflection":
                    uv = (p[:, [1, 2]] - [3000, 545]) / [1200, 642]
                else:
                    uv = np.column_stack((p[:, 0] + p[:, 1] * 0.71, p[:, 1] + p[:, 2] * 1.47)) / [
                        850,
                        420,
                    ]
                    if texture == "twill":
                        uv *= 3
                attrs["TEXCOORD_0"] = attr(uv, "VEC2")
            prims.append(
                dict(
                    attributes=attrs,
                    indices=attr(indices.ravel()[f].ravel(), "SCALAR"),
                    material=len(mats) - 1,
                    mode=4,
                )
            )
        data.extend(bytes(-len(data) % 4))
        doc = dict(
            asset=dict(version="2.0"),
            scene=0,
            scenes=[dict(nodes=[0])],
            nodes=[dict(mesh=0, name=name)],
            meshes=[dict(primitives=prims)],
            materials=mats,
            buffers=[dict(byteLength=len(data))],
            bufferViews=views,
            accessors=access,
        )
        if images:
            doc.update(images=images, textures=[dict(source=i) for i in range(len(images))])
        raw = json.dumps(doc, separators=(",", ":")).encode()
        raw += b" " * (-len(raw) % 4)
        size = len(raw) + len(data) + 28
        out = Path(__file__).resolve().parents[1] / (name + ".glb")
        out.write_bytes(
            struct.pack("<4sIII4s", b"glTF", 2, size, len(raw), b"JSON")
            + raw
            + struct.pack("<I4s", len(data), b"BIN\0")
            + data
        )
        print(f"{name:20} {triangles:7} {size:9}")
