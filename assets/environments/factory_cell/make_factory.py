"""Generate the inspection cell and its moving pieces. Run with Python 3 and numpy.

All dimensions are metres. World up is Y, the belt travels along +Z, the
operator sees the +X side. One primitive per finish keeps instancing cheap.
"""

from collections import defaultdict
from math import cos, sin, pi
from pathlib import Path
import json
import struct
import zlib

import numpy as np

ROOT = Path(__file__).resolve().parent
X, Y, Z = np.eye(3)
SIDES = (-1, 1)
BELT_X, TOP, START, END = 0.4, 0.64, -1.1, 1.6
MID = (START + END) / 2
LAMP_X, LAMP_Z = 0.67, 0.74

# sRGB swatches, roughness, metallic fraction, optional linear emission.
FINISH = {
    "frost": ("d4e7ed", 0.54, 0.03, (0.29, 0.38, 0.44)),
    "porcelain": ("e2eaeb", 0.56, 0.05, (0.045, 0.05, 0.055)),
    "panel": ("c1cfd4", 0.74, 0.04),
    "steel": ("8799a7", 0.46, 0.36),
    "alloy": ("d2dce1", 0.31, 0.39),
    "bright": ("ebf6fc", 0.24, 0.29),
    "slate": ("466076", 0.53, 0.18),
    "ink": ("243341", 0.44, 0.11),
    "rubber": ("18232a", 0.87, 0.01),
    "belt": ("314452", 0.79, 0.02),
    "rib": ("788b96", 0.71, 0.04),
    "blue": ("166595", 0.39, 0.21),
    "teal": ("168289", 0.42, 0.18),
    "yellow": ("ffb72c", 0.43, 0.06, (0.065, 0.026, 0.001)),
    "red": ("ed3925", 0.35, 0.03, (0.09, 0.004, 0.001)),
    "floor": ("bac2c4", 0.86, 0.01),
    "opal": ("fff4de", 0.29, 0, (0.78, 0.75, 0.65)),
    "aqua": ("58e8fc", 0.29, 0, (0.05, 0.62, 0.84)),
    "amber": ("ff9e12", 0.25, 0.02, (1, 0.32, 0.008)),
    "green": ("2cff93", 0.25, 0.02, (0.015, 1, 0.29)),
    "brass": ("ffb558", 0.33, 0.27),
    "anodised": ("4ab9ea", 0.37, 0.23),
}


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def png(image):
    """RGB8 scanlines with a fixed filter, no metadata or timestamps."""

    def chunk(kind, data):
        return (
            struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
        )

    h, w, _ = image.shape
    header = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    rows = b"".join(b"\0" + row.tobytes() for row in image.astype("u1"))
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(rows, 9))
        + chunk(b"IEND", b"")
    )


class Model:
    def __init__(self):
        self.faces = defaultdict(list)

    def face(self, mat, points, normals=None):
        """Convex, counter-clockwise polygon seen from outside."""
        p = np.asarray(points)
        if normals is None:
            n = unit(np.cross(p[1] - p[0], p[2] - p[0]))
            normals = np.tile(n, (len(p), 1))
        self.faces[mat].append(np.column_stack((p, normals)))

    def decal(self, mat, points, thickness):
        # Thin backed vinyl, pressed onto a planar face.
        a = np.asarray(points)
        b = a - thickness * unit(np.cross(a[1] - a[0], a[2] - a[0]))
        self.face(mat, a)
        self.face(mat, b[::-1])
        for i in range(len(a)):
            self.face(mat, [b[i - 1], b[i], a[i], a[i - 1]])

    def box(self, mat, center, size, bevel=0, axes=np.eye(3)):
        """Cut back all twelve edges and mitre the eight corners."""
        h = np.array(size) / 2
        assert min(h) > bevel >= 0
        inner = h - bevel

        def plane(direction, points):
            p = np.array(points)
            if np.dot(np.cross(p[1] - p[0], p[2] - p[0]), direction) < 0:
                p = p[::-1]
            self.face(mat, center + p @ axes)

        for i in range(3):
            a, b, c = np.roll(np.eye(3), -i, axis=0)
            for s in SIDES:
                plane(
                    s * a,
                    [
                        s * a * h + (u * b + v * c) * inner
                        for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1))
                    ],
                )
                if bevel:
                    for t in SIDES:
                        d = s * a + t * b
                        plane(
                            d,
                            [
                                (d + u * c) * inner + v * bevel
                                for u, v in ((1, s * a), (-1, s * a), (-1, t * b), (1, t * b))
                            ],
                        )
        if bevel:
            for d in np.ndindex(2, 2, 2):
                sign = 2 * np.array(d) - 1
                plane(sign, sign * (inner + np.eye(3) * bevel))

    def cylinder(self, mat, center, radius, length, axis=Y, n=24, bevel=0):
        a = unit(np.array(axis))
        u = unit(np.cross(a, X if abs(a[0]) < 0.9 else Y))
        v = np.cross(a, u)
        radial = np.array([u * cos(i * 2 * pi / n) + v * sin(i * 2 * pi / n) for i in range(n)])
        h = length / 2
        profile = [(-h, radius - bevel), (h, radius - bevel)]
        if bevel:
            profile[1:1] = [(-h + bevel, radius), (h - bevel, radius)]
        rings = [center + x * a + r * radial for x, r in profile]
        self.face(mat, rings[0][::-1])
        self.face(mat, rings[-1])
        for j, (p, q) in enumerate(zip(rings, rings[1:])):
            dx, dr = np.subtract(profile[j + 1], profile[j])
            normals = unit(dx * radial - dr * a)
            for i in range(n):
                self.face(mat, [p[i - 1], p[i], q[i], q[i - 1]], normals[[i - 1, i, i, i - 1]])

    def cable(self, mat, points, radius, n=10):
        """Sweep a round cable over a cubic Bezier centreline."""
        p, q, r, s = np.array(points)
        t = np.linspace(0, 1, 25)[:, None]
        path = p * (1 - t) ** 3 + 3 * q * t * (1 - t) ** 2 + 3 * r * t * t * (1 - t) + s * t**3
        tangent = unit((q - p) * (1 - t) ** 2 + 2 * (r - q) * t * (1 - t) + (s - r) * t**2)
        u = np.eye(3)[np.argmin(abs(tangent[0]))]
        theta = np.arange(n)[:, None] * 2 * pi / n
        for j, (center, a) in enumerate(zip(path, tangent)):
            v = unit(np.cross(a, u))
            u = np.cross(v, a)
            normals = u * np.cos(theta) + v * np.sin(theta)
            ring = center + radius * normals
            if j == 0:
                self.face(mat, ring[::-1])
            else:
                for i in range(n):
                    self.face(
                        mat,
                        [prev[i - 1], prev[i], ring[i], ring[i - 1]],
                        [old[i - 1], old[i], normals[i], normals[i - 1]],
                    )
            prev, old = ring, normals
        self.face(mat, ring)

    def screw(self, point, axis=X, radius=0.007):
        """Washer and hex head, point on the mounting surface."""
        self.cylinder("ink", point + axis * 0.001, radius * 1.24, 0.002, axis, n=12)
        self.cylinder("alloy", point + axis * 0.004, radius, 0.004, axis, n=6, bevel=0.0008)

    def save(self, name):
        data = bytearray()
        views, accessors, primitives, materials = [], [], [], []

        def view(payload):
            data.extend(bytes(-len(data) % 4))
            views.append(dict(buffer=0, byteOffset=len(data), byteLength=len(payload)))
            data.extend(payload)
            return len(views) - 1

        def accessor(array, kind, component=5126):
            a = dict(
                bufferView=view(array.tobytes()),
                type=kind,
                componentType=component,
                count=len(array),
            )
            if kind == "VEC3":
                a.update(min=array.min(0).tolist(), max=array.max(0).tolist())
            accessors.append(a)
            return len(accessors) - 1

        count = 0
        for mat, faces in self.faces.items():
            color, rough, metal, *emission = FINISH[mat]
            rgb = [(i / 255) ** 2.2 for i in bytes.fromhex(color)]
            pbr = dict(baseColorFactor=rgb + [1], roughnessFactor=rough, metallicFactor=metal)
            material = dict(name=mat, pbrMetallicRoughness=pbr)
            if emission:
                material["emissiveFactor"] = emission[0]
            materials.append(material)
            # Index shared vertices within a finish, retaining hard normal seams.
            vertices = np.concatenate(faces).round(8).astype("<f4")
            packed, inverse = np.unique(vertices, axis=0, return_inverse=True)
            indices = []
            start = 0
            for f in faces:
                for i in range(2, len(f)):
                    indices.extend((start, start + i - 1, start + i))
                start += len(f)
            indices = inverse.reshape(-1)[indices].astype("<u4")
            count += len(indices) // 3
            attrs = dict(
                POSITION=accessor(packed[:, :3], "VEC3"), NORMAL=accessor(packed[:, 3:], "VEC3")
            )
            if mat == "floor":
                attrs["TEXCOORD_0"] = accessor(packed[:, [0, 2]] / 6 + 0.5, "VEC2")
                pbr["baseColorTexture"] = dict(index=0)
                floor_view = view(png(floor_paint()))
            primitives.append(
                dict(
                    attributes=attrs,
                    mode=4,
                    material=len(materials) - 1,
                    indices=accessor(indices, "SCALAR", 5125),
                )
            )
        doc = dict(
            asset=dict(version="2.0"),
            scene=0,
            scenes=[dict(nodes=[0])],
            nodes=[dict(mesh=0, name=name)],
            meshes=[dict(primitives=primitives)],
            materials=materials,
            accessors=accessors,
            bufferViews=views,
            buffers=[dict(byteLength=len(data))],
        )
        if "floor" in self.faces:
            doc.update(
                images=[dict(mimeType="image/png", bufferView=floor_view)],
                textures=[dict(source=0)],
            )
        meta = json.dumps(doc, separators=(",", ":")).encode()
        meta += b" " * (-len(meta) % 4)
        data.extend(bytes(-len(data) % 4))
        length = len(meta) + len(data) + 28
        out = struct.pack("<4sIII4s", b"glTF", 2, length, len(meta), b"JSON") + meta
        out += struct.pack("<I4s", len(data), b"BIN\0") + data
        (ROOT / (name + ".glb")).write_bytes(out)
        print(name, count, "triangles,", len(materials), "materials,", len(out), "bytes")


FENCE_POSTS = [0.025, 1.027, 2.029]
FOOTPRINTS = [(x, z, 0.065, 0.065) for x in [0.22, 0.58] for z in [-0.94, 0.25, 1.44]]
FOOTPRINTS += [(-1.17, z, 0.144, 0.14) for z in FENCE_POSTS]
FOOTPRINTS += [(1, -0.3, 0.21, 0.21), (-0.46, -1.22, 0.73, 0.42)]


def floor_paint():
    """Wide, worn epoxy lane lines and soft contact shading, no fine grain."""
    rng = np.random.default_rng(2003)
    n = 1024
    z, x = np.ogrid[:n, :n]
    x, z = (x + 0.5) * 6 / n - 3, (z + 0.5) * 6 / n - 3
    paint = np.full((n, n, 3), [218, 225, 230], dtype=float)
    paint[np.broadcast_to(x < -0.61, (n, n))] = [85, 157, 159]
    for line in [-0.62, 0.78, 1.52]:
        paint[:, abs(x[0] - line) < 0.029] = [255, 186, 57]
    for lane in [-1.32, 1.22]:
        for i in range(-3, 4):
            # Direction chevrons
            arrow = abs(z - i * 0.79 - abs(x - lane) * 0.75) < 0.036
            paint[arrow & (abs(x - lane) < 0.17)] = [244, 238, 203]
    for i in range(190):
        u, v = rng.uniform(-2.4, 2.4, 2)
        mark = (abs(x - u) < rng.uniform(0.003, 0.018)) & (abs(z - v) < rng.uniform(0.015, 0.135))
        paint[mark] *= rng.uniform(0.81, 0.97)
    shade = np.ones((n, n))
    for u, v, w, d in FOOTPRINTS:
        r2 = np.maximum(abs(x - u) - w / 2, 0) ** 2 + np.maximum(abs(z - v) - d / 2, 0) ** 2
        shade *= 1 - 0.35 * np.exp(-r2 / 0.0018) - 0.18 * np.exp(-r2 / 0.025)
    return paint * shade[:, :, None]


def hall(m):
    b = m.box
    b("floor", (0, -0.04, 0.075), (6, 0.08, 6.15))
    # Glazed inspection bay with a low kick plate and recessed mullions.
    b("steel", (-2, 1.7, 0.715), (0.08, 3.4, 4.57))
    for z0, z1 in zip([-1.536, -0.18, 0.77, 1.72], [-0.18, 0.77, 1.72, 3]):
        for y, h, mat in [(0.086, 0.172, "slate"), (0.838, 1.32, "frost"), (2.454, 1.88, "panel")]:
            b(mat, (-1.934, y, (z0 + z1) / 2), (0.052, h, z1 - z0 - 0.012), 0.004)
        if z1 < 3:
            b("steel", (-1.949, 1.7, z1), (0.022, 3.4, 0.012))
    # Sandwich panels with a blue dado and a stainless skirting.
    b("steel", (0.48, 1.7, -1.61), (5.04, 3.4, 0.08))
    for i in range(8):
        x = -1.6175 + 0.615 * i
        for y, h, mat in [
            (0.04, 0.08, "steel"),
            (0.313, 0.46, "slate"),
            (0.573, 0.05, "teal"),
            (2, 2.794, "porcelain"),
        ]:
            b(mat, (x, y, -1.55), (0.607, h, 0.04), 0.003)
    fence(m)
    cabinet(m)
    roof(m)


def fence(m):
    b = m.box
    x = -1.17
    for z in FENCE_POSTS:
        b("slate", (x, 0.012, z), (0.144, 0.024, 0.14), 0.004)
        b("yellow", (x, 0.677, z), (0.057, 1.306, 0.057), 0.004)
        b("ink", (x, 1.338, z), (0.061, 0.016, 0.061), 0.003)
        for t in SIDES:
            m.screw((x + 0.05, 0.024, z + t * 0.044), Y, 0.009)
            for y in [0.117, 1.284]:
                m.screw((x + 0.0285, y, z + t * 0.012))
    for start, end in zip(FENCE_POSTS, FENCE_POSTS[1:]):
        width, mid = end - start - 0.057, (start + end) / 2
        for y in [0.117, 1.284]:
            b("slate", (x, y, mid), (0.038, 0.046, width), 0.003)
        # Welded wire panels. The two wire directions meet at x.
        for z in np.linspace(start + 0.09, end - 0.09, 10):
            b("steel", (x - 0.0035, 0.7005, z), (0.007, 1.121, 0.007))
        for y in np.linspace(0.22, 1.18, 9):
            b("steel", (x + 0.0035, y, mid), (0.007, 0.007, width))
    # Bay number plate on the upper rail.
    z = (FENCE_POSTS[0] + FENCE_POSTS[1]) / 2
    b("teal", (x + 0.029, 1.163, z), (0.02, 0.266, 0.406), 0.008)
    for dz, closed in [(0.076, True), (-0.076, False)]:
        for dy in [-0.079, 0.079] + ([] if closed else [0]):
            b("porcelain", (x + 0.041, 1.163 + dy, z + dz), (0.004, 0.025, 0.104))
        if closed:
            for t in SIDES:
                b("porcelain", (x + 0.041, 1.163, z + dz + t * 0.0395), (0.004, 0.133, 0.025))
        else:
            for t in SIDES:
                b(
                    "porcelain",
                    (x + 0.041, 1.163 + t * 0.0395, z + dz - 0.0395),
                    (0.004, 0.054, 0.025),
                )


def cabinet(m):
    b, c = m.box, m.cylinder
    x = -0.46
    b("ink", (x, 0.05, -1.22), (0.73, 0.1, 0.42), 0.006)
    b("panel", (x, 0.716, -1.22), (0.75, 1.232, 0.44), 0.014)
    b("ink", (x, 0.716, -0.996), (0.72, 1.202, 0.008), 0.003)
    b("porcelain", (x, 0.716, -0.979), (0.714, 1.196, 0.026), 0.008)
    for y in [0.285, 0.716, 1.147]:
        c("steel", (-0.093, y, -0.986), 0.01, 0.088)
    b("slate", (-0.737, 0.807, -0.959), (0.042, 0.186, 0.014), 0.005)
    b("ink", (-0.737, 0.815, -0.94), (0.02, 0.133, 0.024), 0.006)
    for y in [0.305, 1.197]:
        for i in range(5):
            b("steel", (x, y - 0.026 * i, -0.956), (0.31, 0.013, 0.02), 0.003)
    for i in range(8):
        b("steel", (-0.08, 0.505 + 0.027 * i, -1.22), (0.01, 0.015, 0.286), 0.003)
    # Die-cut hazard decal on the closed door.
    for size, mat, depth in [(0.117, "ink", -0.965), (0.097, "yellow", -0.964)]:
        m.decal(
            mat,
            [
                (x + size * u, 0.918 + size * v, depth)
                for u, v in [(-1, -0.63), (1, -0.63), (0, 1.09)]
            ],
            0.001,
        )
    bolt = [
        (0.019, 0.063),
        (-0.038, -0.009),
        (-0.007, -0.009),
        (-0.018, -0.049),
        (0.034, 0.011),
        (0.003, 0.011),
    ]
    for triangle in [(0, 1, 2), (0, 2, 5), (2, 3, 4), (2, 4, 5)]:
        m.decal("ink", [(x + bolt[i][0], 0.918 + bolt[i][1], -0.963) for i in triangle], 0.001)
    # Top-entry conduit and a second drop down the return wall.
    b("slate", (-0.63, 2.108, -1.342), (0.3, 0.096, 0.376), 0.007)
    for u in [-0.699, -0.57]:
        c("slate", (u, 1.354, -1.22), 0.043, 0.044, n=8)
        c("steel", (u, 1.718, -1.22), 0.026, 0.684)
    b("slate", (0.48, 2.508, -1.46), (0.216, 0.096, 0.14), 0.007)
    for u in [0.435, 0.526]:
        c("steel", (u, 1.23, -1.46), 0.023, 2.46, n=32)
        for y in [0.415, 0.975, 1.42, 2.26]:
            b("slate", (u, y, -1.511), (0.058, 0.044, 0.038))
            collar(m, "steel", (u, y, -1.46), 0.023, 0.032, 0.045)


def roof(m):
    # Open-web trusses. The webs are mitred to seat on the flat chords.
    b, c = m.box, m.cylinder
    b("slate", (0.54, 2.89, 3.055), (4.92, 0.16, 0.11), 0.006)
    for x in [-1.8, 2.88]:
        b("steel", (x, 1.405, 3.055), (0.1, 2.81, 0.1))
    # A lower task pendant above the guarded side of the line.
    for z in [0.224, 1.068]:
        c("ink", (-1.72, 2.156, z), 0.007, 1.368)
    b("slate", (-1.72, 1.447, 0.646), (0.124, 0.05, 1.02), 0.006)
    b("opal", (-1.72, 1.409, 0.646), (0.11, 0.026, 0.996), 0.004)
    b("opal", (-1.657, 1.433, 0.646), (0.002, 0.009, 0.958))
    for x in [-1.72, -0.87, 1.88]:
        for y in [2.89, 3.35]:
            b("slate", (x, y, 0.735), (0.106, 0.10, 4.53), 0.006)
        for i in range(10):
            z = -1.53 + i * 0.453
            h = 0.453
            a, d = (z + 0.031, z + h - 0.031) if i % 2 == 0 else (z + h - 0.031, z + 0.031)
            profile = [(2.94, a - 0.03), (3.3, d - 0.03), (3.3, d + 0.03), (2.94, a + 0.03)]
            p, q = [np.array([(x + s * 0.025, y, v) for y, v in profile]) for s in SIDES]
            m.face("steel", p[::-1])
            m.face("steel", q)
            for k in range(4):
                m.face("steel", [p[k - 1], p[k], q[k], q[k - 1]])
        for z in [-0.56, 1.98]:
            for t in SIDES:
                c("ink", (x, 2.6, z + t * 0.36), 0.007, 0.48)
            b("slate", (x, 2.327, z), (0.238, 0.066, 0.94), 0.012)
            b("opal", (x, 2.286, z), (0.212, 0.016, 0.909), 0.005)


def station(m):
    b, c = m.box, m.cylinder
    # Slim post on a bolted plinth inside the existing station footprint.
    b("slate", (1, 0.022, -0.3), (0.21, 0.044, 0.21), 0.009)
    for i in SIDES:
        for j in SIDES:
            m.screw((1 + 0.084 * i, 0.044, -0.3 + 0.084 * j), Y, 0.011)
    x, z = 0.975, -0.259
    c("ink", (x, 0.062, z), 0.053, 0.036, bevel=0.004)
    c("alloy", (x, 0.552, z), 0.023, 0.944)
    c("ink", (x, 1.044, z), 0.039, 0.04, bevel=0.004)
    c("steel", (x, 1.077, z), 0.021, 0.026)
    # Tilt the viewing direction towards the aisle. Local U points to
    # screen right. The pedestal meets the lower edge of the case.
    front, left = 0.8 * X + 0.6 * Z, -0.6 * X + 0.8 * Z
    axes = [front, Y, left]

    def panel(mat, depth, u, v, w, h, d, bevel=0):
        center = [x, 1.18, z] + depth * front - u * left + v * Y
        b(mat, center, (d, h, w), bevel, axes)

    panel("ink", 0, 0, 0, 0.285, 0.18, 0.052, 0.009)
    panel("steel", 0.028, 0, 0, 0.271, 0.166, 0.004, 0.001)
    panel("rubber", 0.033, 0, 0, 0.263, 0.158, 0.006, 0.002)
    panel("slate", 0.037, 0, 0, 0.236, 0.132, 0.002)
    # Process graphic, circular gauge and channel bars.
    panel("teal", 0.039, 0, 0.054, 0.234, 0.02, 0.002)
    panel("opal", 0.041, -0.08, 0.054, 0.05, 0.006, 0.002)
    for i in range(3):
        panel("aqua", 0.041, 0.075 + 0.013 * i, 0.054, 0.006, 0.006, 0.002)
        v = 0.019 - 0.03 * i
        panel("ink", 0.039, 0.052, v, 0.098, 0.014, 0.002)
        w = [0.07, 0.046, 0.082][i]
        panel("aqua", 0.041, 0.005 + w / 2, v, w, 0.008, 0.002)
    center = [x, 1.168, z] + 0.04 * front + 0.06 * left
    collar(m, "aqua", center, 0.029, 0.037, 0.004, front)
    c("opal", center, 0.009, 0.004, front)
    c("ink", [x, 0.93, z] - 0.031 * left, 0.011, 0.016, left, bevel=0.002)
    m.cable(
        "ink",
        [
            [x, 1.09, z] - 0.091 * left,
            [x, 0.917, z] - 0.091 * left,
            [x, 0.93, z] - 0.06 * left,
            [x, 0.93, z] - 0.039 * left,
        ],
        0.005,
    )


def rollers(m):
    # Tangent top and return runs on two drums, with half wraps beyond
    # the end points. Leave the ends of the aluminium rollers exposed.
    r, cy = 0.049, TOP - 0.049
    for y in [TOP - 0.004, cy - r + 0.004]:
        m.box("belt", (BELT_X, y, MID), (0.30, 0.008, END - START))
    for z, side in [(START, -1), (END, 1)]:
        m.cylinder("steel", (0.4, cy, z), r - 0.008, 0.307, X, 40)
        m.cylinder("ink", (0.24625, cy, z), 0.018, 0.0005, X)
        m.cylinder("ink", (0.55375, cy, z), 0.018, 0.0005, X)
        angles = np.linspace(0, pi, 21)
        arc = np.array([cos(a) * Y + side * sin(a) * Z for a in angles])
        paths = [
            np.array([x, cy, z]) + d * arc
            for x, d in [(0.25, r), (0.55, r), (0.55, r - 0.008), (0.25, r - 0.008)]
        ]
        for a, b in zip(paths, paths[1:] + paths[:1]):
            for i in range(1, len(angles)):
                m.face("belt", [a[i - 1], a[i], b[i], b[i - 1]][::side])


def conveyor(m):
    b, c = m.box, m.cylinder
    rollers(m)
    for s in SIDES:
        x = BELT_X + s * 0.18
        # Extrusion core, two recessed slots and projecting flanges.
        b("ink", (x - 0.005 * s, 0.576, MID), (0.042, 0.122, 2.84), 0.003)
        for y, h in [(0.531, 0.032), (0.576, 0.038), (0.621, 0.032)]:
            b("alloy", (x + 0.021 * s, y, MID), (0.01, h, 2.84), 0.002)
        b("yellow", (x, 0.643, MID), (0.033, 0.012, 2.70), 0.003)
        for z in [START - 0.075, END + 0.075]:
            b("ink", (x, 0.576, z), (0.052, 0.122, 0.01), 0.002)
        for z in [-0.94, 0.25, 1.44]:
            b("steel", (x, 0.28, z), (0.046, 0.47, 0.058), 0.003)
            for t in SIDES:
                b("alloy", (x + 0.0245 * s, 0.28, z + t * 0.017), (0.003, 0.47, 0.024), 0.001)
            b("slate", (x + 0.031 * s, 0.52, z), (0.01, 0.122, 0.076), 0.004)
            # Lower pad aligns the clevis to the leg face.
            b("steel", (x + 0.0245 * s, 0.487, z), (0.003, 0.056, 0.008))
            if s == 1:
                for y in [0.479, 0.53, 0.57]:
                    m.screw((x + 0.036 * s, y, z), s * X, 0.008)
            c("alloy", (x, 0.033, z), 0.016, 0.024)
            c("rubber", (x, 0.0105, z), 0.037, 0.021, bevel=0.004)
        for z in [START, END]:
            if s == 1 and z == START:
                continue
            c("slate", (x + 0.032 * s, 0.591, z), 0.044, 0.012, X, bevel=0.003)
            c("alloy", (x + 0.041 * s, 0.591, z), 0.026, 0.006, X, bevel=0.002)
            m.screw((x + 0.044 * s, 0.591, z), s * X, 0.014)
        for z in np.arange(-0.81, 1.4, 0.24):
            m.screw((x + 0.026 * s, 0.619, z), s * X)
    for z in [-0.94, 0.25, 1.44]:
        b("steel", (0.4, 0.145, z), (0.314, 0.044, 0.045), 0.004)
    drive(m)
    controls(m)
    tower(m)


def drive(m):
    # Right-angle gear reducer, motor flange, ribbed motor and fan cowl.
    b, c = m.box, m.cylinder
    c("steel", (0.619, 0.591, START), 0.064, 0.026, X, bevel=0.004)
    b("blue", (0.697, 0.591, START), (0.13, 0.166, 0.162), 0.016)
    c("slate", (0.768, 0.591, START), 0.065, 0.012, X, bevel=0.003)
    c("steel", (0.778, 0.591, START), 0.042, 0.008, X, bevel=0.003)
    c("blue", (0.786, 0.591, START), 0.031, 0.008, X, bevel=0.003)
    for i in range(6):
        a = pi * i / 3
        m.screw((0.774, 0.591 + 0.053 * cos(a), START + 0.053 * sin(a)), X, 0.006)
    for z, r, h, mat in [
        (-1.007, 0.064, 0.024, "steel"),
        (-0.91, 0.05 / cos(pi / 32), 0.17, "blue"),
        (-0.82, 0.057, 0.01, "ink"),
        (-0.798, 0.06, 0.034, "blue"),
        (-0.777, 0.047, 0.008, "slate"),
    ]:
        c(mat, (0.697, 0.576, z), r, h, Z, 32, 0.003)
    for i in range(16):
        a = 2 * pi * i / 16 + pi / 32
        u = X * cos(a) + Y * sin(a)
        b(
            "blue",
            [0.697, 0.576, -0.91] + 0.055 * u,
            (0.01, 0.008, 0.158),
            0.001,
            [u, np.cross(Z, u), Z],
        )
    for i in range(-2, 3):
        b("ink", (0.697, 0.576 + i * 0.014, -0.772), (0.07 - 0.008 * abs(i), 0.006, 0.002))
    m.cable(
        "rubber",
        [(0.696, 0.508, -1.1), (0.696, 0.30, -1.1), (0.696, 0.37, -0.94), (0.619, 0.37, -0.94)],
        0.009,
    )
    c("ink", (0.6125, 0.37, -0.94), 0.015, 0.013, X, bevel=0.002)


def controls(m):
    b, c = m.box, m.cylinder
    # Mushroom stop on a gasketed enclosure.
    z = -0.19
    b("ink", (0.614, 0.578, z), (0.016, 0.105, 0.139), 0.005)
    b("yellow", (0.68, 0.578, z), (0.116, 0.105, 0.139), 0.009)
    # A pair of black diagonal markings on the stop enclosure.
    for t in SIDES:
        m.decal(
            "ink",
            [
                (0.7385, 0.578 + v, z + t * 0.014 + w - 0.36 * v)
                for v, w in [(-0.034, -0.006), (0.034, -0.006), (0.034, 0.006), (-0.034, 0.006)]
            ],
            0.0005,
        )
    b("ink", (0.68, 0.634, z), (0.102, 0.007, 0.123), 0.003)
    b("yellow", (0.68, 0.643, z), (0.104, 0.011, 0.126), 0.004)
    for t in SIDES:
        m.screw((0.738, 0.578, z + t * 0.049), X, 0.005)
    c("ink", (0.68, 0.656, z), 0.036, 0.015, bevel=0.003)
    c("red", (0.68, 0.674, z), 0.024, 0.021)
    c("red", (0.68, 0.699, z), 0.044, 0.029, n=36, bevel=0.006)
    c("steel", (0.679, 0.514, z), 0.016, 0.023, n=6)
    m.cable(
        "ink",
        [(0.679, 0.5025, z), (0.679, 0.29, z), (0.738, 0.40, 0.25), (0.619, 0.40, 0.25)],
        0.006,
    )
    c("ink", (0.6125, 0.40, 0.25), 0.012, 0.013, X, bevel=0.002)

    # A pair of brackets carries a retroreflective photoeye and its target.
    z = -0.57
    for x in [0.22, 0.58]:
        b("steel", (x, 0.673, z), (0.025, 0.048, 0.042), 0.002)
    b("opal", (0.22, 0.716, z), (0.012, 0.038, 0.04), 0.002)
    b("blue", (0.58, 0.724, z), (0.052, 0.054, 0.074), 0.005)
    c("ink", (0.549, 0.72, z), 0.019, 0.01, X)
    c("red", (0.542, 0.72, z), 0.013, 0.004, X)
    c("aqua", (0.58, 0.753, z), 0.006, 0.004)
    c("steel", (0.615, 0.723, z), 0.012, 0.018, X)
    m.cable(
        "ink",
        [(0.624, 0.723, z), (0.711, 0.723, z), (0.674, 0.576, z + 0.05), (0.606, 0.576, z + 0.05)],
        0.005,
    )


def tower(m):
    b, c = m.box, m.cylinder
    x, z = LAMP_X, LAMP_Z
    b("slate", (0.666, 0.596, z), (0.12, 0.048, 0.105), 0.004)
    for t in SIDES:
        m.screw((0.726, 0.596, z + 0.032 * t))
    c("ink", (x, 0.635, z), 0.044, 0.03, bevel=0.004)
    c("alloy", (x, 0.82, z), 0.014, 0.34)
    c("ink", (x, 1.005, z), 0.041, 0.03, bevel=0.005)
    for i in range(3):
        c("ink", (x, 1.025 + i * 0.07, z), 0.035, 0.01, n=32)
        for dy in [0.013, 0.057]:
            collar(m, "steel", (x, 1.025 + i * 0.07 + dy, z), 0.038, 0.04, 0.004)
    c("ink", (x, 1.241, z), 0.041, 0.022, n=32, bevel=0.004)
    c("steel", (x, 1.254, z), 0.032, 0.004, n=32, bevel=0.001)


def housing(m, mat):
    """Five through holes along X. Keep the full top land for the fingertip.

    Tile the end face with five rectangular patches. Each patch is ruled
    from its perimeter to a turned counterbore. Stitch the outside boundary
    of the patches into the chamfer and body, preserving shared vertices.
    """

    def strip(finish, a, b):
        for i in range(len(a)):
            m.face(finish, [a[i - 1], a[i], b[i], b[i - 1]])

    edge = set()
    patches = [(0, 0, 0.03, 0.041, 0.020)]
    patches.extend((s * 0.043, t * 0.0205, 0.013, 0.0205, 0.005) for s in SIDES for t in SIDES)
    for y, z, dy, dz, bore in patches:
        # Twice as many samples along the edges shared by two bolt patches.
        count = 8 if y == 0 else 4
        corners = np.array([[dy, -dz], [dy, dz], [-dy, dz], [-dy, -dz]])
        offsets = np.concatenate(
            [
                np.linspace(a, b, k, endpoint=False)
                for a, b, k in zip(corners, np.roll(corners, -1, axis=0), [count, 8, count, 8])
            ]
        )
        border = offsets + [y, z]
        edge.update(
            (round(u, 7), round(v, 7)) for u, v in border if abs(u) > 0.05599 or abs(v) > 0.04099
        )
        radial = unit(offsets)

        def ring(x, radius=None):
            yz = border if radius is None else [y, z] + radius * radial
            return np.column_stack((np.full(len(yz), x), yz))

        lip = 0.005 if y == 0 else 0.002
        for s in SIDES:
            rings = [
                ring(0.045 * s),
                ring(0.045 * s, bore + lip),
                ring(0.043 * s, bore + lip * 0.5),
                ring(0.043 * s, bore + 0.0007),
                ring(0.042 * s, bore),
            ]
            for finish, a, b in zip([mat, "alloy", mat, "alloy"], rings, rings[1:]):
                strip(finish, a[::s], b[::s])
        strip("ink", ring(0.042, bore), ring(-0.042, bore))
    border = np.array(sorted(edge, key=lambda p: np.arctan2(p[1], p[0])))

    def outline(x, factor):
        return np.column_stack((np.full(len(border), x), border * factor))

    shell = [
        outline(-0.045, 1),
        outline(-0.041, [0.06 / 0.056, 0.045 / 0.041]),
        outline(0.041, [0.06 / 0.056, 0.045 / 0.041]),
        outline(0.045, 1),
    ]
    for finish, a, b in zip(["alloy", mat, "alloy"], shell, shell[1:]):
        strip(finish, a, b)


def moving():
    m = Model()
    for side in SIDES:
        m.box("rib", (side * 0.099, 0.0015, 0), (0.078, 0.003, 0.011), 0.001)
    m.save("cleat")
    for mat in ["alloy", "brass", "anodised"]:
        m = Model()
        housing(m, "bright" if mat == "alloy" else mat)
        m.save(mat)
    for mat in ["amber", "green"]:
        m = Model()
        m.cylinder(mat, (0, 0, 0), 0.038, 0.06, n=32, bevel=0.003)
        m.save(mat)
    # The active collar fits around the narrower fixed spacer.
    m = Model()
    collar(m, "opal", (0, 0, 0), 0.035, 0.043, 0.008)
    m.save("opal")


def collar(m, mat, center, inner, outer, height, axis=Y):
    u = unit(np.cross(axis, Y)) if axis[0] else X
    v = np.cross(axis, u)
    angles = np.arange(32)[:, None] * pi / 16
    radial = u * np.cos(angles) + v * np.sin(angles)
    h = height / 2
    profile = [
        (-h, inner),
        (-h, outer - 0.001),
        (0.001 - h, outer),
        (h - 0.001, outer),
        (h, outer - 0.001),
        (h, inner),
    ]
    rings = [center + y * axis + r * radial for y, r in profile]
    for a, b in zip(rings, rings[1:] + rings[:1]):
        for i in range(len(a)):
            m.face(mat, [a[i - 1], a[i], b[i], b[i - 1]])


if __name__ == "__main__":
    cell = Model()
    hall(cell)
    station(cell)
    conveyor(cell)
    cell.save("cell")
    moving()
