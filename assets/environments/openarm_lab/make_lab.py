"""Generate lab.glb in the showcase world frame (metres, +Y up, +Z forward)."""

import json
import struct
import zlib
from itertools import product
from pathlib import Path

import numpy as np

SIGNS = (-1, 1)
CORNERS = [(-1, -1), (1, -1), (1, 1), (-1, 1)]
AXES = np.eye(3)


def png(pixels):
    """RGB PNG, fixed row filter, no timestamp or other metadata."""

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))

    h, w, _ = pixels.shape
    rows = b''.join(b'\0' + row.tobytes() for row in pixels.astype('u1'))
    return (
        b'\x89PNG\r\n\x1a\n'
        + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
        + chunk(b'IDAT', zlib.compress(rows, 9))
        + chunk(b'IEND', b'')
    )


def floor_texture():
    """Soft contact darkening under the fixed furniture and feet."""
    z, x = np.mgrid[-0.875:2.125:480j, -1.5:2.7:672j]
    level = np.ones_like(x)

    def shade(u, v, w, d, spread):
        r = np.maximum(0, abs(x - u) - w / 2) ** 2 + np.maximum(0, abs(z - v) - d / 2) ** 2
        level[:] *= 1 - 0.42 * np.exp(-r / spread**2)

    shade(-0.12, -0.65, 2.71, 0.45, 0.14)
    shade(-1.27, 0.225, 0.45, 1.22, 0.14)
    shade(-0.03, 0, 0.34, 0.26, 0.08)
    shade(-0.36, -0.05, 0.17, 0.16, 0.05)
    for u, v in product((-0.66, 0.66), (0.21, 0.51)):
        shade(u, v, 0.06, 0.06, 0.052)
    return level[::-1, :, None] * [244, 246, 248]


def scope_texture():
    y, x = np.mgrid[-60:60, -90:90]
    image = np.full((*x.shape, 3), [19, 42, 54])
    image[(x % 24 < 2) | (y % 24 < 2)] = [46, 77, 89]
    signal = 28 * np.sin(0.092 * x)
    image[np.abs(y - signal) < 3] = [108, 218, 204]
    return image


def mat_texture():
    """Two cutting surfaces, softly burnished centres, worn ink and knife scores."""
    rng = np.random.default_rng(217)
    z, x = np.mgrid[-180:180, -700:700]
    u = abs(x) - 542
    edge = np.minimum(158 - abs(u), 180 - abs(z))
    wear = np.exp(-((u - 12) ** 2 + z * z) / 15000)
    level = 1 - 0.18 * np.exp(-abs(edge - 5) / 2) + 0.13 * wear
    for _ in range(60):
        x0, z0 = rng.uniform([-690, -120], [690, 120])
        dist = z - z0 - rng.uniform(-1, 1) * (x - x0)
        level += 0.15 * np.exp(-(dist**2) / 1.7 - (x - x0) ** 2 / 2000)
    ink = ((abs(u) % 40 < 2) | (abs(z) % 40 < 2)) & (edge >= 20)
    ink |= (edge == 18) | ((edge >= 9) & (edge < 18) & (x % 10 < 2))
    level += ink * (0.22 - 0.13 * wear)
    return np.clip(level[..., None] * [100, 150, 149], 0, 255)


class Lab:
    """Batch faces by finish, so repeated hardware costs no extra draw calls."""

    def __init__(self):
        self.faces = {}
        self.materials = {}

    def finish(self, name, rgb, roughness, metal=0, glow=0):
        color = [(v / 255) ** 2.2 for v in bytes.fromhex(rgb)]
        self.materials[name] = dict(
            name=name,
            pbrMetallicRoughness=dict(
                baseColorFactor=color + [1], roughnessFactor=roughness, metallicFactor=metal
            ),
        )
        if glow:
            self.materials[name]['emissiveFactor'] = [c * glow for c in color]

    def face(self, m, points, outward):
        p = np.array(points)
        if np.cross(p[1] - p[0], p[2] - p[0]) @ outward < 0:
            p = p[::-1]
        self.faces.setdefault(m, []).append(p)

    def box(self, m, x, y, z, w, h, d, bevel=0):
        """Six flats, twelve chamfers and eight triangular corner facets."""
        center = np.array([x, y, z])
        half = np.array([w, h, d]) / 2
        assert half.min() > bevel >= 0
        r = half - bevel
        for i, axis in enumerate(AXES):
            j, k = (i + 1) % 3, (i + 2) % 3
            for sign in SIGNS:
                c = center + sign * axis * half
                self.face(m, [c + u * AXES[j] * r + v * AXES[k] * r for u, v in CORNERS], sign * axis)
            if bevel:
                for u, v in CORNERS:
                    a, b = u * AXES[j], v * AXES[k]
                    c = center + (a + b) * r
                    self.face(
                        m,
                        [
                            c + side * axis * r + edge * bevel
                            for side, edge in [(-1, a), (1, a), (1, b), (-1, b)]
                        ],
                        a + b,
                    )
        if bevel:
            for corner in product(SIGNS, repeat=3):
                self.face(m, center + corner * (r + AXES * bevel), corner)

    def tube(self, m, path, radius, sides=12):
        """Parallel-transport rings along a centre line, with capped ends."""
        points = np.asarray(path, float)
        tangents = np.gradient(points, axis=0)
        tangents /= np.linalg.norm(tangents, axis=1, keepdims=True)
        direction = AXES[np.abs(tangents[0]).argmin()]
        a = np.arange(sides)[:, None] * (2 * np.pi / sides)
        for i, (point, axis) in enumerate(zip(points, tangents)):
            direction = direction - axis * (direction @ axis)
            direction /= np.linalg.norm(direction)
            ring = point + radius * (direction * np.cos(a) + np.cross(axis, direction) * np.sin(a))
            if i == 0:
                self.face(m, ring, -axis)
            else:
                for j in range(sides):
                    self.face(m, [prev[j - 1], prev[j], ring[j]], ring[j] - point)
                    self.face(m, [prev[j - 1], ring[j], ring[j - 1]], ring[j] - point)
            prev = ring
        self.face(m, ring, axis)

    def stud(self, m, x, y, z, radius, depth):
        self.tube(m, [(x, y, z), (x, y, z + depth)], radius)

    def write(self):
        data, accessors, views, primitives = bytearray(), [], [], []

        def add(array, kind, component, target):
            views.append(dict(buffer=0, byteOffset=len(data), byteLength=array.nbytes, target=target))
            data.extend(array.tobytes())
            accessors.append(
                dict(
                    bufferView=len(views) - 1,
                    type=kind,
                    count=len(array),
                    componentType=component,
                    min=array.min(axis=0).tolist(),
                    max=array.max(axis=0).tolist(),
                )
            )
            return len(accessors) - 1

        for i, polygons in enumerate(self.faces.values()):
            pos = np.concatenate(polygons).astype('<f4')
            counts = np.array([len(p) for p in polygons])
            starts = counts.cumsum() - counts
            a, b, c = (pos[starts + j] for j in range(3))
            normals = np.cross(b - a, c - a)
            normals /= np.linalg.norm(normals, axis=1, keepdims=True)
            assert np.isfinite(normals).all()
            indices = np.array(
                [(s, s + j, s + j + 1) for s, n in zip(starts, counts) for j in range(1, n - 1)],
                dtype='<u4',
            ).reshape(-1, 1)
            attrs = dict(
                POSITION=add(pos, 'VEC3', 5126, 34962),
                NORMAL=add(normals.repeat(counts, axis=0), 'VEC3', 5126, 34962),
            )
            primitives.append(
                dict(attributes=attrs, indices=add(indices, 'SCALAR', 5125, 34963), material=i, mode=4)
            )

        images = []
        for i, (name, polygons) in enumerate(self.faces.items()):
            if name not in ('Mat', 'Floor', 'Scope'):
                continue
            points = np.concatenate(polygons)
            coords = points[:, [0, 2]]
            if name == 'Mat':
                uv = (coords - [-0.7, 0.18]) / [1.4, 0.36]
                pixels = png(mat_texture())
            elif name == 'Floor':
                uv = (coords - [-1.5, -0.875]) / [4.2, 3]
                pixels = png(floor_texture())
            else:
                uv = (points[:, :2] - [0.408, 0.398]) / [0.18, 0.12]
                pixels = png(scope_texture())
            primitives[i]['attributes']['TEXCOORD_0'] = add(uv.astype('<f4'), 'VEC2', 5126, 34962)
            pbr = self.materials[name]['pbrMetallicRoughness']
            pbr['baseColorTexture'] = dict(index=len(images))
            images.append(dict(bufferView=len(views), mimeType='image/png'))
            views.append(dict(buffer=0, byteOffset=len(data), byteLength=len(pixels)))
            data.extend(pixels)
            data.extend(bytes(-len(data) % 4))

        doc = dict(
            images=images,
            textures=[dict(source=i) for i in range(len(images))],
            asset=dict(version='2.0'),
            scene=0,
            scenes=[dict(nodes=[0])],
            nodes=[dict(mesh=0)],
            meshes=[dict(primitives=primitives)],
            materials=[self.materials[m] for m in self.faces],
            accessors=accessors,
            bufferViews=views,
            buffers=[dict(byteLength=len(data))],
        )
        header = json.dumps(doc, separators=(',', ':')).encode()
        header += b' ' * (-len(header) % 4)
        glb = (
            struct.pack('<4sIII4s', b'glTF', 2, 28 + len(header) + len(data), len(header), b'JSON')
            + header
            + struct.pack('<I4s', len(data), b'BIN\0')
            + data
        )
        Path(__file__).with_name('lab.glb').write_bytes(glb)
        triangles = sum(accessors[p['indices']]['count'] for p in primitives) // 3
        print(f'{triangles} triangles, {len(primitives)} finishes, {len(glb)} bytes')


def build():
    lab = Lab()
    finish = lab.finish
    finish('Plaster', 'dde1da', 0.87)
    finish('Floor', '9ca8af', 0.61)
    finish('Aluminium', 'd4dbe0', 0.36, 0.42)
    finish('Graphite', '384650', 0.47, 0.13)
    finish('Steel', '819199', 0.51, 0.24)
    finish('Ivory', 'e5e5da', 0.52)
    finish('Cabinet', 'd0dfdc', 0.66)
    finish('Birch', 'caa57c', 0.62)
    finish('Bins', '638b9c', 0.57)
    finish('Mat', 'f6faf8', 0.8)
    finish('Diffuser', 'e4f5fc', 0.6, glow=0.55)

    finish('Enamel', 'e7ede6', 0.36, glow=0.22)
    finish('Rubber', '202935', 0.83)
    finish('Paper', 'f2edda', 0.77, glow=0.11)
    finish('Blue', '405d70', 0.4)
    finish('Clay', 'bd7758', 0.59)
    finish('Scope', 'ebf8fa', 0.28)
    finish('Screen', '142c38', 0.28)
    finish('Trace', '6fdbcd', 0.4, glow=0.62)
    finish('Ochre', 'deb568', 0.59)
    finish('Pegboard', 'a2b3b8', 0.67)
    room(lab)
    cabinets(lab)
    whiteboard(lab)
    cable_trays(lab)
    shelves(lab)
    tools(lab)
    organisers(lab)
    bench(lab)
    lab.write()


def room(lab):
    box = lab.box
    # The pedestal base at world zero sits on a 450 mm riser.
    box('Steel', 0.6, -0.49, 0.625, 4.2, 0.06, 3)
    for i, j in product(range(7), range(5)):
        box('Floor', -1.2 + 0.6 * i, -0.455, -0.575 + 0.6 * j, 0.599, 0.01, 0.599, 0.001)
    box('Plaster', 0.5, 0.95, -0.915, 4, 2.8, 0.08)
    box('Plaster', -1.54, 0.95, 0.625, 0.08, 2.8, 3)
    box('Steel', 0.5, -0.403, -0.864, 4, 0.094, 0.022)
    box('Steel', -1.489, -0.403, 0.636, 0.022, 0.094, 2.978)
    box('Ivory', 0.5, 2.29, -0.725, 4, 0.12, 0.3)
    box('Ivory', -1.35, 2.29, 0.775, 0.3, 0.12, 2.7)
    # Wall-mounted banks of opal task lights with a projecting sill.
    box('Graphite', -1.477, 1.17, 0.39, 0.046, 1.16, 2.24, 0.006)
    for j in range(4):
        z = -0.44 + j * 0.554
        for y, h in ((0.77, 0.28), (1.32, 0.77)):
            box('Diffuser', -1.448, y, z, 0.012, h, 0.53, 0.005)
    box('Ivory', -1.465, 0.572, 0.394, 0.07, 0.036, 2.292, 0.003)


def cabinets(lab):
    box, stud = lab.box, lab.stud
    # Recessed kick space, drawer reveals and bent metal pulls.
    box('Graphite', -0.12, -0.4, -0.65, 2.64, 0.1, 0.32, 0.008)
    box('Steel', -0.12, -0.015, -0.665, 2.72, 0.67, 0.41, 0.004)
    box('Birch', -0.12, 0.335, -0.64, 2.74, 0.03, 0.47, 0.004)
    for i in range(6):
        x = -1.25 + 0.452 * i
        for y, h in ((0.216, 0.196), (-0.116, 0.454)):
            box('Cabinet', x, y, -0.449, 0.445, h, 0.022, 0.004)
            if i in (2, 3, 4) and y > 0:
                continue
            for sign in SIGNS:
                box('Steel', x + sign * 0.084, y + h / 2 - 0.045, -0.428, 0.012, 0.018, 0.02)
            box('Aluminium', x, y + h / 2 - 0.045, -0.412, 0.18, 0.018, 0.012, 0.003)
    # Frame the existing .90 x .80 m divider above the continuous countertop.
    for x in (-0.562, 0.362):
        box('Aluminium', x, 0.75, -0.844, 0.024, 0.8, 0.062, 0.003)
        for y in (0.39, 1.11):
            stud('Graphite', x, y, -0.813, 0.005, 0.003)
    box('Aluminium', -0.1, 1.16, -0.844, 0.948, 0.02, 0.062, 0.002)
    box('Aluminium', -0.1, 0.361, -0.788, 0.855, 0.022, 0.074, 0.003)
    # Side return, also supporting parts organisers below the light.
    box('Graphite', -1.28, -0.4, 0.225, 0.32, 0.1, 1.15)
    box('Steel', -1.27, -0.015, 0.225, 0.43, 0.67, 1.22, 0.004)
    box('Birch', -1.25, 0.335, 0.225, 0.5, 0.03, 1.24, 0.004)
    for z in (-0.18, 0.225, 0.63):
        for y in (-0.235, -0.015, 0.205):
            box('Cabinet', -1.044, y, z, 0.022, 0.212, 0.398, 0.004)
            box('Graphite', -1.022, y + 0.042, z, 0.022, 0.024, 0.18, 0.005)


def whiteboard(lab):
    """Enamel skin on the partition with a pinned gripper detail and pen ledge."""
    box, stud = lab.box, lab.stud
    box('Enamel', -0.1, 0.76, -0.822, 0.89, 0.772, 0.006, 0.002)
    for x, m in ((-0.396, 'Blue'), (-0.22, 'Clay')):
        lab.tube('Ivory', [(x, 0.38, -0.79), (x + 0.116, 0.38, -0.79)], 0.008)
        lab.tube(m, [(x + 0.116, 0.38, -0.79), (x + 0.149, 0.38, -0.79)], 0.008)
    box('Paper', -0.303, 0.914, -0.818, 0.297, 0.21, 0.002)
    for x in (-0.422, -0.184):
        stud('Blue', x, 0.998, -0.817, 0.011, 0.006)
    # Front elevation of parallel jaws, centre lines and dimension marks.
    for s in SIGNS:
        x = -0.303 + s * 0.051
        box('Bins', x, 0.888, -0.816, 0.019, 0.072, 0.002)
        box('Bins', x - s * 0.018, 0.861, -0.816, 0.017, 0.018, 0.002)
        box('Steel', -0.303 + s * 0.081, 0.948, -0.816, 0.005, 0.048, 0.002)
        box('Steel', -0.303 + s * 0.056, 0.978, -0.816, 0.005, 0.012, 0.002)
        stud('Paper', x, 0.904, -0.815, 0.005, 0.001)
    box('Bins', -0.303, 0.938, -0.816, 0.14, 0.028, 0.002)
    box('Steel', -0.303, 0.978, -0.816, 0.106, 0.004, 0.002)
    for i in range(3):
        box('Steel', -0.303, 0.86 + i * 0.022, -0.816, 0.003, 0.014, 0.002)
    box('Bins', -0.214, 0.825, -0.816, 0.1, 0.006, 0.002)
    box('Ochre', -0.093, 0.975, -0.818, 0.084, 0.081, 0.002)
    for i in range(3):
        box('Birch', -0.1, 0.99 - i * 0.013, -0.816, 0.05 - i * 0.008, 0.004, 0.002)


def cable_trays(lab):
    """Folded channels under the rear bench rail and below the instruments."""
    box, stud = lab.box, lab.stud
    for z, y, x, length in ((0.214, 0.157, 0, 1.17), (-0.37, 0.203, 0.348, 0.79)):
        box('Steel', x, y, z, length, 0.006, 0.074, 0.002)
        for sign in SIGNS:
            box('Aluminium', x, y + 0.027, z + sign * 0.034, length, 0.048, 0.006, 0.002)
        for i in range(int(length / 0.05) - 1):
            slot = x - length / 2 + 0.05 * (i + 1)
            if z > 0 or abs(slot - 0.285) > 0.04:
                box('Graphite', slot, y + 0.024, z + 0.038, 0.022, 0.01, 0.002)
        for sign in SIGNS:
            xx = x + sign * (length / 2 - 0.052)
            if z > 0:
                box('Steel', xx, 0.241, 0.214, 0.028, 0.066, 0.066, 0.002)
            else:
                box('Steel', xx, 0.287, -0.403, 0.025, 0.066, 0.039, 0.002)
            stud('Graphite', xx, y + 0.04, z + 0.037, 0.005, 0.003)
    for xx in (-0.05, 0.746):
        box('Graphite', xx, 0.23, -0.37, 0.006, 0.056, 0.076, 0.001)
    # Two runs of insulated wire sitting in the return tray.
    for i, m in enumerate(('Rubber', 'Blue')):
        lab.tube(m, [(-0.046, 0.214, -0.38 + i * 0.022), (0.742, 0.214, -0.38 + i * 0.022)], 0.008)


def shelves(lab):
    box, stud = lab.box, lab.stud
    for x in (0.408, 0.957):
        box('Graphite', x, 0.875, -0.85, 0.036, 1.05, 0.05, 0.004)
    for y in (0.63, 0.9):
        box('Aluminium', 0.687, y, -0.62, 0.608, 0.024, 0.41, 0.003)
        for x in (0.408, 0.957):
            box('Steel', x, y - 0.028, -0.645, 0.026, 0.032, 0.36, 0.003)
        for i in range(3):
            x = 0.482 + i * 0.169
            bin_color = 'Bins' if (i, y) != (1, 0.9) else 'Steel'
            box(bin_color, x, y + 0.095, -0.614, 0.156, 0.166, 0.325, 0.009)
            box('Blue', x, y + 0.185, -0.614, 0.162, 0.014, 0.336, 0.004)
            box('Paper', x, y + 0.084, -0.4505, 0.091, 0.04, 0.002)
            box('Graphite', x, y + 0.14, -0.4495, 0.08, 0.014, 0.004, 0.001)
            box('Steel', x - 0.013, y + 0.09, -0.449, 0.051, 0.006, 0.001)
            box('Steel', x - 0.02, y + 0.078, -0.449, 0.037, 0.004, 0.001)
            box('Ochre' if i == 2 else 'Blue', x + 0.032, y + 0.084, -0.449, 0.012, 0.027, 0.001)
    # Instruments on four isolation feet.
    for x, w in ((0.54, 0.308), (0.878, 0.315)):
        for i, j in CORNERS:
            box('Rubber', x + i * 0.11, 0.358, -0.625 + j * 0.123, 0.034, 0.016, 0.036, 0.004)
        box('Ivory', x, 0.454, -0.625, w, 0.176, 0.327, 0.01)
        box('Steel', x, 0.454, -0.4575, w - 0.016, 0.16, 0.008, 0.003)
    box('Scope', 0.498, 0.458, -0.45, 0.18, 0.12, 0.007, 0.003)
    for i in range(3):
        for j in range(4):
            stud('Graphite', 0.609 + 0.022 * i, 0.407 + j * 0.032, -0.4535, 0.009, 0.016)
    box('Screen', 0.839, 0.483, -0.45, 0.18, 0.073, 0.007)
    for i in range(3):
        stud(('Clay', 'Rubber', 'Trace')[i], 0.783 + i * 0.053, 0.408, -0.4535, 0.014, 0.02)
    for y in (0.423, 0.49):
        stud('Graphite', 0.98, y, -0.4535, 0.023, 0.025)

    # Seven-segment voltage and current readouts.
    for x0, value, m in ((0.786, '240', 'Trace'), (0.865, '125', 'Ochre')):
        for j, digit in enumerate(value):
            x = x0 + j * 0.019
            for k in {'0': '012345', '1': '12', '2': '01643', '4': '5612', '5': '05623'}[digit]:
                a, b = [(0, 2), (1, 1), (1, -1), (0, -2), (-1, -1), (-1, 1), (0, 0)][int(k)]
                box(
                    m,
                    x + 0.006 * a,
                    0.483 + 0.009 * b,
                    -0.4455,
                    0.003 if a else 0.011,
                    0.015 if a else 0.003,
                    0.002,
                )
        stud(m, x0 + 0.0095, 0.466, -0.4465, 0.002, 0.002)
    for x in (0.98, 0.609, 0.631, 0.653):
        for y in ([0.423, 0.49] if x == 0.98 else [0.407, 0.439, 0.471, 0.503]):
            stud('Ivory', x, y, -0.4285 if x == 0.98 else -0.4375, 0.019 if x == 0.98 else 0.007, 0.003)


def organisers(lab):
    box, tube = lab.box, lab.tube
    # Stack of latching sample cases on the left return.
    for i, m in enumerate(('Blue', 'Bins', 'Steel')):
        y = 0.35 + i * 0.075
        box(m, -1.248, y + 0.03, -0.134, 0.298, 0.06, 0.383, 0.007)
        box('Graphite', -1.248, y + 0.0675, -0.134, 0.302, 0.015, 0.39, 0.003)
        box('Paper', -1.098, y + 0.031, -0.134, 0.002, 0.031, 0.103)
        for z in (-0.266, -0.002):
            box('Steel', -1.09, y + 0.052, z, 0.014, 0.04, 0.034, 0.003)
    # Bench wire dispenser, axle and flanges.
    box('Blue', -1.282, 0.363, 0.405, 0.24, 0.026, 0.456, 0.006)
    for z in (0.206, 0.604):
        box('Steel', -1.282, 0.441, z, 0.05, 0.13, 0.016, 0.003)
    tube('Aluminium', [(-1.282, 0.49, 0.214), (-1.282, 0.49, 0.24)], 0.015)
    for i, m in enumerate(('Clay', 'Ochre', 'Bins')):
        z = 0.24 + i * 0.12
        for t in (z, z + 0.095):
            lab.stud('Graphite', -1.282, 0.49, t, 0.103, 0.009)
        lab.stud(m, -1.282, 0.49, z + 0.009, 0.083 - i * 0.008, 0.086)
        lab.stud('Aluminium', -1.282, 0.49, z + 0.104, 0.015, 0.012 if i == 2 else 0.016)
    # Surface raceway below the task lights, sockets and covers.
    box('Steel', -1.481, 0.47, 0.2, 0.038, 0.097, 2)
    for i in range(10):
        z = -0.68 + i * 0.19
        box('Ivory', -1.458, 0.47, z, 0.008, 0.083, 0.166, 0.003)
        for offset in (-0.041, 0.041):
            tube('Graphite', [(-1.454, 0.47, z + offset), (-1.45, 0.47, z + offset)], 0.026)


def tools(lab):
    box, stud = lab.box, lab.stud
    box('Graphite', -1.03, 0.843, -0.857, 0.86, 0.71, 0.036, 0.006)
    box('Pegboard', -1.03, 0.843, -0.832, 0.828, 0.675, 0.014, 0.004)
    for i, j in product(range(20), range(16)):
        if j not in (8, 9):
            stud('Steel', -1.41 + i * 0.04, 0.543 + j * 0.04, -0.825, 0.005, 0.001)
    for i in range(5):
        x = -1.375 + i * 0.064
        box('Graphite', x, 0.862, -0.807, 0.05, 0.025, 0.036, 0.004)
        lab.tube(
            'Clay' if i in (0, 3) else 'Blue',
            [(x, 0.8745, -0.807), (x, 1.003 - i * 0.012, -0.807)],
            0.017,
        )
        lab.tube('Graphite', [(x, 1.003 - i * 0.012, -0.807), (x, 1.016 - i * 0.012, -0.807)], 0.016)
        lab.tube('Aluminium', [(x, 0.71 + i * 0.018, -0.807), (x, 0.8495, -0.807)], 0.005)
    for i in range(4):
        x = -1.01 + i * 0.095
        # Magnetic clips, satin combination spanners with forked jaws.
        stud('Graphite', x, 0.89, -0.825, 0.013, 0.017)
        y = 0.736 + i * 0.026
        box('Ivory', x, (1 + y) / 2, -0.802, 0.022, 1 - y, 0.012, 0.003)
        box('Ivory', x, 1.012, -0.802, 0.064, 0.024, 0.012, 0.005)
        for side in SIGNS:
            box('Ivory', x + side * 0.024, 1.043, -0.802, 0.016, 0.038, 0.012, 0.004)
        stud('Ivory', x, y, -0.796, 0.026, 0.008)
        stud('Steel', x, y, -0.788, 0.013, 0.002)


def bench(lab):
    box, stud = lab.box, lab.stud
    # Frame bears on the underside of the authored slab, y = .34.
    for x, z in product((-0.66, 0.66), (0.21, 0.51)):
        box('Rubber', x, -0.434, z, 0.067, 0.032, 0.067, 0.006)
        box('Aluminium', x, -0.039, z, 0.05, 0.758, 0.05, 0.002)
        if z > 0.3:
            box('Graphite', x, -0.039, z + 0.026, 0.009, 0.752, 0.002)
        box('Graphite', x + np.sign(x) * 0.026, -0.039, z, 0.002, 0.752, 0.009)
    for z in (0.21, 0.51):
        box('Aluminium', 0, 0.307, z, 1.27, 0.066, 0.05, 0.003)
        for y in (0.291, 0.323):
            box('Graphite', 0, y, z + 0.026, 1.264, 0.007, 0.002)
    for x in (-0.66, 0.66):
        for y in (0.307, -0.28):
            box('Aluminium', x, y, 0.36, 0.05, 0.066, 0.25, 0.003)
            box('Graphite', x + 0.026, y, 0.36, 0.002, 0.009, 0.246)
    box('Graphite', -0.03, -0.235, 0, 0.34, 0.43, 0.26, 0.008)
    box('Steel', -0.03, -0.01, 0, 0.36, 0.02, 0.28, 0.003)
    # Freestanding support for the live telemetry display.
    box('Graphite', -0.36, -0.437, -0.05, 0.172, 0.026, 0.16, 0.005)
    box('Steel', -0.36, 0.0555, -0.05, 0.04, 0.959, 0.02)
    # Drive harness with strain relief, drooping to a trunk below the counter.
    lab.tube('Graphite', [(0.03, 0.294, 0), (0.062, 0.294, 0)], 0.019, 8)
    lab.tube('Rubber', [(0.062, 0.294, 0), (0.09, 0.294, 0)], 0.014)
    t = np.linspace(0, 1, 36)[:, None]
    curve = (
        (1 - t) ** 3 * [0.09, 0.294, 0]
        + 3 * t * (1 - t) ** 2 * [0.32, 0.294, 0]
        + 3 * t * t * (1 - t) * [0.285, 0.23, -0.118]
        + t**3 * [0.285, 0.23, -0.299]
    )
    curve[1, 1:] = curve[0, 1:]
    curve[-2, :2] = curve[-1, :2]
    lab.tube('Rubber', curve, 0.009)
    box('Graphite', 0.285, 0.23, -0.316, 0.056, 0.042, 0.034, 0.003)
    for x in (-0.66, 0.66):
        box('Steel', x, 0.296, 0.54, 0.044, 0.077, 0.006, 0.002)
        for y in (0.273, 0.318):
            stud('Graphite', x, y, 0.543, 0.008, 0.004)
            stud('Aluminium', x, y, 0.547, 0.004, 0.002)
    box('Graphite', 0, 0.35, 0.562, 1.45, 0.012, 0.004, 0.001)
    box('Birch', 0, 0.378, 0.562, 1.45, 0.044, 0.004, 0.001)
    for x in (-0.542, 0.542):
        box('Mat', x, 0.401, 0.36, 0.316, 0.002, 0.36, 0.0008)


if __name__ == '__main__':
    build()
