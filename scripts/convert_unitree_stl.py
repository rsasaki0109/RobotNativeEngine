"""Build the G1 and H1 GLBs and visual-only URDFs from vendored binary STLs.

Run with Python 3 and NumPy. No sampling, welding tolerance or mesh repairs.
All coordinates remain in metres in the original URDF link frame.
"""

import json
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET

import numpy as np


# Linear RGB, metallic, roughness. Finishes are authored here, not in the STLs.
SHELL = "Satin shell"
JOINT = "Graphite housing"
RUBBER = "Grip rubber"
VISOR = "Smoked visor"
ALLOY = "Brushed alloy"
FRAME = "Anodized frame"
GLOSS = "Gloss graphite"
SILVER = "Satin aluminium"
FINISHES = {
    SILVER: ((0.38, 0.41, 0.44), 0.32, 0.38),
    GLOSS: ((0.042, 0.050, 0.06), 0.12, 0.24),
    SHELL: ((0.57, 0.60, 0.63), 0.16, 0.37),
    JOINT: ((0.067, 0.076, 0.088), 0.26, 0.43),
    RUBBER: ((0.013, 0.016, 0.020), 0.0, 0.84),
    VISOR: ((0.027, 0.037, 0.050), 0.08, 0.215),
    ALLOY: ((0.32, 0.35, 0.38), 0.76, 0.30),
    FRAME: ((0.18, 0.20, 0.22), 0.38, 0.34),
}

# Both sides use the same component ranks, largest surface area first.
# The first entry applies to all unlisted ranks (including internal cavities).
G1 = {
    "head": (VISOR, {}),  # One continuous helmet, including the face.
    "torso": (JOINT, {0: FRAME, 1: SHELL, 2: SHELL, 3: FRAME, 9: ALLOY, 10: ALLOY}),
    "logo": (JOINT, {}),
    "pelvis": (JOINT, {}),
    "pelvis_contour": (SHELL, {}),
    "waist_support": (SHELL, {}),
    "waist_roll": (JOINT, {}),
    "waist_yaw": (JOINT, {1: FRAME, 3: ALLOY, 4: ALLOY}),
    "hip_pitch": (JOINT, {1: FRAME}),
    "hip_roll": (SHELL, {}),
    "hip_yaw": (JOINT, {0: SHELL, 4: FRAME}),
    "knee": (JOINT, {0: SHELL, 1: SHELL, 6: ALLOY, 7: ALLOY}),
    "ankle_pitch": (ALLOY, {}),
    "ankle_roll": (JOINT, {1: RUBBER, 2: FRAME, 4: ALLOY}),
    "shoulder_pitch": (JOINT, {}),
    "shoulder_roll": (SHELL, {}),
    "shoulder_yaw": (SHELL, {1: JOINT}),
    "elbow": (FRAME, {}),
    "wrist_roll_rubber_hand": (RUBBER, {}),
    "wrist_roll": (SHELL, {}),
    "wrist_pitch": (JOINT, {}),
    "wrist_yaw": (FRAME, {}),
    "hand_palm": (SHELL, {}),
    "hand_thumb_0": (JOINT, {}),
    "hand_thumb_1": (FRAME, {}),
    "hand_thumb_2": (SHELL, {1: RUBBER}),
    "hand_index_0": (FRAME, {}),
    "hand_index_1": (SHELL, {1: RUBBER}),
    "hand_middle_0": (FRAME, {}),
    "hand_middle_1": (SHELL, {1: RUBBER}),
}

# H1 has one continuous outer surface from the waist to the sensor head.
H1 = {
    "torso": (GLOSS, {}),
    "logo": (SHELL, {}),
    "pelvis": (FRAME, {}),
    "shoulder_pitch": (JOINT, {}),
    "shoulder_roll": (FRAME, {}),
    "shoulder_yaw": (JOINT, {}),
    "elbow": (SILVER, {1: RUBBER}),
    "hip_yaw": (JOINT, {}),
    "hip_roll": (JOINT, {}),
    "hip_pitch": (SILVER, {}),
    "knee": (FRAME, {}),
    "ankle": (RUBBER, {}),
}


def components(count, a, b):
    """Connected labels for an undirected graph, rooted at the lowest index."""
    parent = np.arange(count)
    while True:
        x, y = parent[a], parent[b]
        if np.array_equal(x, y):
            return parent
        np.minimum.at(parent, np.maximum(x, y), np.minimum(x, y))
        while not np.array_equal(parent, parent[parent]):
            parent = parent[parent]


def topology(triangles):
    """Find edge-connected bodies and smooth corner fans within each body."""
    points = triangles.reshape(-1, 3)
    _, vertex = np.unique(points, axis=0, return_inverse=True)
    vertex = vertex.ravel().astype(np.int64)
    # Each directed edge is identified by the index of its first corner.
    following = np.arange(len(points)).reshape(-1, 3)[:, [1, 2, 0]].ravel()
    start, end = vertex, vertex[following]
    edges = np.minimum(start, end) * len(points) + np.maximum(start, end)
    order = np.argsort(edges, kind="stable")
    adjacent = np.diff(edges[order]) == 0
    i, j = order[:-1][adjacent], order[1:][adjacent]
    bodies = components(len(triangles), i // 3, j // 3)

    a, b, c = triangles.transpose(1, 0, 2)
    cross = np.cross(b - a, c - a)
    area = np.linalg.norm(cross, axis=1)
    if np.any(area == 0):
        raise ValueError("Zero-area STL face")
    face = cross / area[:, None]
    areas = np.bincount(bodies, weights=area)
    ranked = np.argsort(-areas, kind="stable")
    ranks = np.empty_like(ranked)
    ranks[ranked] = np.arange(len(ranked))

    # Smooth only across oppositely directed manifold edges below 38 degrees.
    paired = adjacent & ~np.r_[False, adjacent[:-1]] & ~np.r_[adjacent[1:], False]
    cosine = (face[i // 3] * face[j // 3]).sum(axis=1)
    smooth = paired[adjacent] & (start[i] == end[j]) & (cosine > np.cos(np.deg2rad(38)))
    i, j = i[smooth], j[smooth]
    fans = components(len(points), np.r_[i, j], np.r_[following[j], following[i]])

    # Angle weighting avoids a bias towards densely tessellated fillets.
    u = points[following] - points
    v = points[following[following]] - points
    angles = np.arctan2(area.repeat(3), (u * v).sum(axis=1))
    normals = np.zeros_like(points)
    corners = face.repeat(3, axis=0)
    np.add.at(normals, fans, corners * angles[:, None])
    used = np.unique(fans)
    length = np.linalg.norm(normals[used], axis=1)
    normals[used] /= np.where(length > 0, length, 1)[:, None]
    # A long fan around a sharp tip can turn back on itself even though
    # each local dihedral is small. Keep those few tips flat.
    divergent = (normals[fans] * corners).sum(axis=1) < 0.5
    flat = np.isin(fans, fans[divergent])
    fans[flat] = np.flatnonzero(flat)
    normals[flat] = corners[flat]
    return ranks[bodies], fans.reshape(-1, 3), normals


def write_glb(source, output, table):
    data = source.read_bytes()
    count, = struct.unpack_from("<I", data, 80)
    if len(data) != 84 + 50 * count:
        raise ValueError(f"Invalid binary STL: {source}")
    records = np.frombuffer(data, offset=84, dtype=[
        ("normal", "<3f4"), ("corners", "<9f4"), ("attribute", "<u2")
    ])
    triangles = records["corners"].astype(np.float64).reshape(-1, 3, 3)
    ranks, fans, normals = topology(triangles)
    key = source.stem.removeprefix("left_").removeprefix("right_").removesuffix("_link")
    default, overrides = table[key]
    names = [overrides.get(rank, default) for rank in range(ranks.max() + 1)]
    if not overrides.keys() <= set(range(len(names))):
        raise ValueError(f"Missing component in {source}")
    binary = bytearray()
    views, accessors, materials, primitives = [], [], [], []

    def accessor(data, kind, component, target, **extra):
        views.append(dict(buffer=0, byteOffset=len(binary), byteLength=data.nbytes, target=target))
        binary.extend(data.tobytes())
        binary.extend(bytes(-len(binary) % 4))
        accessors.append(dict(bufferView=len(views) - 1, componentType=component,
                              count=len(data), type=kind, **extra))
        return len(accessors) - 1

    finishes = np.array(names)[ranks]
    for name in dict.fromkeys(names):
        mask = finishes == name
        vertices, indices = np.unique(fans[mask].ravel(), return_inverse=True)
        if len(vertices) > 65535:
            raise ValueError(f"Too many vertices for 16-bit GLB indices: {source}")
        xyz = triangles.reshape(-1, 3)[vertices].astype("<f4")
        n = normals[vertices].astype("<f4")
        rgb, metal, rough = FINISHES[name]
        materials.append(dict(name=name, pbrMetallicRoughness=dict(
            baseColorFactor=[*rgb, 1.0], metallicFactor=metal, roughnessFactor=rough)))
        primitives.append(dict(
            attributes=dict(
                POSITION=accessor(xyz, "VEC3", 5126, 34962,
                                  min=xyz.min(axis=0).tolist(), max=xyz.max(axis=0).tolist()),
                NORMAL=accessor(n, "VEC3", 5126, 34962)),
            indices=accessor(indices.astype("<u2"), "SCALAR", 5123, 34963),
            material=len(materials) - 1, mode=4))

    document = dict(
        asset=dict(version="2.0", generator="scripts/convert_unitree_stl.py"),
        scene=0, scenes=[dict(nodes=[0])], nodes=[dict(name=source.stem, mesh=0)],
        meshes=[dict(primitives=primitives)], materials=materials, accessors=accessors,
        bufferViews=views, buffers=[dict(byteLength=len(binary))])
    text = json.dumps(document, separators=(",", ":"), allow_nan=False).encode()
    text += b" " * (-len(text) % 4)
    output.write_bytes(
        struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(binary))
        + struct.pack("<I4s", len(text), b"JSON") + text
        + struct.pack("<I4s", len(binary), b"BIN\0") + binary)
    return len(records)


def convert(package, table, variants):
    folder = package / "glb"
    folder.mkdir(exist_ok=True)
    counts = {}
    for variant in variants:
        source = package / f"{variant}.urdf"
        original = source.read_bytes()
        paths = [Path(mesh.attrib["filename"]) for mesh in
                 ET.fromstring(original).findall("./link/visual/geometry/mesh")]
        for path in sorted(set(paths) - counts.keys()):
            counts[path] = write_glb(package / path, folder / path.with_suffix(".glb").name, table)

        # Preserve the exact XML bytes outside the visual mesh references.
        def replace(match):
            return re.sub(rb'filename="meshes/(\w+)\.STL"', rb'filename="glb/\1.glb"', match[0])

        visual = re.sub(rb"<visual\b[^>]*>.*?</visual>", replace, original, flags=re.S)
        name = variant.removesuffix(".rne") + ".rne.visual.urdf"
        if visual.count(b'filename="glb/') != len(paths):
            raise ValueError(f"Unexpected visual mesh path in {source}")
        (package / name).write_bytes(visual)
        print(name, len(paths), "meshes,", sum(counts[p] for p in paths), "triangles")
    print(package.name, len(counts), "unique meshes,", sum(counts.values()), "triangles")


if __name__ == "__main__":
    robots = Path(__file__).resolve().parents[1] / "assets/robots"
    convert(robots / "g1_description", G1, [
        "g1_23dof", "g1_29dof_with_hand", "g1_12dof.rne", "g1_12dof_hulls.rne"])
    convert(robots / "h1_description", H1, ["h1.rne"])
