"""Derive RNE-supported meshes from the vendored Unitree COLLADA visuals.

Development dependency: ``python -m pip install trimesh pycollada``.
The upstream DAE and URDF files remain unchanged. This writes

* ``stl/*.stl`` and ``*.rne.urdf``: one mesh per link, without materials.
  Example 139 pins this URDF's SHA-256.
* ``glb/*.glb`` and ``*.rne.visual.urdf``: the same triangles with the upstream
  colours and normals, one primitive per material. The URDF is ``*.rne.urdf``
  with only its mesh paths changed, so the physics is the same.

GLB vertices stay in the URDF link frame (metres, Z up), as in the STL.
"""

import json
import struct
from pathlib import Path

import collada
import numpy as np
import trimesh

# The COLLADA files carry only a diffuse colour; the finish is chosen here.
ROUGHNESS = 0.5
RUBBER_ROUGHNESS = 0.85
FOOT_MATERIAL = "\u8db3\u7aef"  # upstream's name for the rubber foot tip


def write_glb(source: Path, output: Path) -> None:
    """Writes the COLLADA scene at `source` with one primitive per material."""
    binary = bytearray()
    views, accessors, materials, primitives = [], [], [], []

    def accessor(array: np.ndarray, kind: str, component: int, target: int, **extra) -> int:
        data = array.tobytes()
        views.append(
            {"buffer": 0, "byteOffset": len(binary), "byteLength": len(data), "target": target}
        )
        binary.extend(data)
        accessors.append(
            {"bufferView": len(views) - 1, "componentType": component,
             "count": len(array), "type": kind, **extra}
        )
        return len(accessors) - 1

    document = collada.Collada(str(source))
    if document.assetInfo.unitmeter != 1.0:
        raise ValueError(f"{source.name}: expected metres")
    for geometry in document.scene.objects("geometry"):
        for part in geometry.primitives():
            triangles = part.vertex[part.vertex_index]
            normals = part.normal[part.normal_index]
            # Upstream has a few zero normals; those corners take their face's,
            # and a triangle without an area, which draws nothing, takes +Z.
            faces = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
            faces[np.linalg.norm(faces, axis=1) == 0.0] = (0.0, 0.0, 1.0)
            missing = np.linalg.norm(normals, axis=2) < 1.0e-6
            normals = np.where(missing[:, :, None], faces[:, None, :], normals)
            normals = normals / np.linalg.norm(normals, axis=2, keepdims=True)
            corners = np.concatenate((triangles, normals), axis=2).reshape(-1, 6).astype("<f4")
            vertices, indices = np.unique(corners, axis=0, return_inverse=True)
            positions, normals = vertices[:, :3], vertices[:, 3:]
            name = part.material.id
            materials.append(
                {"name": name, "pbrMetallicRoughness": {
                    "baseColorFactor": [float(value) for value in part.material.effect.diffuse],
                    "metallicFactor": 0.0,
                    "roughnessFactor": RUBBER_ROUGHNESS if FOOT_MATERIAL in name else ROUGHNESS}}
            )
            primitives.append(
                {"attributes": {
                    "POSITION": accessor(positions, "VEC3", 5126, 34962,
                                         min=positions.min(axis=0).tolist(),
                                         max=positions.max(axis=0).tolist()),
                    "NORMAL": accessor(normals, "VEC3", 5126, 34962)},
                 "indices": accessor(indices.astype("<u4").reshape(-1), "SCALAR", 5125, 34963),
                 "material": len(materials) - 1}
            )

    text = json.dumps(
        {"asset": {"version": "2.0", "generator": "scripts/convert_unitree_collada.py"},
         "scene": 0, "scenes": [{"nodes": [0]}],
         "nodes": [{"name": source.stem, "mesh": 0}],
         "meshes": [{"name": source.stem, "primitives": primitives}],
         "materials": materials, "accessors": accessors, "bufferViews": views,
         "buffers": [{"byteLength": len(binary)}]},
        separators=(",", ":"),
    ).encode()
    text += b" " * (-len(text) % 4)
    output.write_bytes(
        struct.pack("<4sII", b"glTF", 2, 28 + len(text) + len(binary))
        + struct.pack("<I4s", len(text), b"JSON") + text
        + struct.pack("<I4s", len(binary), b"BIN\0") + bytes(binary)
    )


def convert(package: Path, urdf_name: str) -> None:
    for folder in ("stl", "glb"):
        (package / folder).mkdir(exist_ok=True)
    for source in sorted((package / "dae").glob("*.dae")):
        loaded = trimesh.load(source, force="scene")
        mesh = loaded.to_geometry() if isinstance(loaded, trimesh.Scene) else loaded
        mesh.export(package / "stl" / f"{source.stem}.stl")
        write_glb(source, package / "glb" / f"{source.stem}.glb")

    source_urdf = package / urdf_name
    text = source_urdf.read_text(encoding="utf-8")
    for suffix, folder in ((".rne.urdf", "stl"), (".rne.visual.urdf", "glb")):
        source_urdf.with_suffix(suffix).write_text(
            text.replace(
                f"package://{package.name}/dae/", f"package://{package.name}/{folder}/"
            ).replace(".dae", f".{folder}"),
            encoding="utf-8",
        )


if __name__ == "__main__":
    repo = Path(__file__).resolve().parents[1]
    convert(repo / "assets/robots/go2_description", "go2_description.urdf")
