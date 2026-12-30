"""Takes PLATEAU's buildings around the run's way, with their facade photos.

    python3 scripts/street_film/buildings.py shibuya

Needs lxml and Pillow, and the area's CityGML (scripts/fetch_plateau_tokyo.py).
"""

import sys, io, zipfile, json, math
from pathlib import Path
import numpy as np
from lxml import etree
from PIL import Image

sys.path.insert(0, str(Path(__file__).parents[1]))
import fetch_plateau_tokyo as fetch
from concurrent.futures import ThreadPoolExecutor

G = "{http://www.opengis.net/gml}"
APP = "{http://www.opengis.net/citygml/appearance/2.0}"
B = "{http://www.opengis.net/citygml/building/2.0}"
A = Path("target/chase-assets")
CENTRE = {"shibuya": (35.6590, 139.7010), "shinjuku": (35.6905, 139.6955)}
MESH = {
    "shibuya": ["53393585", "53393586", "53393595", "53393596"],
    "shinjuku": ["53394524", "53394525", "53394514", "53394515", "53394534", "53394535"],
}
area = sys.argv[1]
REACH = 260.0
F = json.load(open(f"target/near/{area}/overlay.json"))
mid = np.mean([f["truth"][:2] for f in F], 0)
lat0, lon0 = map(math.radians, CENTRE[area])
a, e2 = 6378137.0, 0.00669438002290


def ecef(lat, lon, h):
    n = a / np.sqrt(1 - e2 * np.sin(lat) ** 2)
    return np.stack(
        [
            (n + h) * np.cos(lat) * np.cos(lon),
            (n + h) * np.cos(lat) * np.sin(lon),
            (n * (1 - e2) + h) * np.sin(lat),
        ],
        -1,
    )


o = ecef(np.float64(lat0), np.float64(lon0), 0.0)
R = np.array(
    [
        [-math.sin(lon0), math.cos(lon0), 0],
        [-math.sin(lat0) * math.cos(lon0), -math.sin(lat0) * math.sin(lon0), math.cos(lat0)],
    ]
)


def local(text):
    p = np.array(text.split(), float).reshape(-1, 3)
    en = (ecef(np.radians(p[:, 0]), np.radians(p[:, 1]), p[:, 2] * 0) - o) @ R.T
    return np.column_stack([en, p[:, 2]])


faces = []
need = {}
for mesh in MESH[area]:
    path = Path(f"target/plateau/tokyo23/{mesh}_bldg_6697_2_op.gml")
    tree = etree.parse(str(path))
    root = tree.getroot()
    tex = {}
    for t in root.iter(APP + "ParameterizedTexture"):
        uri = t.findtext(APP + "imageURI")
        for c in t.iter(APP + "textureCoordinates"):
            tex[c.get("ring")[1:]] = (uri, c.text)
    for b in root.iter(B + "Building"):
        first = next(b.iter(G + "posList"), None)
        if first is None:
            continue
        p = local(first.text)
        if np.hypot(*(p[:, :2].mean(0) - mid)) > REACH + 60:
            continue
        polys = [
            (s.tag.split("}")[1], q)
            for s in b.iter(
                B + "WallSurface",
                B + "RoofSurface",
                B + "GroundSurface",
                B + "OuterCeilingSurface",
                B + "OuterFloorSurface",
                B + "ClosureSurface",
            )
            for q in s.iter(G + "Polygon")
        ]
        if not polys:
            polys = [("LOD1", q) for s in b.iter(B + "lod1Solid") for q in s.iter(G + "Polygon")]
        for kind, q in polys:
            rings = []
            for r in q.iter(G + "LinearRing"):
                pos = r.find(G + "posList")
                if pos is None:
                    continue
                pts = local(pos.text)[:-1]
                t = tex.get(r.get(G + "id"))
                uv = np.array(t[1].split(), float).reshape(-1, 2)[:-1] if t else None
                if uv is not None and len(uv) != len(pts):
                    uv = None
                rings.append((pts, uv, t[0] if t else None))
            if not rings:
                continue
            img = rings[0][2] if rings[0][1] is not None else None
            if img:
                need[img] = min(
                    need.get(img, 1e9), float(np.hypot(*(rings[0][0][:, :2] - mid).T).min())
                )
            faces.append(
                dict(
                    kind=kind,
                    image=img,
                    rings=[r[0].round(3).tolist() for r in rings],
                    uv=[r[1].tolist() if r[1] is not None else None for r in rings],
                )
            )
    print(mesh, len(faces), len(need), flush=True)
json.dump(faces, open(A / f"city-{area}.json", "w"))
z = zipfile.ZipFile(io.BufferedReader(fetch.HttpRangeFile(fetch.ARCHIVE), buffer_size=1 << 20))
names = set(z.namelist())
out = A / "facades"
out.mkdir(exist_ok=True)
todo = [
    (i, d)
    for i, d in need.items()
    if not (out / i.replace("/", "_")).exists() and f"{fetch.ROOT}/bldg/{i}" in names
]


def get(part):
    z = zipfile.ZipFile(io.BufferedReader(fetch.HttpRangeFile(fetch.ARCHIVE), buffer_size=1 << 18))
    for i, d in part:
        im = Image.open(io.BytesIO(z.read(f"{fetch.ROOT}/bldg/{i}"))).convert("RGB")
        s = 4096 if d < 60 else 1024 if d < 150 else 512
        im.thumbnail((s, s), Image.LANCZOS)
        im.save(out / i.replace("/", "_"), quality=92)


with ThreadPoolExecutor(8) as ex:
    list(ex.map(get, [todo[k::8] for k in range(8)]))
print("images", len(need), "fetched", len(todo))
