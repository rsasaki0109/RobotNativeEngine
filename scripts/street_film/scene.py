"""Renders example 152's robot on its street in Blender's Cycles, frame by frame.

    python scripts/street_film/scene.py shinjuku target/chase-frames/shinjuku --signals

The run is the example's own (its `--render-overlay`): the robot's way, the people
around it, the LiDAR scans and the satellite signals. PLATEAU's buildings carry their
photos, the street and the leaves the colours of Tokyo's 2023 survey, and what the
survey met standing on the street is drawn as people. The LiDAR's beams that meet a
person are cast again onto the person's finer shape; returns from what is not drawn
are left out. See example 152's README for what has to run first. Frames that
are already there are kept, so a stopped render goes on where it was.
"""

import bpy, sys, os, json, math, argparse, time
from pathlib import Path
import numpy as np
from mathutils import Vector, Matrix
from mathutils.geometry import tessellate_polygon
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).parent))
import gait

A = Path("target/chase-assets")
FPS = 30
ap = argparse.ArgumentParser()
ap.add_argument("area")
ap.add_argument("out")
ap.add_argument("--frames", default="0:361")
ap.add_argument("--samples", type=int, default=24)
ap.add_argument("--scale", type=int, default=100)
ap.add_argument("--signals", action="store_true")
ap.add_argument("--no-lidar", action="store_true")
o = ap.parse_args()
LOOK = dict(
    shibuya=dict(
        sky="evening_road_01_puresky",
        turn=2.2,
        sky_gain=1.15,
        sun=(math.radians(66), 0, 2.1),
        sun_gain=2.2,
        sun_colour=(1, 0.72, 0.48),
    ),
    shinjuku=dict(
        sky="evening_road_01_puresky",
        turn=0.4,
        sky_gain=2.6,
        sun=(math.radians(64), 0, -0.9),
        sun_gain=2.0,
        sun_colour=(1, 0.74, 0.5),
    ),
)[o.area]
SHIFT = dict(shibuya=15.005, shinjuku=38.0)[o.area]
D = np.load(A / f"street-{o.area}.npz")
FR = json.load(open(f"target/near/{o.area}/overlay.json"))
way = np.array([f["truth"][:2] for f in FR])
mid = way.mean(0)


def bends(at):
    x, y = ((at - D["mid"]) / 30).T
    x, y = 1.6 * np.tanh(x / 1.6), 1.6 * np.tanh(y / 1.6)
    return np.stack([np.ones_like(x), x, y, x * x, x * y, y * y], -1)


def ground(at):
    return bends(np.atleast_2d(np.asarray(at, float))) @ D["fit"] - float(D["lift"])


bpy.ops.wm.open_mainfile(filepath=str(A / "people.blend"))
S = bpy.context.scene


def link(ob, hide=False):
    S.collection.objects.link(ob)
    ob.hide_render = hide
    return ob


def mesh(name, v, faces, mat=None, uv=None, colour=None, smooth=False):
    m = bpy.data.meshes.new(name)
    v = np.asarray(v, np.float32)
    f = np.asarray(faces, np.int32)
    k = f.shape[1]
    m.vertices.add(len(v))
    m.vertices.foreach_set("co", v.ravel())
    m.loops.add(f.size)
    m.loops.foreach_set("vertex_index", f.ravel())
    m.polygons.add(len(f))
    m.polygons.foreach_set("loop_start", np.arange(0, f.size, k, dtype=np.int32))
    if uv is not None:
        l = m.uv_layers.new(name="UVMap")
        l.data.foreach_set("uv", np.asarray(uv, np.float32).ravel())
    if colour is not None:
        c = m.color_attributes.new("col", "FLOAT_COLOR", "POINT")
        c.data.foreach_set(
            "color", np.column_stack([colour, np.ones(len(colour))]).astype(np.float32).ravel()
        )
    m.update()
    m.validate()
    if smooth:
        m.shade_smooth()
    if mat:
        m.materials.append(mat)
    return link(bpy.data.objects.new(name, m))


class Mat:
    def __init__(s, name):
        s.m = bpy.data.materials.new(name)
        s.m.use_nodes = True
        s.t = s.m.node_tree
        s.n = s.t.nodes
        s.b = next(x for x in s.n if x.type == "BSDF_PRINCIPLED")

    def node(s, kind, **k):
        x = s.n.new(kind)
        for a, b in k.items():
            setattr(x, a, b)
        return x

    def link(s, a, b):
        s.t.links.new(a, b)

    def set(s, **k):
        for a, b in k.items():
            s.b.inputs[a.replace("_", " ")].default_value = b
        return s


def lin(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def plain(name, rgb, rough=0.5, metal=0.0, coat=0.0, glow=0.0):
    m = Mat(name).set(
        Base_Color=(*lin(np.array(rgb) / 255), 1), Roughness=rough, Metallic=metal, Coat_Weight=coat
    )
    if glow:
        m.set(Emission_Color=(*lin(np.array(rgb) / 255), 1), Emission_Strength=glow)
    return m.m


def tex(M, file, scale, data=False):
    t = M.node("ShaderNodeTexImage")
    t.image = bpy.data.images.load(os.path.abspath(A / "ph" / file), check_existing=True)
    if data:
        t.image.colorspace_settings.name = "Non-Color"
    c = M.node("ShaderNodeTexCoord")
    p = M.node("ShaderNodeMapping")
    p.inputs["Scale"].default_value = (scale,) * 3
    M.link(c.outputs["Object"], p.inputs["Vector"])
    M.link(p.outputs["Vector"], t.inputs["Vector"])
    return t


def math_(M, op, a, b):
    x = M.node("ShaderNodeMath", operation=op)
    for i, v in enumerate((a, b)):
        if isinstance(v, (int, float)):
            x.inputs[i].default_value = v
        else:
            M.link(v, x.inputs[i])
    return x.outputs[0]


# ---- buildings with their photos
def city():
    F = json.load(open(A / f"city-{o.area}.json"))
    group = {}
    for f in F:
        if f["kind"] in ("GroundSurface",):
            continue
        image = f["image"] if f["uv"][0] else None
        rings = [[Vector(p) for p in r] for r in f["rings"] if len(r) > 2]
        if not rings:
            continue
        tri = tessellate_polygon(rings)
        flat = [p for r in f["rings"] if len(r) > 2 for p in r]
        uv = [q for r in f["uv"] if r and len(r) > 2 for q in r] if image else [[0, 0]] * len(flat)
        if len(uv) != len(flat):
            image = None
            uv = [[0, 0]] * len(flat)
        g = group.setdefault(image, ([], [], []))
        n = len(g[0])
        g[0].extend(flat)
        g[1].extend([[a + n for a in t] for t in tri])
        g[2].extend(uv[a] for t in tri for a in t)
    for image, (v, t, uv) in group.items():
        if not t:
            continue
        M = Mat("facade").set(Roughness=0.42, Specular_IOR_Level=0.45)
        M.set(Base_Color=(0.32, 0.32, 0.33, 1))
        if image:
            x = M.node("ShaderNodeTexImage", interpolation="Cubic")
            x.image = bpy.data.images.load(
                os.path.abspath(A / "facades" / image.replace("/", "_")), check_existing=True
            )
            # The photos' own shadows a little lifted; glass (dark, bluish) shinier.
            g = M.node("ShaderNodeGamma")
            g.inputs[1].default_value = 0.86
            M.link(x.outputs[0], g.inputs[0])
            dt = tex(M, "concrete_pavement_Diffuse.jpg", 0.3)
            dt.projection = "BOX"
            dt.projection_blend = 0.1
            dw = M.node("ShaderNodeRGBToBW")
            M.link(dt.outputs[0], dw.inputs[0])
            sc = M.node("ShaderNodeVectorMath", operation="SCALE")
            M.link(g.outputs[0], sc.inputs[0])
            M.link(
                math_(M, "ADD", math_(M, "MULTIPLY", dw.outputs[0], 1.6), 0.55), sc.inputs["Scale"]
            )
            M.link(sc.outputs[0], M.b.inputs["Base Color"])
            bw = M.node("ShaderNodeRGBToBW")
            M.link(x.outputs[0], bw.inputs[0])
            M.link(
                math_(M, "ADD", math_(M, "MULTIPLY", bw.outputs[0], 0.9), 0.16),
                M.b.inputs["Roughness"],
            )
        n_ = tex(M, "concrete_pavement_nor_gl.jpg", 0.3, True)
        n_.projection = "BOX"
        n_.projection_blend = 0.1
        q = M.node("ShaderNodeNormalMap")
        q.inputs[0].default_value = 0.5
        M.link(n_.outputs[0], q.inputs[1])
        M.link(q.outputs[0], M.b.inputs["Normal"])
        v = np.array(v) - [0, 0, SHIFT]
        mesh("city", v, t, M.m, uv)


# ---- the street
def street():
    c = D["colour"].copy()
    n = c.shape
    hole = c.sum(-1) < 30
    c[hole] = np.median(c[~hole], 0)
    from PIL import Image, ImageFilter

    im = Image.fromarray(np.clip(c.transpose(1, 0, 2)[::-1], 0, 255).astype("u1"))
    # People and cars of the survey's day left as dark specks go; the paint stays.
    med = im.filter(ImageFilter.MedianFilter(7))
    a, b = np.asarray(im, float), np.asarray(med, float)
    spot = np.clip((b.mean(-1) - a.mean(-1) - 14) / 14, 0, 1)[..., None]
    sat = np.clip((np.ptp(a, axis=-1) - np.ptp(b, axis=-1) - 14) / 14, 0, 1)[..., None]
    k = np.maximum(spot, sat)
    a = a * (1 - k) + b * k
    big = Image.fromarray(a.astype("u1")).resize((n[0] * 3, n[1] * 3), Image.BICUBIC)
    path = os.path.abspath(A / f"ground-{o.area}.png")
    big.save(path)
    low = D["low"]
    size = np.array(n[:2]) * float(D["fine"])
    R = 130
    g = np.arange(-R, R + 0.1, 1.0)
    X, Y = np.meshgrid(g + mid[0], g + mid[1], indexing="ij")
    at = np.column_stack([X.ravel(), Y.ravel()])
    z = ground(at)
    m = len(g)
    i = np.arange(m * m).reshape(m, m)
    f = np.stack([i[:-1, :-1], i[1:, :-1], i[1:, 1:], i[:-1, 1:]], -1).reshape(-1, 4)
    uv = ((at - low) / size)[f.ravel()]
    M = Mat("street")
    t = M.node("ShaderNodeTexImage", interpolation="Cubic", extension="EXTEND")
    t.image = bpy.data.images.load(path)
    gain = M.node("ShaderNodeGamma")
    gain.inputs[1].default_value = 1.25
    M.link(t.outputs[0], gain.inputs[0])
    fine = (
        "rectangular_concrete_tiles"
        if False
        else dict(shibuya="concrete_pavement", shinjuku="concrete_pavement")[o.area]
    )
    d = tex(M, fine + "_Diffuse.jpg", 0.42)
    bw = M.node("ShaderNodeRGBToBW")
    M.link(d.outputs[0], bw.inputs[0])
    a_ = tex(M, "asphalt_02_Diffuse.jpg", 0.7)
    bw2 = M.node("ShaderNodeRGBToBW")
    M.link(a_.outputs[0], bw2.inputs[0])

    def mean(name):
        x = lin(
            np.asarray(Image.open(A / "ph" / name).convert("RGB").resize((64, 64)), float) / 255
        )
        return float((x @ [0.2126, 0.7152, 0.0722]).mean())

    one = math_(M, "DIVIDE", bw.outputs[0], mean(fine + "_Diffuse.jpg"))
    two = math_(M, "DIVIDE", bw2.outputs[0], mean("asphalt_02_Diffuse.jpg"))
    detail = math_(M, "POWER", math_(M, "MULTIPLY", one, math_(M, "POWER", two, 0.5)), 0.8)
    x = M.node("ShaderNodeVectorMath", operation="SCALE")
    M.link(gain.outputs[0], x.inputs[0])
    M.link(detail, x.inputs["Scale"])
    if o.area == "shinjuku":
        co2 = M.node("ShaderNodeTexCoord")
        mp = M.node("ShaderNodeMapping")
        mp.inputs["Rotation"].default_value = (0, 0, 0.12)
        M.link(co2.outputs["Object"], mp.inputs[0])
        br = M.node("ShaderNodeTexBrick")
        br.inputs["Scale"].default_value = 1.0
        br.inputs["Brick Width"].default_value = 0.6
        br.inputs["Row Height"].default_value = 0.3
        br.inputs["Mortar Size"].default_value = 0.006
        br.inputs["Color1"].default_value = (1.25, 1.2, 1.12, 1)
        br.inputs["Color2"].default_value = (0.85, 0.84, 0.82, 1)
        br.inputs["Mortar"].default_value = (0.35, 0.35, 0.35, 1)
        M.link(mp.outputs[0], br.inputs["Vector"])
        mu = M.node("ShaderNodeVectorMath", operation="MULTIPLY")
        M.link(x.outputs[0], mu.inputs[0])
        M.link(br.outputs[0], mu.inputs[1])
        up_ = M.node("ShaderNodeVectorMath", operation="SCALE")
        up_.inputs["Scale"].default_value = 1.5
        M.link(mu.outputs[0], up_.inputs[0])
        x = up_
    M.link(x.outputs[0], M.b.inputs["Base Color"])
    r = tex(M, fine + "_Rough.jpg", 0.42, True)
    wet = M.node("ShaderNodeTexNoise")
    wet.inputs["Scale"].default_value = 0.35
    co = M.node("ShaderNodeTexCoord")
    M.link(co.outputs["Object"], wet.inputs["Vector"])
    # Damp from a shower here and there.
    damp = M.node("ShaderNodeMapRange")
    damp.inputs["From Min"].default_value = 0.42
    damp.inputs["From Max"].default_value = 0.62
    damp.inputs["To Min"].default_value = 0.38
    damp.inputs["To Max"].default_value = 1
    M.link(wet.outputs[0], damp.inputs[0])
    M.link(math_(M, "MULTIPLY", r.outputs[0], damp.outputs[0]), M.b.inputs["Roughness"])
    nm = tex(M, fine + "_nor_gl.jpg", 0.42, True)
    q = M.node("ShaderNodeNormalMap")
    q.inputs[0].default_value = 0.8
    M.link(nm.outputs[0], q.inputs[1])
    M.link(q.outputs[0], M.b.inputs["Normal"])
    mesh("street", np.column_stack([at, z]), f, M.m, uv, smooth=True)


# ---- leaves, trunks, people standing there, shelters
rng = np.random.default_rng(7)


def leaves(p, c):
    n = 26
    k = len(p) * n
    base = np.repeat(p, n, 0) + rng.normal(size=(k, 3)) * [0.26, 0.26, 0.2]
    a = rng.normal(size=(k, 3))
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    b = np.cross(a, rng.normal(size=(k, 3)))
    b /= np.linalg.norm(b, axis=1, keepdims=True)
    w = np.cross(a, b)
    s = rng.uniform(0.04, 0.07, (k, 1))
    v = np.stack(
        [
            base - a * s,
            base + b * s * 0.45 + w * s * 0.15,
            base + a * s,
            base - b * s * 0.45 + w * s * 0.15,
        ],
        1,
    ).reshape(-1, 3)
    tone = np.repeat(np.repeat(c, n, 0) * rng.uniform(0.6, 1.5, (k, 1)), 4, 0)
    M = Mat("leaves").set(Roughness=0.45)
    at = M.node("ShaderNodeVertexColor", layer_name="col")
    M.link(at.outputs[0], M.b.inputs["Base Color"])
    M.set(Transmission_Weight=0.0)
    tr = M.node("ShaderNodeBsdfTranslucent")
    M.link(at.outputs[0], tr.inputs[0])
    mix = M.node("ShaderNodeMixShader")
    mix.inputs[0].default_value = 0.35
    out = next(x for x in M.n if x.type == "OUTPUT_MATERIAL")
    M.link(M.b.outputs[0], mix.inputs[1])
    M.link(tr.outputs[0], mix.inputs[2])
    M.link(mix.outputs[0], out.inputs[0])
    mesh("leaves", v, np.arange(4 * k).reshape(-1, 4), M.m, colour=tone)


def standing():
    p, c, h = D["xyz"].astype(float), D["rgb"].astype(float), D["over"]
    from scipy import ndimage as N
    from scipy.spatial import cKDTree as K

    c = lin(c / 255)
    near = np.hypot(*(p[:, :2] - mid).T) < 62
    p, c, h = p[near], c[near], h[near]
    # Trunks, round and barked, up into the crowns.
    t = D["trunks"].reshape(-1, 3, 3)
    q = t.mean(1)
    tree = K(q[:, :2])
    seen = np.zeros(len(q), bool)
    spots = []
    for i in range(len(q)):
        if seen[i]:
            continue
        j = tree.query_ball_point(q[i, :2], 0.42)
        seen[j] = True
        v = t[j].reshape(-1, 3)
        spots.append((*v[:, :2].mean(0), v[:, 2].min(), v[:, 2].max()))
    spots = np.array(spots)
    spots = spots[np.hypot(*(spots[:, :2] - mid).T) < 62]
    M = Mat("bark").set(Roughness=0.9)
    d = tex(M, "bark_brown_02_Diffuse.jpg", 0.8)
    d.projection = "BOX"
    M.link(d.outputs[0], M.b.inputs["Base Color"])
    nm = tex(M, "bark_brown_02_nor_gl.jpg", 0.8, True)
    nm.projection = "BOX"
    qn = M.node("ShaderNodeNormalMap")
    M.link(nm.outputs[0], qn.inputs[1])
    M.link(qn.outputs[0], M.b.inputs["Normal"])
    V = []
    Fa = []

    def limb(a, b, ra, rb, bend=0.0, rings=7, sides=12):
        a, b = np.array(a, float), np.array(b, float)
        ax = (b - a) / np.linalg.norm(b - a)
        e = np.cross(ax, [1, 0, 0.2])
        e /= np.linalg.norm(e)
        g = np.cross(ax, e)
        n0 = sum(map(len, V))
        off = rng.normal(size=2) * bend
        for r in range(rings):
            u = r / (rings - 1)
            m = a + (b - a) * u + (e * off[0] + g * off[1]) * math.sin(math.pi * u)
            rad = ra * (1 - u) + rb * u + (0.35 * ra * max(0, 1 - u * 8) if ra > 0.09 else 0)
            w = np.arange(sides) / sides * 2 * math.pi
            V.append(
                m
                + rad
                * (np.cos(w)[:, None] * e + np.sin(w)[:, None] * g)
                * (1 + 0.08 * rng.normal(size=(sides, 1)))
            )
        for r in range(rings - 1):
            for s in range(sides):
                i = n0 + r * sides
                Fa.append((i + s, i + (s + 1) % sides, i + sides + (s + 1) % sides, i + sides + s))

    for x, y, z0, z1 in spots:
        z0 = ground([x, y])[0] - 0.1
        top = max(z1, z0 + 3.5)
        limb((x, y, z0), (x, y, top), 0.16, 0.11, 0.12)
        for _ in range(6):
            w = rng.uniform(0, 6.28)
            l = rng.uniform(1.2, 2.6)
            s = np.array([x, y, top - rng.uniform(0, 0.9)])
            limb(
                s,
                s + [l * math.cos(w), l * math.sin(w), rng.uniform(0.8, 2.2)],
                0.055,
                0.015,
                0.25,
                5,
                7,
            )
    if V:
        mesh("trunks", np.concatenate(V), Fa, M.m, smooth=True)
    green = (c[:, 1] > c[:, 0] * 1.04) & (c[:, 1] > c[:, 2] * 1.12)
    crown = np.zeros(len(p), bool)
    if len(spots):
        dist, _ = K(spots[:, :2]).query(p[:, :2])
        crown = (dist < 4.2) & (h > 3.2) & (h < 14)
    # Not what lies in a wall's plane.
    bush = green & (h < 2.6)
    leaf = (crown & (green | (np.ptp(c, axis=1) < 0.25))) | bush | (green & (h > 2.6))
    kd = K(p[leaf])
    many = np.array([len(v) for v in kd.query_ball_point(p[leaf], 0.9)])
    low = h[leaf] < 2.9
    ok = (many > (6)) & ~(
        low & (np.hypot(*(p[leaf][:, None, :2] - way[None, ::20]).transpose(2, 0, 1)).min(1) < 6)
    )
    idx = np.flatnonzero(leaf)
    leaf = np.zeros(len(p), bool)
    leaf[idx[ok]] = True
    # Trees whose crown the survey hardly caught get a small one.
    extra = []
    for x, y, z0, z1 in spots:
        if np.hypot(*(p[leaf][:, :2] - [x, y]).T).__lt__(2.5).sum() < 140:
            v = rng.normal(size=(420, 3))
            v /= np.linalg.norm(v, axis=1, keepdims=True)
            extra.append(
                np.array([x, y, max(z1, ground([x, y])[0] + 3.5) + 1.1])
                + v * rng.uniform(0.55, 1, (420, 1)) * [1.9, 1.9, 1.35]
            )
    if extra:
        e_ = np.vstack(extra)
        leaves(
            e_, np.tile([[0.05, 0.10, 0.028]], (len(e_), 1)) * rng.uniform(0.7, 1.3, (len(e_), 1))
        )
    tone = c[leaf] * [0.75, 1.0, 0.55] + [0.012, 0.028, 0.004]
    leaves(p[leaf], tone)
    print("leaves", leaf.sum(), "trunks", len(spots), flush=True)
    rest = ~leaf & (h > 0.35) & (h < 2.3)
    lo = p.min(0)[:2]
    i = ((p[:, :2] - lo) / 0.25).astype(int)
    g = np.zeros(i.max(0) + 1, int)
    np.add.at(g, tuple(i[rest].T), 1)
    lab, n = N.label(g > 0, np.ones((3, 3)))
    L = lab[tuple(i.T)]
    L[~rest] = 0
    count = np.bincount(L[L > 0], minlength=n + 1)
    centres = []
    for k in np.flatnonzero(count >= 4):
        if k == 0:
            continue
        m = L == k
        q = p[m]
        s = np.ptp(q[:, :2], axis=0).max()
        t = np.percentile(h[m], 95)
        if 0.9 < t < 2.0 and s < 1.3:
            centres.append((*np.median(q[:, :2], 0), t))
    shelter(p, h, c, leaf)
    # What the run's LiDAR meets where nothing is drawn yet: more people, or shrubs.
    q, of = D["piled"].astype(float), D["of"]
    h2 = q[:, 2] - ground(q[:, :2])
    P = np.array([f["people"] for f in FR])
    m = (h2 > 0.3) & (h2 < 2.1) & (np.hypot(*(q[:, :2] - mid).T) < 40)
    q, of, h2 = q[m], of[m], h2[m]
    clear = np.ones(len(q), bool)
    for i in range(P.shape[1]):
        clear &= np.hypot(*(q[:, :2] - P[of, i]).T) > 0.75
    if len(spots):
        clear &= K(spots[:, :2]).query(q[:, :2])[0] > 0.6
    if centres:
        clear &= K(np.array(centres)[:, :2]).query(q[:, :2])[0] > 0.8
    clear &= K(p[leaf]).query(q)[0] > 0.5 if leaf.any() else True
    clear &= ~near_walls(q)
    q, h2 = q[clear], h2[clear]
    i = ((q[:, :2] - lo) / 0.2).astype(int)
    g = np.zeros(i.max(0) + 1, int)
    np.add.at(g, tuple(i.T), 1)
    lab, n = N.label(g > 1, np.ones((3, 3)))
    L = lab[tuple(i.T)]
    bush = []
    more = 0
    for k in range(1, n + 1):
        s = q[L == k]
        if len(s) < 25:
            continue
        ce = np.median(s[:, :2], 0)
        top = np.percentile(h2[L == k], 97)
        if np.hypot(*(way - ce).T).min() < 0.7:
            continue
        if top < 1.0:
            continue
        # A crowd: people at arm's length over the cluster.
        cells = np.unique(np.round(s[:, :2] / 0.2), axis=0) * 0.2
        rng.shuffle(cells)
        taken = []
        for w in cells:
            if (
                len(taken) < 3
                and all(
                    np.hypot(*(w - v)) > 1.7 for v in taken + [np.array(v[:2]) for v in centres]
                )
                and np.hypot(*(way - w).T).min() > 1.2
            ):
                taken.append(w)
        centres.extend((*w, 1.62) for w in taken)
        more += len(taken)
    print("from the scans", more, "people", flush=True)
    return centres


def near_walls(q):
    from scipy.spatial import cKDTree as K

    t = np.fromfile(f"target/near/{o.area}/buildings.bin", "<f4").reshape(-1, 3, 3).astype(float)
    e = np.linalg.norm(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]), axis=1) / 2
    t = t[(e > 1.0) & (np.hypot(*(t.mean(1)[:, :2] - mid).T) < 90)]
    nr = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    nr /= np.linalg.norm(nr, axis=1, keepdims=True)
    up = abs(nr[:, 2]) < 0.3
    t, nr = t[up], nr[up]
    out = np.zeros(len(q), bool)
    for a, n_ in zip(t, nr):
        d = (q - a[0]) @ n_
        near = abs(d) < 0.35
        if near.any():
            lo, hi = a.min(0) - 0.4, a.max(0) + 0.4
            out |= near & ((q > lo) & (q < hi)).all(1)
    return out


def shelter(p, h, c, leaf):
    """Flat roofs over the street (bus stops) as plates on posts."""
    from scipy import ndimage as N

    m = ~leaf & (h > 2.2) & (h < 4.2)
    q = p[m]
    if len(q) < 50:
        return
    lo = q.min(0)[:2]
    i = ((q[:, :2] - lo) / 0.5).astype(int)
    g = np.zeros(i.max(0) + 1, int)
    np.add.at(g, tuple(i.T), 1)
    lab, n = N.label(g > 0)
    L = lab[tuple(i.T)]
    glass = plain("roof", (172, 176, 180), 0.35)
    post = plain("post", (120, 124, 128), 0.35, 0.8)
    for k in range(1, n + 1):
        s = q[L == k]
        if not 120 < len(s) < 2500:
            continue
        xy = s[:, :2]
        z = np.median(s[:, 2])
        ce = xy.mean(0)
        u = np.linalg.svd(xy - ce, full_matrices=False)[2]
        r = (xy - ce) @ u.T
        a, b = np.percentile(r, 1, 0), np.percentile(r, 99, 0)
        if (
            (b - a).max() > 14
            or (b - a).min() < 1.2
            or np.std(s[:, 2]) > 0.4
            or np.hypot(*(way - ce).T).min() < 2
        ):
            continue
        co = [
            ce + np.array(w) @ u for w in ((a[0], a[1]), (b[0], a[1]), (b[0], b[1]), (a[0], b[1]))
        ]
        v = [(*w, z - 0.14) for w in co] + [(*w, z) for w in co]
        mesh(
            "shelter",
            v,
            [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)],
            glass,
        )
        for f in np.linspace(0.08, 0.92, 4):
            w = ce + np.array([a[0] + (b[0] - a[0]) * f, (a[1] + b[1]) / 2]) @ u
            g0 = ground(w)[0]
            bpy.ops.mesh.primitive_cylinder_add(
                radius=0.06, depth=z - g0, location=(*w, (z + g0) / 2)
            )
            bpy.context.object.data.materials.append(post)
        print("shelter", ce.round(1), (b - a).round(1), flush=True)


# ---- people
PEOPLE = sorted(
    (c for c in bpy.data.collections if c.name.startswith("person_")), key=lambda c: c.name
)


def rig_of(c):
    return next(x for x in c.objects if x.type == "ARMATURE")


def freeze(c, phase, walk, look):
    r = rig_of(c)
    z = gait.pose(r, phase, walk, look=look)
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    out = []
    for x in c.objects:
        if x.type != "MESH":
            continue
        m = bpy.data.meshes.new_from_object(x.evaluated_get(dg))
        m.transform(Matrix.Translation((0, 0, z)) @ r.matrix_world.inverted() @ x.matrix_world)
        out.append(m)
    import bmesh

    bm = bmesh.new()
    one = bpy.data.meshes.new("body")
    slot = 0
    for m in out:
        for p in m.polygons:
            p.material_index += slot
        if m.uv_layers:
            m.uv_layers.active.name = "UVMap"
        bm.from_mesh(m)
        for q in m.materials:
            one.materials.append(q)
        slot += len(m.materials)
    bm.to_mesh(one)
    bm.free()
    return one


def copy_person(c):
    r = rig_of(c)
    n = r.copy()
    link(n)
    parts = []
    for x in c.objects:
        if x.type != "MESH":
            continue
        y = x.copy()
        link(y)
        y.parent = n
        parts.append(y)
        for m in y.modifiers:
            if m.type == "ARMATURE":
                m.object = n
    return n, parts


def eye_at(k):
    """The camera, behind and coming down."""
    s = k / FPS
    e = ease(s / 2.6)
    side = SIDE[k]
    w = WAY[2][k] + math.pi + side
    cz = ground([WAY[0][k], WAY[1][k]])[0]
    b0, u0 = (22, 26) if o.area == "shibuya" else (7.0, 4.0)
    back = b0 ** (1 - e) * 4.0**e
    up = u0 ** (1 - e) * 2.45**e
    return Vector((WAY[0][k] + back * math.cos(w), WAY[1][k] + back * math.sin(w), cz + up)), cz, e


def choose_sides():
    """How far round the robot the camera swings: past walls, trunks and people."""
    v = []
    f = []
    for ob in S.objects:
        if ob.type == "MESH" and (ob.name.startswith("city") or ob.name.startswith("trunks")):
            n = len(ob.data.vertices)
            a = np.empty(n * 3, np.float32)
            ob.data.vertices.foreach_get("co", a)
            q = a.reshape(-1, 3)
            near = np.hypot(*(q[:, :2] - mid).T) < 120
            base = sum(len(x) for x in v)
            v.append(q)
            f.extend(
                [
                    [i + base for i in p.vertices]
                    for p in ob.data.polygons
                    if near[list(p.vertices)].any()
                ]
            )
    tree = BVHTree.FromPolygons(np.concatenate(v).tolist(), f)
    P = np.array([q["people"] for q in FR])
    C = np.linspace(-1.0, 1.0, 41)
    K_ = np.arange(0, len(FR), 5)
    cost = np.zeros((len(K_), len(C)))
    for i, k in enumerate(K_):
        x, y, yaw = WAY[0][k], WAY[1][k], WAY[2][k]
        z = ground([x, y])[0]
        want = 0.38 * math.sin(2 * math.pi * k / FPS / 13 + 0.4)
        for j, c in enumerate(C):
            w = yaw + math.pi + c
            u = np.array([math.cos(w), math.sin(w)])
            n = np.array([-u[1], u[0]])
            cost[i, j] = 0.6 * (c - want) ** 2
            for off in (-0.45, 0, 0.45):
                a = Vector((x, y, z + 0.7))
                b = Vector((x + 4.6 * u[0] + off * n[0], y + 4.6 * u[1] + off * n[1], z + 2.6))
                h = tree.ray_cast(a, (b - a).normalized(), (b - a).length)
                if h[0] is not None:
                    cost[i, j] += 4
            for kk in range(max(k - 4, 0), min(k + 5, len(FR)), 4):
                r = P[kk] - [x, y]
                al = r @ u
                ac = abs(r @ n)
                m = (al > 0.35) & (al < 5.2) & (ac < 0.75)
                cost[i, j] += 0.5 * m.sum()
    best = cost[0].copy()
    back = []
    step = 18 * (C[:, None] - C[None]) ** 2
    for i in range(1, len(K_)):
        t = best[None] + step
        back.append(t.argmin(1))
        best = t.min(1) + cost[i]
    j = int(best.argmin())
    path = [j]
    for b in back[::-1]:
        j = int(b[j])
        path.append(j)
    side = np.interp(np.arange(len(FR)), K_, C[path[::-1]])
    SIDE.extend(smooth(side, 12))
    print("swing", np.round(side[::30], 2), "cost", round(float(best.min()), 2), flush=True)


def in_sight(x, y):
    """Whether someone standing there would hide the robot, or meet the camera."""
    for k in range(45, len(FR), 6):
        c = np.array(eye_at(k)[0][:2])
        d = way[k] - c
        u = np.clip(((np.array([x, y]) - c) @ d) / (d @ d), -0.3, 1)
        if np.hypot(*(c + u * d - [x, y])) < 0.75:
            return True
    return False


def crowd(centres):
    WAY.extend(camera_way())
    choose_sides()
    # The same clothes in other colours.
    for c in PEOPLE:
        for x in c.objects:
            if x.type != "MESH" or not ("suit" in x.name):
                continue
            for m in x.data.materials:
                nt = m.node_tree
                b = next((n for n in nt.nodes if n.type == "BSDF_PRINCIPLED"), None) or next(
                    (
                        n
                        for n in nt.nodes
                        if "Base Color" in n.inputs
                        or "diffuse" in n.name.lower()
                        and n.type == "GROUP"
                    ),
                    None,
                )
                sock = next(
                    (
                        l.to_socket
                        for l in nt.links
                        if l.to_socket.name in ("Base Color", "Color")
                        and l.to_node.type in ("BSDF_PRINCIPLED", "BSDF_DIFFUSE")
                    ),
                    None,
                )
                if sock is None:
                    print("no colour in", m.name)
                    continue
                src = sock.links[0].from_socket
                hs = nt.nodes.new("ShaderNodeHueSaturation")
                oi = nt.nodes.new("ShaderNodeObjectInfo")
                wn = nt.nodes.new("ShaderNodeTexWhiteNoise")
                wn.noise_dimensions = "1D"
                nt.links.new(oi.outputs["Random"], wn.inputs["W"])
                se = nt.nodes.new("ShaderNodeSeparateColor")
                nt.links.new(wn.outputs["Color"], se.inputs[0])
                for i, (lo, hi, to) in enumerate(
                    ((0.32, 0.68, "Hue"), (0.25, 0.95, "Saturation"), (0.55, 1.7, "Value"))
                ):
                    mr = nt.nodes.new("ShaderNodeMapRange")
                    mr.inputs["To Min"].default_value = lo
                    mr.inputs["To Max"].default_value = hi
                    nt.links.new(se.outputs[i], mr.inputs[0])
                    nt.links.new(mr.outputs[0], hs.inputs[to])
                nt.links.new(src, hs.inputs["Color"])
                nt.links.new(hs.outputs[0], sock)
    for c in PEOPLE:
        for x in c.objects:
            for m in list(x.modifiers):
                if m.type == "SUBSURF":
                    m.levels = m.render_levels = 0
    still = [freeze(c, rng.random(), 0.0, rng.normal() * 0.3) for c in PEOPLE]
    stride = [[freeze(c, u / 10, 1.0, 0.0) for u in range(10)] for c in PEOPLE]
    P = np.array([f["people"] for f in FR])
    n = 0
    for x, y, t in centres:
        if np.hypot(*(way - [x, y]).T).min() < 1.0 or in_sight(x, y):
            continue
        if o.area == "shinjuku" and rng.random() < 0.45:
            continue
        i = rng.integers(len(PEOPLE))
        size = float(np.clip(t / 1.62, 0.95, 1.06))
        turn = rng.uniform(0, 6.28)
        far = np.hypot(*(way - [x, y]).T).min() > 13 and o.area == "shibuya"
        ob = link(bpy.data.objects.new("stander", still[i]))
        m = (
            Matrix.Translation((x, y, ground([x, y])[0]))
            @ Matrix.Rotation(turn, 4, "Z")
            @ Matrix.Scale(size, 4)
        )
        n += 1
        ob.matrix_world = m
        if far:
            ob.hide_render = False
            STROLL.append(
                (ob, stride[i], np.array([x, y]), turn, size, rng.uniform(1.0, 1.4), rng.random())
            )
        else:
            STANDING.append((ob, np.array([x, y])))
    print("of", len(centres), "standing", n, flush=True)
    walkers = []
    for i in range(P.shape[1]):
        if np.hypot(*(P[:, i] - way).T).min() > 38:
            continue
        q = P[:, i]
        e = np.stack(
            [np.convolve(np.pad(q[:, k], 8, "edge"), np.ones(17) / 17, "valid") for k in (0, 1)], -1
        )
        v = np.gradient(e, 1 / 20, axis=0)
        sp = np.hypot(*v.T)
        walk = np.clip((sp - 0.1) / 0.4, 0, 1)
        walk = np.convolve(np.pad(walk, 6, "edge"), np.ones(13) / 13, "valid")
        yaw = np.unwrap(np.arctan2(v[:, 1], v[:, 0]))
        # Those who stand keep the way they last faced.
        good = sp > 0.15
        idx = np.arange(len(sp))
        yaw = (
            np.interp(idx, idx[good], yaw[good])
            if good.any()
            else np.full(len(sp), rng.uniform(0, 6.28))
        )
        yaw = np.convolve(np.pad(yaw, 10, "edge"), np.ones(21) / 21, "valid")
        phase = (
            np.concatenate([[0], np.cumsum(np.hypot(*np.diff(e, axis=0).T))]) / 1.32 + rng.random()
        )
        r, parts = copy_person(PEOPLE[(len(walkers) * 3 + 1) % len(PEOPLE)])
        walkers.append(
            dict(
                rig=r, parts=parts, at=q, yaw=yaw, phase=phase, walk=walk, look=rng.normal() * 0.25
            )
        )
    print("walkers", len(walkers), flush=True)
    for c in PEOPLE:
        for x in c.objects:
            x.hide_render = True
    return walkers


# ---- the robot
def robot():
    root = link(bpy.data.objects.new("robot", None))
    body = plain("body", (236, 238, 238), 0.28, 0, 0.6)
    accent = plain("accent", (243, 170, 24), 0.3, 0, 0.6)
    dark = plain("dark", (22, 23, 26), 0.45)
    rubber = plain("rubber", (17, 17, 18), 0.85)
    metal = plain("metal", (150, 154, 160), 0.28, 1)
    glass = plain("glass", (6, 7, 9), 0.06, 0, 1)
    red = plain("red", (255, 30, 18), 0.3, 0, 0, 5)
    white = plain("white", (255, 240, 214), 0.3, 0, 0, 9)
    teal = plain("teal", (60, 220, 255), 0.3, 0, 0, 3.5)

    def add(ob, mat, bevel=0, seg=4, sub=0):
        ob.data.materials.append(mat)
        if bevel:
            b = ob.modifiers.new("b", "BEVEL")
            b.width = bevel
            b.segments = seg
            b.limit_method = "ANGLE"
        ob.data.shade_smooth()
        ob.parent = root
        return ob

    def box(c, h, mat, bevel=0.01, seg=3, rot=(0, 0, 0)):
        bpy.ops.mesh.primitive_cube_add(size=1, location=c, rotation=rot)
        x = bpy.context.object
        x.scale = [2 * q for q in h]
        bpy.ops.object.transform_apply(location=False, rotation=False)
        return add(x, mat, bevel, seg)

    def cyl(c, r, d, mat, axis="Z", bevel=0.004, v=48, r2=None):
        rot = dict(Z=(0, 0, 0), Y=(math.pi / 2, 0, 0), X=(0, math.pi / 2, 0))[axis]
        (
            bpy.ops.mesh.primitive_cylinder_add(
                radius=r, depth=d, location=c, rotation=rot, vertices=v
            )
            if r2 is None
            else bpy.ops.mesh.primitive_cone_add(
                radius1=r, radius2=r2, depth=d, location=c, rotation=rot, vertices=v
            )
        )
        return add(bpy.context.object, mat, bevel, 2)

    # Hull as a lofted side profile.
    def hull(name, profile, half, mat, bevel):
        n = len(profile)
        v = [(x, s * half, z) for s in (-1, 1) for x, z in profile]
        f = [tuple(range(n))[::-1], tuple(range(n, 2 * n))] + [
            (i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)
        ]
        m = bpy.data.meshes.new(name)
        m.from_pydata(v, [], f)
        m.update()
        x = link(bpy.data.objects.new(name, m))
        import bmesh

        bm = bmesh.new()
        bm.from_mesh(m)
        bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
        bm.to_mesh(m)
        bm.free()
        return add(x, mat, bevel, 6)

    hull(
        "tub",
        [(-0.46, 0.20), (-0.48, 0.36), (0.49, 0.36), (0.47, 0.24), (0.40, 0.18), (-0.40, 0.18)],
        0.265,
        dark,
        0.03,
    )
    hull(
        "shell",
        [
            (-0.475, 0.345),
            (-0.465, 0.50),
            (-0.42, 0.555),
            (0.30, 0.555),
            (0.44, 0.47),
            (0.49, 0.38),
            (0.485, 0.345),
        ],
        0.27,
        body,
        0.045,
    )
    hull("lid", [(-0.40, 0.54), (-0.395, 0.578), (0.255, 0.578), (0.285, 0.54)], 0.215, body, 0.016)
    box((-0.07, 0, 0.5785), (0.26, 0.004, 0.0015), dark, 0)
    box((-0.06, 0, 0.545), (0.352, 0.224, 0.006), dark, 0.002)
    for s in (-1, 1):
        box((0, s * 0.268, 0.385), (0.41, 0.004, 0.018), accent, 0.002)
        box((-0.40, s * 0.262, 0.45), (0.045, 0.012, 0.03), dark, 0.006)
        for x in (-0.32, 0, 0.32):
            y = s * 0.33
            bpy.ops.mesh.primitive_torus_add(
                major_radius=0.098,
                minor_radius=0.034,
                major_segments=64,
                minor_segments=14,
                location=(x, y, 0.13),
                rotation=(math.pi / 2, 0, 0),
            )
            t = add(bpy.context.object, rubber)
            t.scale = (1, 1, 1.25)
            hub = [
                t,
                cyl((x, y, 0.13), 0.078, 0.05, metal, "Y", 0.006),
                cyl((x, y + s * 0.026, 0.13), 0.03, 0.012, accent, "Y", 0.003),
            ]
            for k in range(5):
                w = k / 5 * 2 * math.pi
                hub.append(
                    cyl(
                        (x + 0.052 * math.cos(w), y + s * 0.024, 0.13 + 0.052 * math.sin(w)),
                        0.013,
                        0.008,
                        dark,
                        "Y",
                        0.001,
                        16,
                    )
                )
            for k in range(26):
                w = k / 26 * 2 * math.pi
                hub.append(
                    box(
                        (x + 0.1315 * math.cos(w), y, 0.13 + 0.1315 * math.sin(w)),
                        (0.0035, 0.032, 0.008),
                        rubber,
                        0.001,
                        1,
                        (0, math.pi / 2 - w, 0),
                    )
                )
            WHEELS.append((hub, (x, y, 0.13)))
            box((x, s * 0.285, 0.17), (0.02, 0.03, 0.018), metal, 0.004)
        box((0.468, s * 0.17, 0.405), (0.02, 0.045, 0.014), white, 0.006, 3, (0, 0.5, 0))
        box((-0.474, s * 0.185, 0.44), (0.006, 0.05, 0.012), red, 0.004)
        cyl((-0.30, s * 0.16, 0.60), 0.032, 0.03, dark, "Z", 0.008)
        cyl((-0.30, s * 0.16, 0.62), 0.026, 0.02, body, "Z", 0.008)
    box((-0.47, 0, 0.44), (0.006, 0.10, 0.004), red, 0.002)
    box((-0.473, 0, 0.40), (0.004, 0.055, 0.03), dark, 0.004)
    hull(
        "visor", [(0.31, 0.535), (0.43, 0.468), (0.445, 0.478), (0.325, 0.552)], 0.17, glass, 0.006
    )
    for y in (-0.09, 0, 0.09):
        cyl((0.487, y, 0.40), 0.014, 0.012, glass, "X", 0.003, 24)
    cyl((0.12, 0, 0.75), 0.02, 0.35, metal, "Z", 0.002)
    cyl((0.12, 0, 0.585), 0.045, 0.02, dark, "Z", 0.004)
    # The LiDAR: base, glass with its ring, cap.
    cyl((0.12, 0, 0.932), 0.052, 0.016, metal, "Z", 0.003)
    cyl((0.12, 0, 0.955), 0.0515, 0.03, dark, "Z", 0.002)
    cyl((0.12, 0, 0.988), 0.050, 0.036, glass, "Z", 0.002)
    cyl((0.12, 0, 1.013), 0.0515, 0.016, dark, "Z", 0.006)
    cyl((0.12, 0, 0.969), 0.0522, 0.0025, teal, "Z", 0)
    cyl((-0.42, -0.2, 1.02), 0.004, 1.0, metal, "Z", 0, 12)
    v = []
    for i in range(13):
        u = i / 12
        v += [
            (-0.42 - 0.24 * u, -0.2 + 0.018 * math.sin(u * 7) * u, 1.50 - 0.06 * u * 0),
            (-0.42 - 0.24 * u, -0.2 + 0.018 * math.sin(u * 7 + 0.5) * u, 1.36),
        ]
    f = mesh(
        "flag",
        v,
        [(2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1) for i in range(12)],
        plain("flagc", (240, 92, 24), 0.8),
        smooth=True,
    )
    f.parent = root
    root["x"] = 1
    return root


WHEELS = []
STROLL = []
STANDING = []
FORM = {}
WAY = []
SIDE = []
DRAWN = []


# ---- light
def light():
    w = bpy.data.worlds.new("sky")
    S.world = w
    w.use_nodes = True
    t = w.node_tree
    bg = next(n for n in t.nodes if n.type == "BACKGROUND")
    e = t.nodes.new("ShaderNodeTexEnvironment")
    e.image = bpy.data.images.load(os.path.abspath(A / "ph" / (LOOK["sky"] + ".hdr")))
    c = t.nodes.new("ShaderNodeTexCoord")
    m = t.nodes.new("ShaderNodeMapping")
    m.inputs["Rotation"].default_value = (0, 0, LOOK["turn"])
    t.links.new(c.outputs["Generated"], m.inputs[0])
    t.links.new(m.outputs[0], e.inputs[0])
    t.links.new(e.outputs[0], bg.inputs[0])
    bg.inputs[1].default_value = LOOK["sky_gain"]


# ---- LiDAR as glowing dots
def glow(name, rgb, strength, hold):
    M = Mat(name)
    out = next(x for x in M.n if x.type == "OUTPUT_MATERIAL")
    e = M.node("ShaderNodeEmission")
    e.inputs[1].default_value = strength
    if rgb is None:
        a = M.node("ShaderNodeAttribute", attribute_name="col")
        M.link(a.outputs[0], e.inputs[0])
    else:
        e.inputs[0].default_value = (*rgb, 1)
    tr = M.node("ShaderNodeBsdfTransparent")
    mx = M.node("ShaderNodeMixShader")
    mx.inputs[0].default_value = hold
    M.link(tr.outputs[0], mx.inputs[1])
    M.link(e.outputs[0], mx.inputs[2])
    M.link(mx.outputs[0], out.inputs[0])
    M.m.cycles.emission_sampling = "NONE"
    return M.m


def dots(name, mat):
    c = bpy.data.pointclouds.new(name)
    c.materials.append(mat)
    x = link(bpy.data.objects.new(name, c))
    for a in ("visible_shadow", "visible_diffuse", "visible_glossy"):
        setattr(x, a, False)
    return x


def put(ob, p, radius, colour=None):
    c = ob.data
    c.resize(len(p))
    if len(p) == 0:
        return
    c.attributes["position"].data.foreach_set("vector", np.asarray(p, np.float32).ravel())
    r = c.attributes.get("radius") or c.attributes.new("radius", "FLOAT", "POINT")
    r.data.foreach_set("value", np.asarray(radius, np.float32))
    if colour is not None:
        k = c.attributes.get("col") or c.attributes.new("col", "FLOAT_COLOR", "POINT")
        k.data.foreach_set(
            "color", np.column_stack([colour, np.ones(len(p))]).astype(np.float32).ravel()
        )
    c.update_tag()


def smooth(v, w):
    k = np.exp(-0.5 * (np.arange(-3 * w, 3 * w + 1) / w) ** 2)
    k /= k.sum()
    return np.convolve(np.pad(v, 3 * w, "edge"), k, "valid")


def ease(u):
    u = min(max(u, 0), 1)
    return u * u * u * (u * (6 * u - 15) + 10)


def camera_way():
    yaw = smooth(np.unwrap([f["truth"][2] for f in FR]), 32)
    x, y = (smooth(way[:, k], 6) for k in (0, 1))
    return x, y, yaw


def main():
    t0 = time.time()
    city()
    street()
    centres = standing()
    light()
    walkers = crowd(centres)
    bot = robot()
    print("built", round(time.time() - t0), flush=True)
    S.render.engine = "CYCLES"
    cy = S.cycles
    cy.samples = o.samples
    cy.use_adaptive_sampling = True
    cy.adaptive_threshold = 0.05
    cy.use_denoising = True
    cy.max_bounces = 3
    cy.diffuse_bounces = 1
    cy.glossy_bounces = 2
    cy.transparent_max_bounces = 6
    cy.denoising_prefilter = "FAST"
    cy.use_fast_gi = True
    cy.fast_gi_method = "REPLACE"
    cy.ao_bounces_render = 1
    S.world.light_settings.distance = 8
    cy.sample_clamp_indirect = 4
    cy.caustics_reflective = cy.caustics_refractive = False
    S.render.resolution_x, S.render.resolution_y = 1280, 720
    S.render.resolution_percentage = o.scale
    S.render.use_persistent_data = True
    S.view_settings.view_transform = "AgX"
    S.view_settings.look = "AgX - Medium High Contrast"
    S.view_settings.exposure = 0.55
    S.view_settings.use_white_balance = True
    S.view_settings.white_balance_temperature = 7000 if o.area == "shibuya" else 9200
    S.render.image_settings.file_format = "PNG"
    cd = bpy.data.cameras.new("cam")
    cam = link(bpy.data.objects.new("cam", cd))
    S.camera = cam
    cd.sensor_width = 36
    cd.lens = 27
    cd.clip_end = 2000
    cd.dof.use_dof = True
    cd.dof.aperture_fstop = 4.0
    X, Y, YAW = WAY
    now = dots("now", glow("now", (0.015, 0.60, 1), 3.4, 1))
    past = dots("past", glow("past", None, 0.8, 0.7))
    beams = []
    kinds = dict(
        reflected=glow("refl", (1, 0.04, 0.015), 1.6, 0.6),
        diffracted=glow("diff", (0.4, 0.05, 1), 1.6, 0.6),
        direct=glow("dir", (0.03, 0.9, 0.15), 1.1, 0.45),
    )
    scans, starts = D["scans"], D["starts"]
    piled, of = D["piled"], D["of"]
    # Of what has been seen, that which stays: not where people are or were.
    from scipy.spatial import cKDTree as K

    h_ = piled[:, 2] - ground(piled[:, :2])
    stay = (h_ > 2.3) | near_walls(piled.astype(float))
    piled, of = piled[stay], of[stay]
    DRAWN.append(K(np.vstack([piled[h_[stay] < 2.6], np.zeros((1, 3))])))
    T3 = D["trunks"].reshape(-1, 3, 3).mean(1)[:, :2]
    TK = K(np.vstack([T3, [[1e6, 1e6]]]))
    roll = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(way, axis=0).T))]) / 0.13
    a, b, *st = (int(v) for v in o.frames.split(":"))
    st = st[0] if st else 1
    Path(o.out).mkdir(parents=True, exist_ok=True)
    for k in range(a, min(b, len(FR)), st):
        path = f"{o.out}/{k:04d}.png"
        if os.path.exists(path):
            continue
        t1 = time.time()
        f = FR[k]
        x, y, yaw = f["truth"]
        z = ground([x, y])[0]
        bot.matrix_world = Matrix.Translation((x, y, z)) @ Matrix.Rotation(yaw, 4, "Z")
        for hub, c in WHEELS:
            c = Vector(c)
            R = Matrix.Translation(c) @ Matrix.Rotation(roll[k], 4, "Y") @ Matrix.Translation(-c)
            for q in hub:
                if "rest" not in q:
                    q["rest"] = [v for row in q.matrix_basis for v in row]
                r = q["rest"]
                q.matrix_basis = R @ Matrix([r[0:4], r[4:8], r[8:12], r[12:16]])
        # The camera, behind and coming down.
        s = k / FPS
        place, cz, e = eye_at(k)
        aim = Vector(
            (
                X[k] + 1.5 * e * math.cos(YAW[k]),
                Y[k] + 1.5 * e * math.sin(YAW[k]),
                cz + 0.62 * e + 0.02,
            )
        )
        cam.location = place
        cam.rotation_euler = (aim - place).to_track_quat("-Z", "Y").to_euler()
        cd.dof.aperture_fstop = 5.6 if e > 0.9 else 22
        cd.dof.focus_distance = (Vector((x, y, z + 0.5)) - place).length
        for ob, ph, at, turn, size, sp, u in STROLL:
            q = at + (s / 1.5 - 9) * sp * np.array([math.sin(turn), -math.cos(turn)])
            ob.data = ph[int(((s / 1.5) * sp / 1.32 + u) * 10) % 10]
            ob.matrix_world = (
                Matrix.Translation((*q, ground(q)[0]))
                @ Matrix.Rotation(turn, 4, "Z")
                @ Matrix.Scale(size, 4)
            )
        for ob, at in STANDING:
            ob.hide_render = bool(np.hypot(*(at - [place.x, place.y])) < 1.6 and place.z < cz + 4)
        for p in walkers:
            q = p["at"][k]
            r = p["rig"]
            d = np.hypot(*(q - [place.x, place.y]))
            show = np.hypot(*(q - way[k])) < 42 and not (d < 1.0 and place.z < cz + 4)
            r.hide_render = not show
            for m in p["parts"]:
                m.hide_render = not show
                m.hide_viewport = not show
            if not show:
                continue
            up_ = gait.pose(r, p["phase"][k], p["walk"][k], look=p["look"])
            r.location = (*q, ground(q)[0] + up_)
            r.rotation_euler = (0, 0, p["yaw"][k] + math.pi / 2)
        for ob in beams:
            bpy.data.objects.remove(ob)
        beams = []
        if o.no_lidar:
            put(now, np.zeros((0, 3)), [])
        else:
            bpy.context.view_layer.update()
            dg = bpy.context.evaluated_depsgraph_get()
            eye = np.array([x + 0.12 * math.cos(yaw), y + 0.12 * math.sin(yaw), z + 0.988])
            pts = scans[starts[k] : starts[k + 1]].astype(float)
            keep = np.ones(len(pts), bool)
            for p in walkers:
                q = p["at"][k]
                m = np.flatnonzero(np.hypot(*(pts[:, :2] - q).T) < 0.62)
                m = m[pts[m, 2] > ground(q)[0] + 0.06]
                if len(m) == 0 or p["rig"].hide_render:
                    continue
                # The same beams again on the person's finer shape.
                bv = [
                    (BVHTree.FromObject(x_, dg), x_.matrix_world.inverted())
                    for x_ in p["parts"]
                    if len(x_.data.vertices) > 200
                ]
                for i in m:
                    dr = Vector(pts[i] - eye).normalized()
                    best = 1e9
                    for t_, inv in bv:
                        h = t_.ray_cast(inv @ Vector(eye), (inv.to_3x3() @ dr))
                        if h[0] is not None:
                            best = min(best, h[3])
                    if best < 60:
                        pts[i] = eye + np.array(dr) * (best - 0.008)
                    else:
                        keep[i] = False
            for ob, at in STANDING:
                m = np.flatnonzero(
                    keep
                    & (np.hypot(*(pts[:, :2] - at).T) < 0.8)
                    & (pts[:, 2] > ground(at)[0] + 0.06)
                    & (pts[:, 2] < ground(at)[0] + 2.3)
                )
                if len(m) == 0:
                    continue
                t_ = FORM.get(ob.data.name) or FORM.setdefault(
                    ob.data.name,
                    BVHTree.FromPolygons(
                        [v.co for v in ob.data.vertices], [p.vertices for p in ob.data.polygons]
                    ),
                )
                inv = ob.matrix_world.inverted()
                r3 = inv.to_3x3()
                keep[m] = False
                for i in m:
                    h = t_.ray_cast(inv @ Vector(eye), (r3 @ Vector(pts[i] - eye)).normalized())
                    if h[0] is not None:
                        pts[i] = (
                            np.array(ob.matrix_world @ h[0])
                            - (pts[i] - eye) / np.linalg.norm(pts[i] - eye) * 0.008
                        )
                        keep[i] = True
            # Returns from what is not in the picture are left out.
            h_ = pts[:, 2] - ground(pts[:, :2])
            loose = np.flatnonzero(
                keep & (h_ > 0.17) & (h_ < 2.3) & (np.linalg.norm(pts - eye, axis=1) < 30)
            )
            if len(loose):
                body = np.zeros(len(loose), bool)
                L = pts[loose]
                for w in [p["at"][k] for p in walkers if not p["rig"].hide_render] + [
                    at for ob, at in STANDING if not ob.hide_render
                ]:
                    body |= np.hypot(*(L[:, :2] - w).T) < 0.62
                known = body | (DRAWN[0].query(L)[0] < 0.2) | (TK.query(L[:, :2])[0] < 0.5)
                keep[loose[~known]] = False
            reach = ease((s - 3.0) / 1.4) * 60 if k else 0
            pts = pts[keep]
            far = np.linalg.norm(pts - eye, axis=1)
            on = (far > 0.55) & (far < reach)
            pts, far = pts[on], far[on]
            dist = np.linalg.norm(pts - np.array(place), axis=1)
            put(now, pts, np.clip(0.0019 * dist, 0.006, 0.05))
            sel = (of < k) & (of >= k - 70)
            q = piled[sel]
            age = (k - of[sel]) / 70
            dq = np.linalg.norm(q - np.array(place), axis=1)
            on = (dq > 1.6) & (dq < 70) & (np.linalg.norm(q - eye, axis=1) < reach)
            q, age, dq = q[on], age[on], dq[on]
            u = np.clip((q[:, 2] - z) / 9, 0, 1)[:, None]
            col = (np.array([0.02, 0.22, 0.95]) * (1 - u) + np.array([0.05, 0.95, 0.45]) * u) * (
                1 - age
            )[:, None]
            put(past, q, np.clip(0.0008 * dq, 0.0025, 0.02) * (1 - 0.6 * age), col)
        if o.signals:
            on = ease((s - 5.0) / 1.5)
            for g in f["signals"]:
                if on <= 0:
                    break
                cu = bpy.data.curves.new("beam", "CURVE")
                cu.dimensions = "3D"
                cu.bevel_depth = 0.005 * on
                cu.bevel_resolution = 2
                P = [Vector(v) for v in g["points"]]
                way_ = []
                for a_, b_ in zip(P[:-1], P[1:]):
                    n_ = max(int(min((b_ - a_).length, 300) / 1.5), 2)
                    way_ += [a_ + (b_ - a_) * (q / n_) for q in range(n_)]
                way_.append(P[-1])
                sp = cu.splines.new("POLY")
                sp.points.add(len(way_) - 1)
                for i, v in enumerate(way_):
                    sp.points[i].co = (*v, 1)
                    sp.points[i].radius = min(max((v - place).length / 5, 0.12), 6)
                cu.materials.append(kinds[g["kind"]])
                ob = link(bpy.data.objects.new("beam", cu))
                ob.visible_shadow = ob.visible_diffuse = ob.visible_glossy = False
                beams.append(ob)
        S.render.filepath = os.path.abspath(path)
        cy.seed = k
        t2 = time.time()
        bpy.ops.render.render(write_still=True)
        print("frame", k, "setup", round(t2 - t1, 1), round(time.time() - t1, 1), flush=True)


main()
