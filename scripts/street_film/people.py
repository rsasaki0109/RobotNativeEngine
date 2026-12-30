"""Makes the people of the film with MPFB from MakeHuman's CC0 assets.

Writes target/chase-assets/people.blend. The first run installs MPFB from
target/chase-assets/mpfb/mpfb.zip and unpacks the assets for it.
"""

import bpy, os, traceback
from pathlib import Path

bpy.ops.wm.read_factory_settings(use_empty=True)
if "mpfb" not in {m.split(".")[-1] for m in bpy.context.preferences.addons.keys()}:
    bpy.ops.extensions.package_install_files(
        repo="user_default",
        filepath=os.path.abspath("target/chase-assets/mpfb/mpfb.zip"),
        enable_on_install=True,
    )
bpy.ops.preferences.addon_enable(module="bl_ext.user_default.mpfb")
from bl_ext.user_default.mpfb.services.humanservice import HumanService as H
from bl_ext.user_default.mpfb.services.targetservice import TargetService

D = Path(bpy.utils.extension_path_user("bl_ext.user_default.mpfb", path="data"))
if not (D / "skins").exists():
    import zipfile

    zipfile.ZipFile("target/chase-assets/mh/system.zip").extractall(D)


def mat(folder):
    return str(next(iter(sorted(Path(folder).glob("*.mhmat")))))


def clo(folder):
    return str(next(iter(sorted(Path(folder).glob("*.mhclo")))))


# name, gender, age, height, weight, skin, clothes, shoes, hair
# with the colours of the top and of the trousers (None: as made).
W = [
    (
        "a",
        1,
        0.5,
        0.52,
        0.5,
        "young_asian_male",
        "male_casualsuit02",
        "shoes02",
        "short02",
        (52, 54, 60),
        (0.35, 0.36, 0.42),
    ),
    (
        "b",
        0,
        0.48,
        0.5,
        0.42,
        "young_asian_female",
        "female_elegantsuit01",
        "shoes01",
        "bob01",
        (196, 190, 180),
        (0.5, 0.52, 0.62),
    ),
    (
        "c",
        1,
        0.62,
        0.5,
        0.6,
        "middleage_asian_male",
        "male_elegantsuit01",
        "shoes01",
        "short02",
        None,
        None,
    ),
    (
        "d",
        0,
        0.55,
        0.48,
        0.5,
        "young_asian_female",
        "female_elegantsuit01",
        "shoes01",
        "long01",
        None,
        None,
    ),
    (
        "e",
        1,
        0.5,
        0.58,
        0.45,
        "young_asian_male",
        "male_casualsuit05",
        "shoes03",
        "short04",
        None,
        (0.5, 0.5, 0.55),
    ),
    (
        "f",
        1,
        0.55,
        0.52,
        0.55,
        "middleage_asian_male",
        "male_casualsuit01",
        "shoes06",
        "short03",
        None,
        None,
    ),
    (
        "g",
        0,
        0.6,
        0.46,
        0.55,
        "middleage_asian_female",
        "female_elegantsuit01",
        "shoes01",
        "ponytail01",
        (74, 84, 104),
        (0.55, 0.5, 0.45),
    ),
    (
        "h",
        1,
        0.45,
        0.5,
        0.5,
        "young_asian_male",
        "male_casualsuit03",
        "shoes02",
        "short04",
        None,
        None,
    ),
    (
        "i",
        1,
        0.75,
        0.48,
        0.62,
        "middleage_asian_male",
        "male_elegantsuit01",
        "shoes01",
        "short03",
        None,
        None,
    ),
    (
        "j",
        1,
        0.5,
        0.54,
        0.5,
        "young_asian_male",
        "male_casualsuit02",
        "shoes04",
        "short02",
        (168, 150, 122),
        (0.3, 0.3, 0.32),
    ),
]


def recolour(objects, cloth, top, legs):
    """The clothes' photo with a plain top in place of the printed one."""
    import numpy as np

    for o in objects:
        for m in o.data.materials if o.type == "MESH" else []:
            for node in m.node_tree.nodes if m and m.use_nodes else []:
                im = getattr(node, "image", None)
                if not im or cloth not in im.filepath or "diffuse" not in im.filepath:
                    continue
                im = im.copy()
                node.image = im
                w, h = im.size
                a = np.empty(w * h * 4, np.float32)
                im.pixels.foreach_get(a)
                a = a.reshape(h, w, 4)[::-1].copy()
                y, x = np.mgrid[0:h, 0:w]
                y = y / h
                x = x / w
                jeans = (
                    (y > 0.42) & (x < 0.78)
                    if cloth != "male_casualsuit05" and cloth != "male_casualsuit03"
                    else (
                        (y > 0.56) & (x < 0.58)
                        if cloth == "male_casualsuit05"
                        else (y < 0.6) & (x < 0.46)
                    )
                )
                if cloth == "female_elegantsuit01":
                    r, g_ = a[..., 0], a[..., 1]
                    jeans = (g_ > r * 0.98) & (y > 0.02)
                if top:
                    grain = 1 + 0.07 * np.random.default_rng(1).normal(size=(h, w))
                    a[~jeans, :3] = (np.array(top) / 255 * grain[..., None])[~jeans]
                if legs:
                    grey = a[..., :3].mean(-1, keepdims=True)
                    a[..., :3] = np.where(
                        jeans[..., None],
                        (0.75 * grey + 0.25 * a[..., :3]) * np.array(legs) * 1.5,
                        a[..., :3],
                    )
                im.pixels.foreach_set(np.clip(a[::-1], 0, 1).ravel())
                im.pack()


def dark(objects, hair):
    for o in objects:
        if hair in o.name:
            for m in o.data.materials:
                nt = m.node_tree
                for l in list(nt.links):
                    if l.to_socket.name == "Base Color" and l.from_node.type != "MIX":
                        mul = nt.nodes.new("ShaderNodeVectorMath")
                        mul.operation = "MULTIPLY"
                        mul.inputs[1].default_value = (
                            (0.12, 0.11, 0.11) if hair == "shoes01" else (0.22, 0.2, 0.2)
                        )
                        src = l.from_socket
                        dst = l.to_socket
                        nt.links.new(src, mul.inputs[0])
                        nt.links.new(mul.outputs[0], dst)


for n, (name, g, age, hgt, wgt, skin, cloth, shoe, hair, top, legs) in enumerate(W):
    m = TargetService.get_default_macro_info_dict()
    m.update(gender=g, age=age, height=hgt, weight=wgt, muscle=0.5, proportions=0.6)
    m["race"] = dict(asian=1.0, caucasian=0.0, african=0.0)
    b = H.create_human(macro_detail_dict=m, feet_on_ground=True)
    rig = H.add_builtin_rig(b, "game_engine")
    H.set_character_skin(mat(D / "skins" / skin), b, skin_type="MAKESKIN")
    for kind, f in (
        ("Eyes", D / "eyes/low-poly"),
        ("Eyebrows", D / "eyebrows/eyebrow001"),
        ("Eyelashes", D / "eyelashes/eyelashes01"),
        ("Hair", D / "hair" / hair),
        ("Clothes", D / "clothes" / cloth),
        ("Clothes", D / "clothes" / shoe),
    ):
        try:
            H.add_mhclo_asset(
                clo(f),
                b,
                asset_type=kind,
                subdiv_levels=1 if kind == "Clothes" else 0,
                material_type="MAKESKIN",
            )
        except Exception:
            traceback.print_exc()
    recolour(rig.children_recursive, cloth, top, legs)
    dark(rig.children_recursive, hair)
    dark(rig.children_recursive, "shoes01")
    c = bpy.data.collections.new("person_" + name)
    bpy.context.scene.collection.children.link(c)
    for o in [rig, *rig.children_recursive]:
        for k in list(o.users_collection):
            k.objects.unlink(o)
        c.objects.link(o)
    rig.name = "rig_" + name
    print(
        name,
        [o.name for o in c.objects],
        rig.dimensions[:],
        [x.name for x in rig.data.bones][:60] if n == 0 else "",
    )
bpy.ops.file.pack_all()
bpy.ops.wm.save_as_mainfile(filepath="target/chase-assets/people.blend")
