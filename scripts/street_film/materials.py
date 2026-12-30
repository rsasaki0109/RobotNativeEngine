"""Fetches Poly Haven's CC0 sky, paving and bark, MPFB and MakeHuman's CC0 assets."""

import json, subprocess, os
from concurrent.futures import ThreadPoolExecutor as E

out = "target/chase-assets/ph"
jobs = []


def api(a):
    try:
        return json.loads(
            subprocess.run(
                ["curl", "-s", "-A", "Mozilla/5.0", f"https://api.polyhaven.com/files/{a}"],
                capture_output=True,
            ).stdout
        )
    except ValueError:
        return {}


def need(url, path):
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        jobs.append((url, path))


for a in ("evening_road_01_puresky",):
    try:
        need(api(a)["hdri"]["2k"]["hdr"]["url"], f"{out}/{a}.hdr")
    except KeyError:
        print("no", a)
for a in ("asphalt_02", "concrete_pavement", "bark_brown_02"):
    try:
        f = api(a)
        for m in ("Diffuse", "nor_gl", "Rough"):
            if m in f:
                need(f[m]["2k"]["jpg"]["url"], f"{out}/{a}_{m}.jpg")
    except KeyError:
        print("no", a)
need(
    "https://extensions.blender.org/download/sha256:c075b3e9b94b8e5556a5f03f4653602d02ea306de08126e8f55ed6dee28a2dad/add-on-mpfb-v2.0.18.zip",
    "target/chase-assets/mpfb/mpfb.zip",
)
need(
    "https://files2.makehumancommunity.org/asset_packs/makehuman_system_assets/makehuman_system_assets_cc0.zip",
    "target/chase-assets/mh/system.zip",
)


def get(j):
    return subprocess.run(
        ["curl", "-sfL", "-A", "Mozilla/5.0", "-m", "1800", "-o", j[1], j[0]]
    ).returncode


with E(8) as e:
    print(sum(e.map(get, jobs)), "failed of", len(jobs))
