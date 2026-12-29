#!/usr/bin/env python3
"""Shows how far off a robot says it may be, over Tokyo's coloured point cloud.

From two `--replay-log` files of one recorded Shibuya run of example 152, without
and with `--lasting-errors`: the camera comes down on the robot, and a lens shows the
ranges it claims (99.7 %, drawn as circles of the claimed size) around its estimate,
with where it really is.

    python3 scripts/render_claim_scene.py before.log.0 after.log.0 \\
        target/promo/localizer-claim.ja.mp4 --from 747 --to 771 --lang ja

Needs the Shibuya sheets (scripts/fetch_open_geodata.py tokyopc, example 152's
README) and what render_tokyo_pointcloud.py needs.
"""

import argparse
import math
import multiprocessing
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import painted_walls
import render_tokyo_pointcloud as cloud

SHEETS = ["09LD2649", "09LD2659", "09LD2669", "09LD2740", "09LD2750", "09LD2760"]
# Example 152's Shibuya origin, degrees.
CENTER = (35.6590, 139.7010)
SECONDS, FPS = 11.0, 30
# The camera is down on the robot after this long.
DOWN_S = 3.4
# 99.7 % of a planar normal error lies within this many sigma per axis.
RANGE = math.sqrt(11.618)
WORDS = {
    "en": ("true position", "estimate", "Off by", "Claimed before", "Claimed now", "outside!", "inside"),
    "ja": ("本当の位置", "推定位置", "実際のずれ", "以前の申告", "今の申告", "はみ出し", "範囲内"),
}
WHITE, BEFORE, NOW, TRUE = (255, 255, 255), (255, 84, 70), (60, 214, 255), (120, 255, 120)
LOG = {}
# The lens over the picture: its centre and radius, pixels, and what it shows, m.
LENS, LENS_PX, LENS_M = (905, 300), 252, 1.25


def zone9(lat: float, lon: float) -> tuple:
    """Degrees to Japan's plane rectangular zone IX (east, north), m."""
    a, f = 6378137.0, 1 / 298.257222101
    e2 = f * (2 - f)
    second = e2 / (1 - e2)

    def arc(phi: float) -> float:
        e4, e6 = e2**2, e2**3
        return a * ((1 - e2 / 4 - 3 * e4 / 64 - 5 * e6 / 256) * phi
                    - (3 * e2 / 8 + 3 * e4 / 32 + 45 * e6 / 1024) * math.sin(2 * phi)
                    + (15 * e4 / 256 + 45 * e6 / 1024) * math.sin(4 * phi)
                    - 35 * e6 / 3072 * math.sin(6 * phi))

    phi = math.radians(lat)
    x = math.radians(lon - (139 + 50 / 60)) * math.cos(phi)
    n = a / math.sqrt(1 - e2 * math.sin(phi) ** 2)
    t, c = math.tan(phi) ** 2, second * math.cos(phi) ** 2
    east = n * (x + (1 - t + c) * x**3 / 6)
    north = arc(phi) - arc(math.radians(36)) + n * math.tan(phi) * (
        x**2 / 2 + (5 - t + 9 * c) * x**4 / 24)
    return 0.9999 * east, 0.9999 * north


def ease(u: float) -> float:
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (u * (6 * u - 15) + 10)


def at(name: str, t: float) -> float:
    return float(np.interp(t, LOG["t"], LOG[name]))


def font(size: int, bold: bool = True) -> ImageFont.FreeTypeFont:
    kind = "Bold" if bold else "Regular"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{kind}.ttc", size)


def ground_m(x: float, y: float) -> float:
    """The street's height about a place."""
    near = [p[2][np.hypot(p[2][:, 0] - x, p[2][:, 1] - y) < 6.0, 2] for p in cloud.POINTS
            if np.hypot(p[0][0] - x, p[0][1] - y) < p[1] + 6.0]
    return float(np.percentile(np.concatenate(near), 15))


def picture(job: tuple) -> bytes:
    k, first, last, lang = job
    s = k / FPS
    t = first + (last - first) * s / SECONDS
    ex, ey, z = at("sx", t), at("sy", t), at("ground", t)
    down = ease(s / DOWN_S)
    height = 230.0 ** (1 - down) * 88.0**down
    turn = 0.055 * s - 0.9
    back = height * 0.62
    # The robot left of the middle, beside its lens.
    side = 0.2 * height * down
    target = np.array([ex - side * math.sin(turn), ey + side * math.cos(turn), z])
    camera = target + (back * math.cos(turn), back * math.sin(turn), height)
    cloud.SHOTS["claim"] = [(0.0, camera, target), (1.0, camera, target)]
    base = Image.fromarray(cloud.draw("claim", 0.0))
    base = Image.blend(base, Image.new("RGB", base.size, (8, 12, 20)), 0.3 * down)
    return overlay(base, camera, target, t, z, down, lang).tobytes()


def overlay(base: Image.Image, camera: np.ndarray, target: np.ndarray, t: float, z: float,
            down: float, lang: str) -> Image.Image:
    """The robot's way, and beside it, enlarged, where it is and where it says it is."""
    forward = (target - camera) / np.linalg.norm(target - camera)
    right = np.cross(forward, (0, 0, 1.0))
    right /= np.linalg.norm(right)
    under = np.cross(forward, right)
    big = 2
    w, h = base.width * big, base.height * big
    focal = w / 2 / math.tan(cloud.FIELD_OF_VIEW_RAD / 2)

    def seen(x: float, y: float) -> tuple:
        d = np.array([x, y, z + 0.5]) - camera
        depth = max(d @ forward, 0.5)
        return w / 2 + focal * (d @ right) / depth, h / 2 + focal * (d @ under) / depth

    layer = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    ex, ey, x, y = at("ex", t), at("ey", t), at("x", t), at("y", t)
    px, py = seen(x, y)
    trail = [seen(at("x", u), at("y", u)) for u in np.arange(t - 45, t, 0.2)] + [(px, py)]
    draw.line(trail, fill=(*TRUE, 235), width=5 * big, joint="curve")
    before, now = at("before", t), at("now", t)
    off = math.hypot(ex - x, ey - y)
    open_ = ease((down - 0.7) / 0.3)
    r = 11 * big
    if open_ > 0:
        cx, cy = LENS[0] * big, LENS[1] * big
        radius = LENS_PX * big * open_
        for side_ in (-1, 1):
            draw.line([(px, py), (cx, cy + side_ * radius)], fill=(255, 255, 255, 110), width=2 * big)
        lens = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        inside = ImageDraw.Draw(lens)
        px_m = LENS_PX * big / LENS_M * open_
        inside.rectangle((cx - radius, cy - radius, cx + radius, cy + radius), fill=(13, 19, 31, 240))
        # The lens turns with the camera: right and up in it are right and ahead.
        ahead = np.array([forward[0], forward[1]]) / math.hypot(forward[0], forward[1])

        def within(gx: float, gy: float) -> tuple:
            dx, dy = gx - ex, gy - ey
            return (cx + px_m * (dx * right[0] + dy * right[1]),
                    cy - px_m * (dx * ahead[0] + dy * ahead[1]))

        for i in range(-8, 9):
            gx, gy = (round(ex / 0.5) + i) * 0.5, (round(ey / 0.5) + i) * 0.5
            for ends in (((gx, ey - 4), (gx, ey + 4)), ((ex - 4, gy), (ex + 4, gy))):
                inside.line([within(*q) for q in ends], fill=(70, 88, 115, 255), width=big)
        way = [within(at("x", u), at("y", u)) for u in np.arange(t - 8, t, 0.1)] + [within(x, y)]
        out = off > before
        discs = Image.new("RGBA", (w, h), (0, 0, 0, 0))
        paint = ImageDraw.Draw(discs)
        for size, colour, fill, line in ((now, NOW, 60, 5), (before, BEFORE, 130 if out else 60, 7 if out else 5)):
            q = size * px_m
            paint.ellipse((cx - q, cy - q, cx + q, cy + q), fill=(*colour, fill), outline=(*colour, 255),
                          width=line * big)
        lens = Image.alpha_composite(lens, discs)
        inside = ImageDraw.Draw(lens)
        inside.line(way, fill=(*TRUE, 255), width=5 * big, joint="curve")
        inside.line([(cx, cy), within(x, y)], fill=(*WHITE, 255), width=3 * big)
        for (qx, qy), colour, size in (((cx, cy), WHITE, 9), (within(x, y), TRUE, 13)):
            q = size * big
            inside.ellipse((qx - q, qy - q, qx + q, qy + q), fill=(*colour, 255),
                           outline=(10, 14, 22, 255), width=3 * big)
        mask = Image.new("L", (w, h), 0)
        ImageDraw.Draw(mask).ellipse((cx - radius, cy - radius, cx + radius, cy + radius), fill=255)
        layer.paste(lens, (0, 0), mask)
        draw = ImageDraw.Draw(layer)
        draw.ellipse((cx - radius, cy - radius, cx + radius, cy + radius), outline=(*WHITE, 235), width=4 * big)
    draw.ellipse((px - r, py - r, px + r, py + r), fill=(*TRUE, 255), outline=(10, 14, 22, 255), width=3 * big)
    image = Image.alpha_composite(base.convert("RGBA"), layer.resize(base.size, Image.LANCZOS))
    alpha = round(255 * ease((down - 0.85) / 0.15))
    if alpha:
        image = Image.alpha_composite(image, panel(base.size, off, before, now, alpha, lang))
    return image.convert("RGB")


def panel(size: tuple, off: float, before: float, now: float, alpha: int, lang: str) -> Image.Image:
    """The figures, and what the marks are."""
    truth, estimate, by, then, today, outside, inside = WORDS[lang]
    layer = Image.new("RGBA", size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(layer)
    draw.rounded_rectangle((40, 36, 476, 270), 16, fill=(10, 14, 22, 190 * alpha // 255))
    rows = [(by, f"{off:.2f} m", WHITE, ""),
            (then, f"±{before:.2f} m", BEFORE, outside if off > before else inside),
            (today, f"±{now:.2f} m", NOW, outside if off > now else inside)]
    for i, (name, value, colour, verdict) in enumerate(rows):
        y = 52 + 52 * i
        draw.text((62, y), name, font=font(25), fill=(*colour, alpha))
        draw.text((232, y), value, font=font(25), fill=(*colour, alpha))
        draw.text((362, y + 2), verdict, font=font(22), fill=(*colour, alpha))
    x = 62
    for name, colour in ((truth, TRUE), (estimate, WHITE)):
        draw.ellipse((x, 226, x + 16, 242), fill=(*colour, alpha))
        draw.text((x + 25, 217), name, font=font(20, False), fill=(225, 230, 238, alpha))
        x += 170
    return layer


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("before", type=Path)
    parser.add_argument("after", type=Path)
    parser.add_argument("output", type=Path, help="MP4 to write (a PNG with --still)")
    parser.add_argument("--from", dest="first", type=float, required=True, metavar="S")
    parser.add_argument("--to", dest="last", type=float, required=True, metavar="S")
    parser.add_argument("--lang", choices=sorted(WORDS), default="en")
    parser.add_argument("--still", type=float, action="append", metavar="T",
                        help="only the picture at T seconds of the video (repeatable)")
    parser.add_argument("--walls", type=Path, metavar="NPZ",
                        help="close the holes in facades with these painted walls "
                             "(target/painted-walls/shibuya.npz, from render_drive_scene.py)")
    parser.add_argument("--jobs", type=int, default=multiprocessing.cpu_count())
    args = parser.parse_args()
    old, new = (np.genfromtxt(f, delimiter=",", names=True) for f in (args.before, args.after))
    if len(old) != len(new) or np.abs(old["ex"] - new["ex"]).max() > 1e-6:
        raise SystemExit("the two logs are not of the same run with the same estimate")
    cloud.TOCHO = zone9(*CENTER)
    for sheet in SHEETS:
        cloud.POINTS.extend(cloud.load(sheet))
    if args.walls:
        cloud.POINTS.extend(painted_walls.read(args.walls, cloud.TOCHO))
    LOG.update({name: new[name] for name in ("t", "x", "y", "ex", "ey")})
    # The claimed sigma is of both axes together.
    LOG["before"], LOG["now"] = (RANGE * d["sigma"] / math.sqrt(2) for d in (old, new))
    even = np.ones(15) / 15
    for name in ("x", "y"):
        LOG["s" + name] = np.convolve(np.pad(new["e" + name], 7, mode="edge"), even, "valid")
    grid = np.arange(args.first, args.last + 1, 1.0)
    street = np.array([ground_m(at("x", t), at("y", t)) for t in grid])
    street = np.convolve(np.pad(street, 3, mode="edge"), np.ones(7) / 7, "valid")
    LOG["ground"] = np.interp(LOG["t"], grid, street)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames = [round(s * FPS) for s in args.still] if args.still else range(round(SECONDS * FPS))
    jobs = [(k, args.first, args.last, args.lang) for k in frames]
    size = (cloud.WIDTH, cloud.HEIGHT)
    with multiprocessing.get_context("fork").Pool(args.jobs) as pool:
        if args.still:
            sheet = Image.new("RGB", (size[0], size[1] * len(jobs)))
            for i, data in enumerate(pool.imap(picture, jobs)):
                sheet.paste(Image.frombytes("RGB", size, data), (0, size[1] * i))
            sheet.save(args.output)
            return
        encoder = subprocess.Popen(
            ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{size[0]}x{size[1]}", "-r", str(FPS), "-i", "-", "-c:v", "libx264",
             "-preset", "medium", "-crf", "14", "-pix_fmt", "yuv420p", str(args.output)],
            stdin=subprocess.PIPE)
        for data in pool.imap(picture, jobs):
            encoder.stdin.write(data)
        encoder.stdin.close()
        if encoder.wait():
            raise SystemExit("ffmpeg failed")
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
