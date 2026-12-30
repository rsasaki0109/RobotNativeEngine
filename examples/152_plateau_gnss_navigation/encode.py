#!/usr/bin/env python3
"""Adds a HUD to example 152's rendered frames and encodes a GIF.

    cargo run --release -p plateau_gnss_navigation --features capture \\
        --example 152_plateau_gnss_navigation -- --quick --render target/152_render
    python3 examples/152_plateau_gnss_navigation/encode.py target/152_render/shibuya \\
        docs/media/plateau-gnss-shibuya.gif

The directory must hold `frames.json` and the PNG frames written by the
example's `--render`. Needs Pillow (see requirements.txt).
"""

import argparse
import json
import math
import pathlib

from PIL import Image, ImageChops, ImageDraw, ImageFont

SOURCE_COLOURS = {
    "Gnss": (60, 130, 255),
    "Lidar": (235, 60, 235),
    "DeadReckoning": (255, 150, 0),
}
SOURCE_NAMES = {"Gnss": "GNSS (RTK)", "Lidar": "LiDAR map", "DeadReckoning": "dead reckoning"}


def font(size):
    for name in ("DejaVuSans-Bold.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


VERDICT_COLOURS = [
    ("-> used", (120, 230, 140)),
    ("passes", (240, 210, 90)),
    ("rejected", (255, 110, 90)),
]
EVENT_COLOUR = (255, 220, 80)
LIDAR_COLOUR = (60, 240, 255)


def fitted(draw, text, typeface, width):
    """The text, shortened with an ellipsis to fit `width` pixels."""
    if draw.textlength(text, font=typeface) <= width:
        return text
    while text and draw.textlength(text + "...", font=typeface) > width:
        text = text[:-1]
    return text + "..."


GHOST_COLOUR = (255, 120, 100)
ROBOT_COLOUR = (250, 200, 40)


class Minimap:
    """A north-up map of the roads with the robot's and the ghost's tracks,
    for runs with `--ghost`: the ghost is often too far away for the chase
    camera to show."""

    def __init__(self, data, size):
        x0, y0, x1, y1 = data["bounds"]
        span = max(x1 - x0, y1 - y0)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        self.size = size
        self.px = lambda x, y: (
            (x - cx) / span * (size - 8) + size / 2,
            size / 2 - (y - cy) / span * (size - 8),
        )
        self.base = Image.new("RGBA", (size, size), (20, 22, 28, 200))
        draw = ImageDraw.Draw(self.base)
        for t in data["roads"]:
            draw.polygon([self.px(t[0], t[1]), self.px(t[2], t[3]), self.px(t[4], t[5])], fill=(95, 98, 105, 255))
        draw.line([self.px(x, y) for x, y in data["route"]], fill=(200, 200, 200, 255), width=1)

    def draw(self, image, x, y, frames, upto, small):
        """Pastes the map at `(x, y)` with the tracks of `frames[: upto + 1]`."""
        tile = self.base.copy()
        draw = ImageDraw.Draw(tile)
        seen = frames[: upto + 1]
        truth = [self.px(*f["truth"]) for f in seen if f.get("truth")]
        ghost = [self.px(*f["ghost"]) for f in seen if f.get("ghost")]
        if len(ghost) > 1:
            draw.line(ghost, fill=GHOST_COLOUR, width=2)
        if len(truth) > 1:
            draw.line(truth, fill=ROBOT_COLOUR, width=2)
        for points, colour in ((ghost, GHOST_COLOUR), (truth, ROBOT_COLOUR)):
            if points:
                (px, py), r = points[-1], 4
                draw.ellipse([px - r, py - r, px + r, py + r], fill=colour, outline=(0, 0, 0))
        image.paste(tile, (x, y), tile)
        out = ImageDraw.Draw(image)
        ly = y + self.size + 2
        out.text((x, ly), "robot", font=small, fill=ROBOT_COLOUR)
        out.text((x + out.textlength("robot  ", font=small), ly), "without GNSS", font=small, fill=GHOST_COLOUR)


SKY_COLOURS = {
    "los": (60, 230, 120),
    "nlos": (255, 60, 50),
    "diffracted": (170, 90, 255),
    "blocked": (120, 120, 120),
}


def sky_plot(image, frame, size, heading_rad=None):
    """A sky plot in the top-right corner: north up, the horizon at the rim,
    the zenith at the centre; each satellite above the horizon coloured by how
    its signal arrives (line of sight, reflected, diffracted, blocked)."""
    sky = frame.get("sky")
    if sky is None:
        return
    draw = ImageDraw.Draw(image, "RGBA")
    pad = max(6, size // 16)
    cx, cy = image.width - size // 2 - pad, size // 2 + pad
    r = size // 2 - 2
    draw.ellipse([cx - r - 2, cy - r - 2, cx + r + 2, cy + r + 2], fill=(10, 12, 18, 150))
    for elevation in (0, 30, 60):
        rr = r * (90 - elevation) / 90
        draw.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], outline=(200, 200, 200, 110), width=1)
    draw.line([cx - r, cy, cx + r, cy], fill=(200, 200, 200, 80))
    draw.line([cx, cy - r, cx, cy + r], fill=(200, 200, 200, 80))
    label = font(max(9, size // 11))
    draw.text((cx - label.size // 3, cy - r - 1), "N", font=label, fill=(235, 235, 235))
    dot = max(4, size // 30)
    tag = font(max(10, size // 17))
    placed = []  # label boxes, and the satellites' marks, to avoid

    def mark(x, y, system, colour, hollow):
        outline = colour + (230,) if hollow else (10, 12, 18, 255)
        fill = None if hollow else colour + (255,)
        if system == "E":
            draw.rectangle([x - dot, y - dot, x + dot, y + dot], fill=fill, outline=outline)
        elif system == "C":
            draw.polygon([(x, y - dot - 1), (x + dot + 1, y + dot), (x - dot - 1, y + dot)], fill=fill, outline=outline)
        elif system == "J":
            d = dot + 1
            draw.polygon([(x, y - d), (x + d, y), (x, y + d), (x - d, y)], fill=fill, outline=outline)
        else:
            draw.ellipse([x - dot, y - dot, x + dot, y + dot], fill=fill, outline=outline)

    points = []
    for entry in sky:
        az, el, path, system = entry[:4]
        prn = entry[4] if len(entry) > 4 else None
        rr = r * (90 - el) / 90
        a = math.radians(az)
        points.append((cx + rr * math.sin(a), cy - rr * math.cos(a), path, system, prn))
    for x, y, *_ in points:
        placed.append((x - dot, y - dot, x + dot, y + dot))
    # Blocked first, so the received ones draw on top.
    for x, y, path, system, _prn in sorted(points, key=lambda p: p[2] != "blocked"):
        mark(x, y, system, SKY_COLOURS.get(path, (200, 200, 200)), path == "blocked")
    # Names where they fit: the reflected and diffracted first, then QZSS,
    # then the rest received; the blocked are left unnamed.
    rank = {"nlos": 0, "diffracted": 0, "los": 2}
    named = [p for p in points if p[2] != "blocked" and p[4] is not None]
    named.sort(key=lambda p: rank.get(p[2], 3) - (p[3] == "J"))
    for x, y, path, system, prn in named:
        name = f"{system}{prn:02d}"
        w = draw.textlength(name, font=tag)
        for lx, ly in ((x + dot + 2, y - tag.size / 2), (x - dot - 2 - w, y - tag.size / 2), (x - w / 2, y - dot - tag.size - 1), (x - w / 2, y + dot + 1)):
            box = (lx - 1, ly, lx + w + 1, ly + tag.size)
            inside = math.hypot((box[0] + box[2]) / 2 - cx, (box[1] + box[3]) / 2 - cy) < r
            others = [b for b in placed if not (b[0] <= x <= b[2] and b[1] <= y <= b[3])]
            if inside and not any(box[0] < b[2] and b[0] < box[2] and box[1] < b[3] and b[1] < box[3] for b in others):
                colour = (255, 150, 140) if path in ("nlos", "diffracted") else (235, 235, 235)
                draw.text((lx, ly - 1), name, font=tag, fill=colour, stroke_width=2, stroke_fill=(10, 12, 18))
                placed.append(box)
                break
    counts = {k: sum(1 for s in sky if s[2] == k) for k in SKY_COLOURS}
    small = font(max(9, size // 16))
    parts = [
        (f"{counts['los']} direct", SKY_COLOURS["los"]),
        (f"{counts['nlos']} reflected", (255, 110, 100)),
        (f"{counts['diffracted']} diffracted", (190, 130, 255)),
        (f"{counts['blocked']} blocked", (190, 190, 190)),
    ]
    gap = draw.textlength("  ", font=small)
    tw = sum(draw.textlength(t, font=small) for t, _ in parts) + gap * (len(parts) - 1)
    x = min(cx - tw / 2, image.width - tw - 4)
    y = cy + r + 4
    draw.rectangle([x - 3, y, x + tw + 3, y + small.size + 2], fill=(10, 12, 18, 150))
    for text, colour in parts:
        draw.text((x, y), text, font=small, fill=colour)
        x += draw.textlength(text, font=small) + gap
    # The shapes' legend.
    y += small.size + 4
    legend = [("G", "GPS"), ("E", "Galileo"), ("C", "BeiDou"), ("J", "QZSS")]
    widths = [dot * 2 + 4 + draw.textlength(n, font=small) for _, n in legend]
    tw = sum(widths) + gap * (len(legend) - 1)
    x = min(cx - tw / 2, image.width - tw - 4)
    draw.rectangle([x - 3, y, x + tw + 3, y + small.size + 2], fill=(10, 12, 18, 150))
    for (system, name), w in zip(legend, widths):
        mark(x + dot, y + small.size / 2 + 1, system, (225, 225, 225), False)
        draw.text((x + dot * 2 + 4, y), name, font=small, fill=(225, 225, 225))
        x += w + gap


def caption(image, area, frame, width):
    """`--clean`: one caption line at the bottom, nothing over the scene."""
    scale = width / image.width
    image = image.resize((width, round(image.height * scale)), Image.LANCZOS)
    draw = ImageDraw.Draw(image, "RGBA")
    small = font(max(11, width // 48))
    pad = width // 60
    top = image.height - small.size - 2 * pad
    draw.rectangle([0, top, width, image.height], fill=(10, 12, 18, 150))
    colour = SOURCE_COLOURS.get(frame["source"], (220, 220, 220))
    name = SOURCE_NAMES.get(frame["source"], frame["source"])
    text = f"{area}   localization: "
    draw.text((pad, top + pad), text, font=small, fill=(235, 235, 235))
    x = pad + draw.textlength(text, font=small)
    draw.text((x, top + pad), name, font=small, fill=colour)
    x += draw.textlength(name + "   ", font=small)
    draw.text(
        (x, top + pad),
        f"error {frame['error_m']:.2f} m",
        font=small,
        fill=(235, 235, 235),
    )
    sky_plot(image, frame, width // 3)
    return image


def hud(image, area, frame, width, timeline, constellation="GPS+Galileo+QZSS", minimap=None):
    scale = width / image.width
    image = image.resize((width, round(image.height * scale)), Image.LANCZOS)
    draw = ImageDraw.Draw(image, "RGBA")
    big, small = font(max(12, width // 36)), font(max(10, width // 50))
    pad = width // 60
    lines = (4 if frame.get("gnss") else 2) + (frame.get("ghost_error_m") is not None)
    hud_bottom = pad * 2 + big.size + (small.size + 2) * lines + 4
    draw.rectangle([0, 0, width, hud_bottom], fill=(10, 12, 18, 170))
    if minimap is not None:
        frames, upto, mm = minimap
        mm.draw(image, width - mm.size - pad, hud_bottom + pad, frames, upto, small)
    model = "synthetic scene" if area.startswith(("Suburb", "Tunnel", "Long tunnel")) else "PLATEAU LOD2"
    title = f"{area} - {model}, ray-traced {constellation}"
    heading = big
    while draw.textlength(title, font=heading) > width - 2 * pad and heading.size > 10:
        heading = font(heading.size - 1)
    draw.text((pad, pad), title, font=heading, fill=(255, 255, 255))
    source = frame["source"]
    y = pad + big.size + 4
    draw.text(
        (pad, y),
        f"t {frame['t']:5.0f} s   localization: ",
        font=small,
        fill=(220, 220, 220),
    )
    x = pad + draw.textlength(f"t {frame['t']:5.0f} s   localization: ", font=small)
    draw.text((x, y), SOURCE_NAMES.get(source, source), font=small, fill=SOURCE_COLOURS.get(source, (255, 255, 255)))
    if frame.get("weather"):
        x += draw.textlength(SOURCE_NAMES.get(source, source), font=small)
        draw.text((x, y), f"   {frame['weather']}", font=small, fill=(220, 220, 220))
    y += small.size + 2
    draw.text(
        (pad, y),
        f"{frame['solution']}   error {frame['error_m']:.2f} m   "
        f"satellites: {frame['los']} line of sight, {frame['nlos']} NLOS/diffracted",
        font=small,
        fill=(220, 220, 220),
    )
    if frame.get("gnss"):
        # Why the localizer trusts what it trusts: the verdict on the latest
        # GNSS solution and the LiDAR's map match.
        y += small.size + 2
        colour = next((c for key, c in VERDICT_COLOURS if key in frame["gnss"]), (200, 200, 200))
        draw.text((pad, y), fitted(draw, frame["gnss"], small, width - 2 * pad), font=small, fill=colour)
        y += small.size + 2
        draw.text((pad, y), fitted(draw, frame["lidar"], small, width - 2 * pad), font=small, fill=LIDAR_COLOUR)
    if frame.get("ghost_error_m") is not None:
        # The same LiDAR and wheels without GNSS: the red robot under a pole.
        y += small.size + 2
        draw.text(
            (pad, y),
            f"without GNSS (red, map at right): {frame['ghost_error_m']:.1f} m off",
            font=small,
            fill=GHOST_COLOUR,
        )
    # Legend.
    legend = [
        ((60, 230, 120), "line of sight"),
        ((255, 60, 50), "NLOS reflection"),
        ((170, 90, 255), "diffracted"),
        (LIDAR_COLOUR, "LiDAR"),
    ]
    lx, ly = pad, image.height - pad - small.size
    for colour, label in legend:
        draw.rectangle([lx, ly + small.size // 3, lx + small.size, ly + small.size // 3 + 4], fill=colour)
        draw.text((lx + small.size + 4, ly), label, font=small, fill=(255, 255, 255))
        lx += small.size + 12 + draw.textlength(label, font=small)
    # The source over the whole run, with the current moment marked.
    if timeline:
        bar_y = ly - 10
        x0, x1 = pad, width - pad
        span = timeline[-1][0] - timeline[0][0] or 1.0
        for (t, src), (t_next, _) in zip(timeline, timeline[1:] + [(timeline[-1][0] + 1.0, None)]):
            a = x0 + (x1 - x0) * (t - timeline[0][0]) / span
            b = x0 + (x1 - x0) * (t_next - timeline[0][0]) / span
            draw.rectangle([a, bar_y, max(a + 1, b), bar_y + 5], fill=SOURCE_COLOURS.get(src, (128, 128, 128)))
        cx = x0 + (x1 - x0) * (frame["t"] - timeline[0][0]) / span
        draw.rectangle([cx - 1, bar_y - 3, cx + 1, bar_y + 8], fill=(255, 255, 255))
        # A change of source, and why, just above it.
        if frame.get("event"):
            text = fitted(draw, frame["event"], small, width - 4 * pad)
            tw = draw.textlength(text, font=small)
            top = bar_y - small.size - 12
            draw.rectangle([pad, top, pad + tw + 2 * pad, bar_y - 5], fill=(20, 20, 20, 210))
            draw.text((2 * pad, top + 3), text, font=small, fill=EVENT_COLOUR)
    return image


# Sky gradients (zenith, horizon) for `--sky`: the renderer leaves the sky
# transparent.
SKIES = {
    "day": ((96, 140, 205), (196, 214, 232)),
    "evening": ((58, 74, 128), (246, 168, 104)),
}


def with_sky(image, sky):
    """Puts a vertical gradient behind the frame's transparent sky."""
    if sky is None:
        return image.convert("RGB")
    (zr, zg, zb), (hr, hg, hb) = SKIES[sky]
    width, height = image.size
    horizon = int(height * 0.55)
    gradient = Image.new("RGBA", (1, height))
    for y in range(height):
        f = min(y / horizon, 1.0) ** 1.4
        gradient.putpixel(
            (0, y),
            (
                round(zr + (hr - zr) * f),
                round(zg + (hg - zg) * f),
                round(zb + (hb - zb) * f),
                255,
            ),
        )
    gradient = gradient.resize((width, height))
    return Image.alpha_composite(gradient, image.convert("RGBA")).convert("RGB")


def graded(image, grade):
    """`--grade warm`: an evening grade, warmer highlights and cooler shadows."""
    if grade is None:
        return image
    r, g, b = image.split()
    r = r.point(lambda v: min(255, round(v * 1.08)))
    b = b.point(lambda v: round(v * 0.90))
    return Image.merge("RGB", (r, g, b))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("capture", type=pathlib.Path)
    parser.add_argument("output", type=pathlib.Path)
    parser.add_argument("--stride", type=int, default=3, help="use every Nth rendered frame")
    parser.add_argument("--fps", type=float, default=7.0)
    parser.add_argument("--width", type=int, default=560)
    parser.add_argument("--colors", type=int, default=96)
    parser.add_argument("--label", default="", help="what the run shows, after the area in the title")
    parser.add_argument(
        "--clean",
        action="store_true",
        help="one caption line at the bottom instead of the HUD and the minimap",
    )
    parser.add_argument("--grade", choices=["warm"], help="colour grade the frames")
    parser.add_argument(
        "--sky",
        choices=sorted(SKIES),
        help="paint this sky behind the frames' transparent sky (as rendered without it)",
    )
    args = parser.parse_args()

    meta = json.loads((args.capture / "frames.json").read_text())
    timeline = [(f["t"], f["source"]) for f in meta["frames"]]
    mm = Minimap(meta["map"], args.width * 2 // 7) if meta.get("map") else None
    images = []
    for k in range(0, len(meta["frames"]), args.stride):
        frame = meta["frames"][k]
        image = graded(with_sky(Image.open(args.capture / frame["file"]), args.sky), args.grade)
        area = f"{meta['area']}, {args.label}" if args.label else meta["area"]
        if args.clean:
            images.append(caption(image, area, frame, args.width))
            continue
        images.append(
            hud(
                image,
                area,
                frame,
                args.width,
                timeline,
                meta.get("constellation", "GPS+Galileo+QZSS"),
                (meta["frames"], k, mm) if mm else None,
            )
        )
    # One palette for the whole GIF: colours from sample frames plus the
    # exact HUD and legend colours, so those never shift.
    samples = images[:: max(1, len(images) // 12)]
    exact = list(SOURCE_COLOURS.values()) + [
        (60, 230, 120),
        (255, 60, 50),
        (170, 90, 255),
        (255, 255, 255),
        LIDAR_COLOUR,
        EVENT_COLOUR,
        GHOST_COLOUR,
        ROBOT_COLOUR,
    ] + [c for _, c in VERDICT_COLOURS]
    sheet = Image.new("RGB", (args.width, sum(im.height for im in samples)))
    y = 0
    for im in samples:
        sheet.paste(im, (0, y))
        y += im.height
    # A third of the scene's entries go to its saturated colours: they cover so
    # little of the frame that the greys would otherwise take every entry, and
    # trees, signs and rays would turn grey.
    room = args.colors - len(exact)
    vivid = sheet.convert("HSV").getchannel("S").point(lambda s: 255 if s > 90 else 0)
    vivid = ImageChops.multiply(
        vivid, sheet.convert("L").point(lambda v: 255 if v > 45 else 0)
    )
    entries = []
    for mask, share in ((vivid, room // 3), (ImageChops.invert(vivid), room - room // 3)):
        raw = sheet.tobytes()
        data = b"".join(raw[3 * i : 3 * i + 3] for i, m in enumerate(mask.tobytes()) if m)
        if not data:
            continue
        strip = Image.frombytes("RGB", (len(data) // 3, 1), data)
        entries.extend(
            strip.quantize(colors=share, method=Image.Quantize.MEDIANCUT).getpalette()[: 3 * share]
        )
    for colour in exact:
        entries.extend(colour)
    palette = Image.new("P", (1, 1))
    palette.putpalette(entries + [0] * (768 - len(entries)))
    frames = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(
        args.output,
        save_all=True,
        append_images=frames[1:],
        duration=round(1000 / args.fps),
        loop=0,
        optimize=True,
    )
    print(f"wrote {args.output} ({args.output.stat().st_size} bytes, {len(frames)} frames)")


if __name__ == "__main__":
    main()
