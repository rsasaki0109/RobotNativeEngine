"""Generate the apartment from scratch. Run after build.sh, with numpy and node available."""

from math import cos, sin, pi
import json
import subprocess
from pathlib import Path

import numpy as np

from mesh import Model, png, grid

signs = (-1, 1)


def grain(x, y):
    q = y + 2 * np.sin(0.07 * x + 0.05 * y) + 1.3 * np.sin(0.023 * x + 0.13 * y)
    return 5 * np.sin(0.42 * q) + 4 * np.cos(0.95 * q + np.sin(0.12 * q)) + 3 * np.sin(2.7 * q)


def parquet(scene, rng):
    # Stagger quarter-sawn planks. In the kitchen, honed limestone with narrow grout.
    y, x = np.mgrid[0:1260, 0:1540] / 140 - 0.5
    row = np.floor(y / 0.176).astype(int)
    u = x + rng.uniform(0, 1.65, 60)[row]
    boards = rng.normal(0, 7, (60, 10))[row, np.floor(u / 1.65).astype(int)]
    shade = boards + grain(u * 90, y * 160) + rng.normal(0, 2, x.shape)
    shade -= np.where((y % 0.176 < 0.006) | (u % 1.65 < 0.005), 36, 0)
    tile = (x >= 5) & (y >= 4)
    shade[tile] = np.where(((x[tile] - 5) % 0.5 < 0.009) | ((y[tile] - 4) % 0.5 < 0.009), -32, 0)
    shade[tile] += rng.normal(0, 3, tile.sum())
    # Bake soft occlusion only for fixed objects, in their initial world poses.
    ao = np.ones_like(x)
    for index, body in enumerate(scene["bodies"]):
        if body["dynamic"] or body["name"] == "floor":
            continue
        X, Y, _, _, _, s, _ = scene["poses"][index * 7 : index * 7 + 7]
        for part in body["parts"]:
            dx, dy, z = part["pos"]
            if part["kind"] == "ball":
                continue
            a, b, *h = part["size"]
            circle = part["kind"] == "cylinder"
            if z - (b if circle else h[0]) > 0.05:
                continue
            if circle:
                b = a
            if s > 0.5:
                a, b, dx, dy = b, a, -dy, dx
            dist = np.hypot(np.maximum(abs(x - X - dx) - a, 0), np.maximum(abs(y - Y - dy) - b, 0))
            ao = np.minimum(ao, 1 - 0.28 * np.exp(-dist / 0.09) - 0.23 * np.exp(-dist / 0.018))
    shade = np.round(shade / 3) * 3
    color = np.where(tile[:, :, None], [178, 168, 150], [159, 127, 96])
    return png(np.clip((color + shade[:, :, None]) * ao[:, :, None], 0, 255))


def finishes(scene, rng):
    v, u = np.mgrid[0:128, 0:256]
    textures = {
        "floor": parquet(scene, rng),
        "wood": png(226 + 1.8 * grain(u, v) + rng.normal(0, 3, u.shape)),
    }
    # Crossthreads and a twill diagonal. Keep enough contrast to survive mipmaps.
    textures["twill"] = png(
        234
        + 8 * np.sin(u * 1.57)
        + 6 * np.sin(v * 1.57)
        + 6 * np.sin((u + v) * 0.39)
        + rng.normal(0, 5, u.shape)
    )
    sash = u + 0.48 * v
    textures["reflection"] = png(
        90
        + 0.47 * u
        + 0.25 * v
        + np.where(((sash > 155) & (sash < 202)) | ((sash > 212) & (sash < 225)), 36, 0)
    )
    return textures


def finish(name, color, rough=0.62, metal=0, texture=None):
    return name, color, rough, metal, texture


floor = finish("Oak and limestone", "faf8f6", 0.69, texture="floor")
walnut = finish("Walnut", "805337", 0.51, texture="wood")
oak = finish("Honey oak", "be8554", 0.43, texture="wood")
ash = finish("Ash", "dba875", 0.48, texture="wood")
dark = finish("Smoked oak", "503327", 0.62, texture="wood")
linen = finish("Linen", "e8ded1", 0.95, texture="twill")
cream = finish("Ivory", "f2eadc", 0.46)
wall = finish("Plaster", "ddd7c9", 0.94)
slate = finish("Denim", "48617b", 0.94, texture="twill")
blue = finish("Chambray", "607f9b", 0.95, texture="twill")
sea = finish("Sage", "63958e", 0.88, texture="twill")
gold = finish("Ochre", "d9943f", 0.84, texture="twill")
red = finish("Brick", "ad5341", 0.82)
brass = finish("Brass", "dfaa63", 0.32, 0.48)
silver = finish("Brushed steel", "b7c1c8", 0.34, 0.42)
grey = finish("Pewter", "707e8a", 0.39, 0.34)
black = finish("Graphite", "26303b", 0.48, 0.16)
rubber = finish("Rubber", "171d23", 0.88)
screen = finish("Smoked screen", "48596c", 0.27, 0.15, "reflection")
glass = finish("Glass", "142432", 0.17, 0.24)
white = finish("Porcelain", "edf0f3", 0.32, 0.09)
orange = finish("Tangerine", "ff8417", 0.36, 0.08)
led = finish("Indicator", "42f6d4", 0.25)


def shell(textures, bodies):
    model = Model(textures)
    model.box(floor, 5000, 4000, -50, 11000, 9000, 100)
    model.save("floor")
    model = Model(textures)
    for i, part in enumerate(bodies["walls"]):
        x, y, _ = np.array(part["pos"]) * 1000
        a, b, _ = np.array(part["size"]) * 1000
        half = round(max(a, b))
        # Butt walls together. Keep casing on the open ends of the partitions.
        start, end = -half, half
        if i in (2, 3, 4, 7):
            start += 100
        if i in (2, 3, 6, 8):
            end -= 100
        left = i in (5, 6, 8)
        right = i in (4, 5, 7)
        with model.at(x, y, yaw=90 if a < b else 0):
            length = end - start
            mid = (start + end) / 2
            model.box(wall, mid, 0, 495, length, 100, 990, 2)
            model.box(cream, mid, 0, 995, length, 100, 10, 2)
            for side in signs:
                # Break the skirting at T-junctions and behind the bookcase.
                spans = [(start + 10, end - 10)]
                if i == 0 and side > 0:
                    spans = [(-4940, -60), (60, 4940)]
                if i == 1 and side < 0:
                    spans = [(-4940, -4300), (-3300, -60), (60, 4940)]
                if i == 3 and side > 0:
                    spans = [(-3940, -60), (60, 3940)]
                if i == 5 and side < 0:
                    spans = [(-1440, -60), (60, 1440)]
                for lo, hi in spans:
                    model.box(cream, (lo + hi) / 2, side * 55, 40, hi - lo, 10, 80, 2)
                if (side < 0 and left) or (side > 0 and right):
                    p = start if side < 0 else end
                    model.box(oak, p + side * 5, 0, 500, 10, 124, 1000, 2)
                    for k in signs:
                        model.box(oak, p - side * 21, k * 56, 540, 42, 12, 900, 2)
    model.save("walls")


def plinth(model, x, y, w, d, h=16):
    model.box(dark, x, y, h * 0.75, w - 16, d - 16, h * 0.5, 2)
    for i in signs:
        for j in signs:
            model.box(brass, x + i * (w / 2 - 38), y + j * (d / 2 - 38), h / 4, 50, 50, h / 2, 2)


def drawers(model, x, y, z, w, h, n):
    for i in range(n):
        mid = z + h * (i + 0.5) / n
        model.box(walnut, x, y - 6, mid, w - 6, 12, h / n - 5, 4)
        model.box(brass, x, y - 15, mid + 15, min(w * 0.36, 155), 6, 10, 2)


def living(textures, rng):
    model = Model(textures)
    plinth(model, 520, 3600, 840, 2400)
    model.box(slate, 520, 3600, 150, 840, 1998, 268, 18, 3)
    model.box(slate, 162, 3600, 592, 124, 1998, 616, 18, 3)
    for i in range(3):
        y = 3600 + 666 * (i - 1)
        model.box(blue, 582, y, 362, 716, 663, 156, 24, 4)
        # Topstitch the front and add a contrasting lumbar panel on each end.
        model.box(slate, 941, y, 393, 2, 594, 4)
        model.box(slate, 941, y, 332, 2, 594, 4)
        if i == 1:
            model.box(blue, 285, y, 670, 122, 663, 460, 24, 4)
        else:
            model.box(blue, 247, y, 670, 46, 663, 460, 18, 3)
            model.box(blue, 308, y, 805, 76, 663, 190, 20, 3)
            model.box(gold if i == 0 else sea, 313, y, 575, 86, 656, 267, 20, 4)
            for k in signs:
                for off in [198, 216, 225]:
                    model.box(linen, 357, y + k * off, 575, 2, 6, 189)
    for y in [2500, 4700]:
        model.box(slate, 520, y, 308, 840, 200, 584, 24, 3)
    model.save("sofa")
    model = Model(textures)
    model.drum(dark, 550, 5400, 12, 245, 24, 4, count=64)
    model.drum(walnut, 550, 5400, 275, 236, 502, 6, count=64)
    for i in range(56):
        with model.at(550, 5400, yaw=i * 360 / 56):
            model.box(oak, 241, 0, 275, 10, 16, 502, 3)
    model.drum(brass, 550, 5400, 529, 242, 6, 1, count=64)
    model.drum(oak, 550, 5400, 546, 250, 28, 6, count=64)
    model.save("side_table")
    model = Model(textures)
    plinth(model, 1200, 7780, 1000, 340)
    for x in (716, 1684):
        model.box(walnut, x, 7780, 794, 32, 340, 1556, 4)
    model.box(dark, 1200, 7940, 794, 936, 20, 1556)
    model.box(walnut, 1200, 7780, 1586, 1000, 340, 28, 4)
    for row in range(5):
        z = 16 + row * 312
        model.box(walnut, 1200, 7770, z + 11, 936, 320, 22, 3)
        x = 733
        if row in (0, 3):
            # A small stack of folios laid on their sides.
            for i, m in enumerate([sea, linen, red, blue, dark, slate]):
                model.box(m, 875, 7743, z + 45 + i * 46, 282, 258, 46, 3)
                model.box(brass, 782, 7613, z + 45 + i * 46, 3, 2, 36)
            x = 1018
        while x < 1667:
            w = min(int(rng.integers(26, 78)), 1667 - x)
            if 1667 - x - w < 20:
                w = 1667 - x
            h = int(rng.integers(266, 289))
            y = int(rng.integers(7611, 7617))
            model.box(
                [red, slate, sea, linen, gold, dark, blue][rng.integers(7)],
                x + w / 2,
                y + 128,
                z + 22 + h / 2,
                w - 1,
                256,
                h,
                1 if w > 3 else 0,
            )
            if w > 42 and x % 3:
                model.box(linen, x + w / 2, y - 0.5, z + h - 52, w - 14, 1, 40)
            for k in (30, 45, h - 24):
                model.box(brass, x + w / 2, y - 0.5, z + 22 + k, max(1, w - 4), 1, 4)
            x += w + 2
    model.save("bookshelf")
    model = Model(textures)
    with model.at(4700, 3600, yaw=-90):
        plinth(model, 0, 0, 1600, 400)
        model.box(dark, 0, 6, 242, 1600, 388, 452, 5)
        drawers(model, 0, -188, 18, 526, 448, 2)
        for side in signs:
            for index in range(18):
                model.box(walnut, 528 * side + (index - 8.5) * 29, -194, 242, 22, 12, 440, 3)
            model.box(brass, 310.5 * side, -204, 244, 9, 8, 96, 2)
        model.box(walnut, 0, 0, 484, 1600, 400, 32, 5)
        model.box(black, 0, 50, 863, 1200, 60, 674, 9, 2)
        model.box(grey, 0, 50, 513, 356, 60, 26, 6)
        model.box(screen, 0, 19, 866, 1176, 2, 642)
        model.box(led, 538, 19, 535, 16, 2, 3)
    model.save("tv_stand")


def tables(textures, bodies, surfaces):
    for top in surfaces:
        model = Model(textures)
        name = top["name"]
        lo, hi = np.array(top["min"]) * 1000, np.array(top["max"]) * 1000
        x, y = (lo + hi) / 2
        w, d = hi - lo
        h = round(top["height_m"] * 1000) - 40
        model.box(oak, x, y, h + 20, w, d, 40, 5, 2)
        if name == "dining table":
            for leg in bodies[name][1:]:
                a, b, _ = np.array(leg["pos"]) * 1000
                model.drum(black, a, b, 10, 23, 20, 2)
                model.drum(walnut, a, b, h / 2, 22, h - 40, 2, r2=27)
                model.drum(brass, a, b, h - 10, 28, 20, 2)
        else:
            w, d = w - 120, d - 120
            plinth(model, x, y, w, d)
            model.box(dark, x, y + 6, h / 2 + 8, w, d - 12, h - 16, 5)
            if h < 400:
                drawers(model, x, y - d / 2 + 12, 16, w, h - 16, 2)
                for side in signs:
                    model.box(
                        walnut, x + side * (w / 2 + 3), y + 6, h / 2 + 8, 6, d - 32, h - 36, 2
                    )
                    for k in signs:
                        model.drum(
                            brass,
                            x + side * (w / 2 + 7),
                            y + 6 + k * (d / 2 - 58),
                            h - 55,
                            7,
                            2,
                            axis=0,
                            count=8,
                        )
            else:
                for s in signs:
                    drawers(model, x + s * w / 4, y - d / 2 + 12, 16, w / 2, h - 16, 3)
        model.save(name.replace(" ", "_"))
    model = Model(textures)
    for i in signs:
        for j in signs:
            x, y = i * 180, j * 180
            model.drum(brass, x, y, 10, 14, 20, 2)
            model.drum(walnut, x, y, 225, 12, 410, 2, r2=18)
    model.box(walnut, 0, 0, 442, 420, 420, 24, 8, 2)
    model.box(oak, 0, 0, 462, 416, 416, 16, 6, 2)
    for i in signs:
        model.box(walnut, i * 194, -200, 690, 32, 40, 440, 6)
    for i in range(5):
        model.box(oak, 0, -200, 514 + i * 88, 356, 34, 84, 6)
    model.save("chair")


def bedroom(textures):
    model = Model(textures)
    plinth(model, 8950, 1000, 1900, 1500)
    model.box(walnut, 8950, 1000, 108, 1900, 1500, 184, 12)
    model.box(walnut, 9850, 1000, 550, 100, 1500, 700, 12)
    model.box(linen, 8900, 1000, 308, 1800, 1500, 216, 23, 3)
    model.box(cream, 8640, 1000, 458, 1280, 1504, 84, 25, 3)
    model.box(sea, 8350, 1000, 509, 438, 1450, 18, 8, 2)
    for x in [8182, 8202, 8498, 8518]:
        model.box(linen, x, 1000, 518.5, 9, 1434, 1)
    model.box(linen, 9170, 1000, 509, 160, 1450, 18, 8, 2)
    for y in (630, 1370):
        model.box(ash, 9794, y, 699, 12, 721, 334, 5, 2)
    for y in (630, 1370):
        model.box(linen, 9540, y, 466, 518, 738, 100, 23, 3)
    model.save("bed")
    model = Model(textures)
    plinth(model, 5750, 400, 1200, 600)
    model.box(dark, 5750, 388, 947, 1200, 576, 1862, 6)
    model.box(oak, 5750, 400, 1889, 1200, 600, 22, 5)
    for i in signs:
        x = 5750 + i * 300
        model.box(oak, x, 688, 948, 588, 24, 1856, 6)
        for j in signs:
            model.box(ash, x + 256 * j, 703, 948, 20, 6, 1752, 2)
            model.box(ash, x, 703, 948 + 866 * j, 492, 6, 20, 2)
        model.box(black, 5750 + i * 77, 706, 980, 24, 12, 304, 3)
        model.box(brass, 5750 + i * 77, 715, 980, 12, 6, 237, 2)
    model.save("wardrobe")


def kitchen(textures):
    model = Model(textures)
    # A removable end bay at the overlap of the two fixed colliders.
    # The installed fridge takes its place, leaving the narrow return behind it.
    bay = finish("End bay", "e8ded1", 0.48)
    model.box(bay, 9325, 7575, 450, 350, 550, 900, 4)
    model.box(cream, 9325, 7875, 450, 350, 50, 900, 4)
    plinth(model, 7525, 7600, 3250, 600)
    model.box(wall, 7525, 7616, 436, 3250, 568, 840, 4)
    for i in range(6):
        x = 6200 + i * 600
        if i == 5:
            model.box(cream, 9025, 7318, 436, 244, 28, 834, 4)
            model.box(grey, 8965, 7297, 690, 14, 14, 170, 3)
            continue
        if i in (1, 2):
            for s in signs:
                model.box(cream, x + s * 150, 7318, 436, 294, 28, 834, 4)
                model.box(grey, x + s * 42, 7297, 690, 14, 14, 170, 3)
            continue
        for j in range(3):
            z = 156 + 280 * j
            model.box(cream, x, 7318, z, 594, 28, 274, 4)
            model.box(grey, x, 7297, z + 80, 210, 14, 14, 3)
    # A shallow drop-in basin. The worktop is still within 20 mm of the sensor plane.
    model.box(cream, 7525, 7600, 868, 3250, 600, 24, 3)
    model.box(cream, 6090, 7600, 890, 380, 600, 20, 3)
    model.box(cream, 8085, 7600, 890, 2130, 600, 20, 3)
    for y in (7337, 7863):
        model.box(cream, 6650, y, 890, 740, 74, 20, 3)
    model.box(glass, 8450, 7600, 904, 682, 506, 8, 3)
    for i in signs:
        for j in signs:
            x, y = 8450 + i * 169, 7600 + j * 118
            model.drum(grey, x, y, 909, 95, 2, count=48)
            model.drum(black, x, y, 911, 90, 2, count=48)
    model.box(grey, 6650, 7600, 881, 740, 452, 2)
    for y in (7390, 7810):
        model.box(silver, 6650, y, 894, 740, 32, 24, 5)
    for x in (6296, 7004):
        model.box(silver, x, 7600, 894, 32, 388, 24, 5)
    model.box(silver, 6700, 7600, 894, 28, 388, 24, 5)
    model.drum(black, 6495, 7690, 884, 36, 4)
    model.drum(silver, 6495, 7690, 887, 26, 2)
    for i in range(7):
        model.box(silver, 6746 + i * 36, 7600, 885, 12, 301, 6, 2)
    model.save("counter")
    model = Model(textures)
    plinth(model, 9500, 7500, 700, 700)
    model.box(grey, 9500, 7525, 905, 700, 650, 1778, 12, 2)
    for z, h in [(308, 570), (1202, 1190)]:
        model.box(silver, 9500, 7175, z, 698, 50, h, 13, 3)
        model.box(black, 9220, 7142, z, 24, 16, min(460, h * 0.6), 6)
    model.save("fridge")


def loose(textures, bodies):
    for name, parts in bodies.items():
        if not name.endswith("cube"):
            continue
        model = Model(textures)
        paint = finish(name, f"{parts[0]['color']:06x}", 0.37)
        model.box(paint, 0, 0, 0, 50, 50, 50, 2, 2)
        model.save(name.replace(" ", "_"))
    model = Model(textures)
    card = finish("Cardboard", "be8c56", 0.92)
    tape = finish("Kraft tape", "dbac70", 0.39)
    model.box(card, 0, 0, -1, 398, 398, 398, 4)
    model.box(tape, 0, 0, 199, 64, 398, 2)
    for j in signs:
        model.box(tape, 0, j * 199.5, 141, 64, 1, 118)
    model.box(linen, 96, -199.5, 74, 89, 1, 118)
    model.save("cardboard_box")


def plant(textures, rng):
    model = Model(textures)
    clay = finish("Terracotta", "a55937", 0.85)
    greens = [
        finish("Leaf " + str(i), c, 0.58)
        for i, c in enumerate(["337348", "589446", "426f38", "6d9c49", "28633c"])
    ]
    with model.at(4550, 7500):
        model.drum(red, 0, 0, 14, 187, 28, 5, count=48)
        model.drum(clay, 0, 0, 181, 165, 306, 7, count=48, r2=179)
        model.drum(linen, 0, 0, 339, 179, 10, 2, count=48)
        model.drum(red, 0, 0, 372, 184, 56, 6, count=48)
        # Clip the crown where it meets the pot.
        t, a = np.meshgrid(
            np.linspace(0, 2 * pi, 49), np.linspace(-np.arcsin(250 / 287), pi / 2 - 0.001, 26)
        )
        n = np.stack((np.cos(a) * np.cos(t), np.cos(a) * np.sin(t), np.sin(a)), axis=-1)
        model.add(greens[4], 287 * n + [0, 0, 650], n, grid(*t.shape))
        # Folded blades around whorls of diminishing radius.
        for row, n in enumerate([21, 24, 27, 29, 24, 20, 16, 11, 6]):
            offset = rng.uniform(0, 360)
            for j in range(n):
                with model.at(z=650, yaw=offset + 360 * j / n):
                    u, t = np.meshgrid(np.linspace(-1, 1, 5), np.linspace(0, 1, 8))
                    a = -0.97 + row * 0.28 + rng.uniform(0.24, 0.28) * t
                    b = (u * (0.065 + 0.89 * np.sin(t * pi) ** 0.81) + 0.21 * (t - 0.5)) * (pi / n)
                    radius = 286 + 17 * t + 9 * np.sin(t * pi) + rng.uniform(5, 10) * abs(u) * t
                    radial = np.stack(
                        (np.cos(a) * np.cos(b), np.cos(a) * np.sin(b), np.sin(a)), axis=-1
                    )
                    p = radius[:, :, None] * radial
                    f = grid(*u.shape)
                    # Fold each face along its actual facet normal.
                    tri = p.reshape(-1, 3)[f]
                    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
                    normals /= np.linalg.norm(normals, axis=1)[:, None]
                    shade = rng.integers(0, len(greens) - 1)
                    left = (np.arange(len(f)) % 8) < 4
                    for mask, color in [(left, greens[shade]), (~left, greens[shade + 1])]:
                        model.add(
                            color,
                            tri[mask],
                            np.repeat(normals[mask], 3, axis=0),
                            np.arange(tri[mask].size // 3),
                        )
    model.save("plant")


def bolts(model, r, y, n, size=3):
    for i in range(n):
        a = 2 * pi * i / n
        model.drum(silver, r * cos(a), y, r * sin(a), size, 2, axis=1, count=6)


def robot(textures):
    model = Model(textures)
    model.box(black, 0, 0, -36, 480, 380, 28, 11, 2)
    model.box(orange, 0, 0, -20, 476, 376, 4, 1)
    model.box(white, 0, 0, 10, 480, 380, 56, 17, 3)
    model.box(black, 0, 0, 48, 490, 390, 20, 9, 2)
    for i in signs:
        # Ball casters and their retaining collars.
        with model.at(i * 180, 0, -90):
            model.drum(black, 0, 0, 32, 36, 16, 4)
            t, a = np.meshgrid(np.linspace(0, 2 * pi, 25), np.linspace(-pi / 2 + 0.01, 0.668, 12))
            n = np.stack((np.cos(a) * np.cos(t), np.cos(a) * np.sin(t), np.sin(a)), axis=-1)
            model.add(grey, 39 * n, n, grid(*t.shape))
        for j in signs:
            model.drum(silver, i * 214, j * 165, 59, 5, 2, count=6)
            for k in range(6):
                model.box(black, i * 240.5, j * (94 + k * 12), 9, 1, 6, 24)
        for s in signs:
            model.box(orange, i * 193, s * 112, 59, 12, 72, 2)
        for j in range(7):
            model.box(grey, -8, i * (102 + j * 9), 59, 104, 4, 2)
        for j in signs:
            model.drum(black, i * 214, j * 165, 60.5, 2, 1, count=6)
    with model.at(-120, 0):
        model.box(black, 0, 0, 101.5, 40, 40, 87, 5)
        model.drum(grey, 0, 0, 149, 45, 8, 2)
        model.drum(glass, 0, 0, 167, 42, 28, 2)
        model.drum(orange, 0, 0, 183, 45, 4, 1)
        model.drum(black, 0, 0, 190, 45, 10, 3)
        model.drum(white, 0, 0, 196, 34, 2)
        model.drum(led, 0, 0, 198, 6, 2)
    with model.at(200, 0, 160):
        model.box(black, 2.5, 0, 0, 35, 120, 40, 8, 3)
        for y in (-40, 0, 40):
            model.drum(silver, 21, y, 0, 13, 2, axis=0)
            model.drum(glass, 23, y, 0, 11, 2, axis=0)
            model.drum(grey, 24.5, y, 0, 5, 1, axis=0)
    for i in range(3):
        model.box([led, orange, grey][i], -240.5, 14 * i - 14, 8, 1, 9, 7)
    model.save("robot_base")
    model = Model(textures)
    model.drum(rubber, 0, 0, 0, 76, 40, 5, axis=1, count=56)
    for i in range(36):
        with model.at(pitch=i * 10):
            model.box(black, 77.94, 0, 0, 3.88, 35, 9, 1)
    model.drum(black, 0, 21, 0, 53, 2, axis=1, count=48)
    model.drum(orange, 0, 23, 0, 48, 2, axis=1, count=48)
    model.drum(grey, 0, 25, 0, 29, 2, axis=1, count=40)
    model.drum(black, 0, 28, 0, 20, 4, 1, axis=1)
    bolts(model, 37, 25, 6, 4)
    model.drum(black, 0, -25, 0, 22, 10, axis=1)
    model.save("robot_wheel")
    model = Model(textures)
    model.drum(black, 0, 0, 21, 70, 26, 5, count=48)
    model.drum(orange, 0, 0, 37, 66, 6, 1, count=48)
    model.box(white, 0, 0, 175, 90, 90, 270, 14, 3)
    for side in signs:
        model.box(black, 0, side * 45.5, 167, 42, 1, 180)
        model.box(orange, 0, side * 46.5, 100, 42, 1, 12)
    # Strain reliefs and a slack power lead down the rear face of the turret.
    for z in (96, 241):
        model.box(black, -48, 0, z, 6, 20, 16, 2)
    t, a = np.meshgrid(np.linspace(0, 2 * pi, 13), np.linspace(0, 1, 25))
    curve = np.stack((-51 - 10 * np.sin(pi * a), 14 * np.sin(2 * pi * a), 96 + 145 * a), axis=-1)
    tangent = np.gradient(curve, axis=0)
    tangent /= np.linalg.norm(tangent, axis=2)[:, :, None]
    u = np.cross(tangent, [0, 1, 0])
    u /= np.linalg.norm(u, axis=2)[:, :, None]
    v = np.cross(tangent, u)
    n = u * np.cos(t)[:, :, None] + v * np.sin(t)[:, :, None]
    model.add(rubber, curve + 3 * n, n, grid(*t.shape))
    model.save("robot_turret")
    for name, length, r, half in [("upper_arm", 400, 45, 35), ("forearm", 350, 40, 28)]:
        model = Model(textures)
        model.drum(black, 0, 0, 0, r, 2 * r, 5, axis=1, count=48)
        for side in signs:
            model.drum(orange, 0, side * (r + 3), 0, r - 4, 6, 2, axis=1, count=48)
            model.drum(black, 0, side * (r + 7), 0, r * 0.59, 2, axis=1)
            model.drum(silver, 0, side * (r + 9), 0, r * 0.37, 2, axis=1)
            bolts(model, r * 0.78, side * (r + 7), 6)
        end = length - 18 if name == "forearm" else length
        model.box(white, (end + r - 12) / 2, 0, 0, end - r - 12, 2 * half, 2 * half, 12, 3)
        model.box(orange, end - 10, 0, 0, 4, half * 1.82, half * 1.82, 1)
        model.box(black, end - 4, 0, 0, 8, half * 1.8, half * 1.8, 3)
        for side in signs:
            model.box(grey, length * 0.52, side * (half + 0.5), 0, length * 0.59, 1, 12)
            for x in (length * 0.28, length * 0.76):
                model.drum(silver, x, side * (half + 2), 0, 4, 2, axis=1, count=6)
        model.save("robot_" + name)
    model = Model(textures)
    model.drum(black, 0, 0, 0, 18, 60, 3, axis=1)
    model.box(black, 28, 0, 0, 20, 60, 60, 8, 2)
    model.drum(silver, 39, 0, 0, 26, 2, axis=0)
    for s in signs:
        model.drum(orange, 0, s * 32, 0, 18, 4, 1, axis=1)
    for s in signs:
        model.drum(black, 0, s * 35, 0, 12, 2, axis=1)
        model.drum(silver, 0, s * 37, 0, 6, 2, axis=1, count=6)
    model.save("robot_wrist")
    model = Model(textures)
    model.box(black, 30, 0, 0, 60, 120, 44, 6, 2)
    for i in signs:
        model.box(grey, 30, 0, i * 23, 32, 90, 2)
        for j in signs:
            model.drum(silver, 30, j * 33, i * 25, 4, 2, count=6)
    model.box(black, 28, 0, 31, 34, 40, 14, 4)
    model.drum(silver, 46, 0, 31, 7, 2, axis=0)
    model.drum(glass, 48, 0, 31, 5, 2, axis=0)
    model.save("robot_hand")
    model = Model(textures)
    model.box(orange, 30, 1, 0, 60, 10, 40, 2, 2)
    for i in range(12):
        model.box(rubber, 2.5 + 5 * i, -5, 0, 4.6, 2, 40)
    for x in (8, 52):
        model.drum(black, x, 7, 0, 4, 2, axis=1, count=6)
    model.save("robot_finger")


def main():
    scene = json.loads(
        subprocess.check_output(["node", Path(__file__).resolve().parents[2] / "tools/scene.cjs"])
    )
    bodies = {b["name"]: b["parts"] for b in scene["bodies"]}
    rng = np.random.default_rng(152)
    textures = finishes(scene, rng)
    shell(textures, bodies)
    living(textures, rng)
    tables(textures, bodies, scene["layout"]["surfaces"])
    bedroom(textures)
    kitchen(textures)
    loose(textures, bodies)
    plant(textures, rng)
    robot(textures)


if __name__ == "__main__":
    main()
