#!/usr/bin/env python3
"""Cut the README montage from the committed demo captures in docs/media.

The montage renders nothing new: every shot is a stretch of a capture that is
already in the repository, cropped, sometimes sped up or slowed, and labelled. The
`takes/` are 960x540 stretches of `--film` runs of examples 129, 166, 167 and
168, sharper than those demos' GIFs. Captures
derived from non-commercial data (KITTI, OverMaps360) are left out on purpose,
so the montage carries no non-commercial restriction.

    python3 tools/make_readme_montage.py

writes docs/media/rne-montage.mp4 (960x540), rne-montage.webp (the animated
image the README embeds) and rne-montage.png (the still for readers who prefer
reduced motion). Needs ffmpeg with libx264 and libwebp, and Pillow.
"""

from __future__ import annotations

import argparse
import subprocess
from dataclasses import dataclass
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

MEDIA = Path(__file__).resolve().parent.parent / "docs" / "media"
WIDTH, HEIGHT = 960, 540
FPS = 20
TITLE = "Robot Native Engine"
TAGLINE = "Deterministic robot simulation in Rust"
FONTS = (
    "/usr/share/fonts/opentype/inter/Inter-Bold.otf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
)


@dataclass(frozen=True)
class Shot:
    """A stretch of one capture; `crop` is (x, y, w, h) in source pixels."""

    source: str
    start_s: float
    length_s: float  # on screen
    label: str = ""
    speed: float = 1.0
    crop: tuple[int, int, int, int] | None = None


# The opening and closing wall: twelve tiles around the title. Each tile starts
# on the first shot of its pair and flips to the second, one tile at a time.
WALL_S = 3.8
WALL_FIRST_FLIP_S = 1.2
WALL_FLIP_EVERY_S = 0.15
WALL = (
    (Shot("takes/loop-race.mp4", 1.0, WALL_S), Shot("showcase-factory.gif", 0.0, WALL_S)),
    (Shot("unitree-g1-robosim-native-backflip.gif", 0.45, WALL_S, crop=(0, 180, 720, 405)),
     Shot("motion-planning.gif", 1.0, WALL_S)),
    (Shot("takes/g1-parkour.mp4", 0.0, WALL_S), Shot("house-mobile-manipulation.gif", 0.0, WALL_S)),
    (Shot("takes/uav-race.mp4", 0.0, WALL_S), Shot("plateau-car.gif", 2.0, WALL_S)),
    (Shot("go2-mid360-explore-chase.gif", 4.0, WALL_S), Shot("unitree-g1-cloth.gif", 0.0, WALL_S)),
    (Shot("visual-slam-replicacad-tsdf.mp4", 3.0, WALL_S, speed=4.0),
     Shot("warehouse-relay.gif", 1.0, WALL_S, speed=2.0)),
    (Shot("takes/dog-and-humanoid.mp4", 0.0, WALL_S),
     Shot("lifelong-slam.gif", 2.0, WALL_S, speed=2.0)),
    (Shot("plateau-gnss-shibuya.gif", 2.0, WALL_S, speed=2.0, crop=(0, 85, 400, 225)),
     Shot("g1-drawers.gif", 15.0, WALL_S, crop=(104, 0, 368, 207))),
    (Shot("warehouse-fleet.gif", 5.0, WALL_S, speed=2.0, crop=(250, 180, 640, 360)),
     Shot("go2-jump.gif", 0.3, WALL_S, crop=(0, 160, 560, 315))),
    (Shot("kick-physical-go2.gif", 0.9, WALL_S, crop=(170, 90, 590, 332)),
     Shot("showcase-uav.gif", 0.0, WALL_S, speed=2.0)),
    (Shot("showcase-openarm.gif", 0.5, WALL_S, speed=1.5, crop=(230, 90, 560, 315)),
     Shot("car-race.gif", 7.6, WALL_S)),
    (Shot("visual-slam-aerial-map-3d.mp4", 14.0, WALL_S, speed=4.0, crop=(0, 60, 940, 529)),
     Shot("warehouse-logistics.gif", 0.0, WALL_S, speed=2.0)),
)

# Between the walls: single shots, and groups of four that fill the screen.
BODY: tuple[Shot | tuple[Shot, Shot, Shot, Shot], ...] = (
    Shot("takes/loop-race.mp4", 0.8, 2.4, "Upside down, held on by speed", 1.2),
    Shot("takes/g1-parkour.mp4", 1.0, 1.2, "G1 parkour, by its motors alone"),
    Shot("takes/g1-parkour.mp4", 4.1, 1.2, "... over the gap"),
    Shot("takes/g1-parkour.mp4", 6.6, 1.1, "... and down again"),
    Shot("takes/g1-vault.mp4", 0.28, 1.9, "... and over a wall on its hands (slowed)", 0.6),
    Shot("takes/uav-race.mp4", 2.3, 1.6, "A racing drone clips a turning bar"),
    Shot("takes/loop-race.mp4", 5.6, 1.2, "A sliding block, knocked off its mount"),
    Shot("unitree-g1-robosim-native-backflip.gif", 0.55, 1.1, "G1 backflip, no assist forces",
         crop=(0, 180, 720, 405)),
    Shot("takes/dog-and-humanoid.mp4", 0.2, 1.5, "The G1 opens the gate for the dog", 1.8),
    Shot("takes/dog-and-humanoid.mp4", 5.7, 1.5, "The dog's plate raises posts for the G1", 1.5),
    Shot("takes/dog-and-humanoid.mp4", 9.2, 1.2, "... and holds them while it crosses", 1.5),
    Shot("showcase-go2-door.gif", 2.4, 0.9, "Go2 turns a door knob"),
    Shot("showcase-go2-door.gif", 4.6, 1.0, "... and walks through on its own LiDAR"),
    (
        Shot("house-mobile-manipulation.gif", 0.3, 2.2, "3DGS room", 1.3),
        Shot("showcase-openarm.gif", 1.9, 2.2, "OpenArm handoff", 1.5, (230, 90, 560, 315)),
        Shot("g1-drawers.gif", 14.6, 2.2, "A roll out of a drawer", 2.0, (104, 0, 368, 207)),
        Shot("unitree-g1-cloth.gif", 0.5, 2.2, "Cloth", 1.5),
    ),
    Shot("visual-slam-replicacad-tsdf.mp4", 5.0, 1.3, "Visual SLAM maps an apartment", 6.0),
    Shot("kick-physical-g1.gif", 1.55, 1.2, "Kicked, and still standing", crop=(170, 90, 590, 332)),
    (
        Shot("warehouse-fleet.gif", 5.0, 2.2, "Forty robots", 2.0, (250, 180, 640, 360)),
        Shot("warehouse-logistics.gif", 0.5, 2.2, "Across floors", 2.0),
        Shot("showcase-nav.gif", 0.5, 2.2, "Shared aisle", 1.5),
        Shot("showcase-factory.gif", 0.0, 2.2, "Inspection", 1.5),
    ),
    Shot("plateau-gnss-suburb-golden-hour.gif", 1.5, 1.2, "GNSS signals ray-traced against buildings", 1.5,
         crop=(48, 0, 592, 333)),
    Shot("visual-slam-aerial-map-3d.mp4", 15.0, 1.2, "Three drones, one map", 5.0, (0, 60, 940, 529)),
)


def font(size: int) -> ImageFont.FreeTypeFont:
    for path in FONTS:
        if Path(path).is_file():
            return ImageFont.truetype(path, size)
    raise SystemExit(f"none of these fonts is installed: {', '.join(FONTS)}")


def frames(shot: Shot, width: int, height: int) -> list[Image.Image]:
    crop = "crop={2}:{3}:{0}:{1},".format(*shot.crop) if shot.crop else ""
    count = round(shot.length_s * FPS)
    chain = (
        f"trim=start={shot.start_s},setpts=(PTS-STARTPTS)/{shot.speed},fps={FPS},{crop}"
        f"scale={width}:{height}:force_original_aspect_ratio=increase:flags=lanczos,"
        f"crop={width}:{height},format=rgb24"
    )
    raw = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(MEDIA / shot.source), "-vf", chain,
         "-frames:v", str(count), "-f", "rawvideo", "-"],
        check=True, stdout=subprocess.PIPE,
    ).stdout
    size = width * height * 3
    if len(raw) != count * size:
        raise SystemExit(f"{shot.source}: wanted {count} frames, got {len(raw) / size:g}")
    return [Image.frombytes("RGB", (width, height), raw[i * size:(i + 1) * size]) for i in range(count)]


def label(image: Image.Image, text: str, x: int, y: int, size: int) -> None:
    """Draws `text` on a dark tag whose bottom left corner is at (x, y)."""
    draw = ImageDraw.Draw(image, "RGBA")
    face = font(size)
    top = y - round(size * 1.7)
    draw.rounded_rectangle((x, top, x + draw.textlength(text, face) + size * 1.2, y), 6, (10, 14, 20, 205))
    draw.text((x + size * 0.6, (top + y) / 2), text, font=face, fill="white", anchor="lm")


def wall() -> list[Image.Image]:
    width, height = WIDTH // 4, HEIGHT // 4
    # Clockwise around the title, in the order of WALL.
    cells = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2), (3, 3), (2, 3), (1, 3), (0, 3), (0, 2), (0, 1)]
    tiles = [[frames(shot, width, height) for shot in pair] for pair in WALL]
    flips = [
        round((WALL_FIRST_FLIP_S + order * WALL_FLIP_EVERY_S) * FPS)
        for order in (index * 5 % len(WALL) for index in range(len(WALL)))
    ]
    result = []
    for step in range(round(WALL_S * FPS)):
        image = Image.new("RGB", (WIDTH, HEIGHT), (8, 11, 16))
        for (column, row), pair, flip in zip(cells, tiles, flips, strict=True):
            image.paste(pair[step >= flip][step], (column * width, row * height))
        draw = ImageDraw.Draw(image)
        draw.text((WIDTH / 2, HEIGHT / 2 - 14), TITLE, font=font(44), fill="white", anchor="mm")
        draw.text((WIDTH / 2, HEIGHT / 2 + 28), TAGLINE, font=font(21), fill=(205, 213, 224), anchor="mm")
        result.append(image)
    return result


def quad(shots: tuple[Shot, ...]) -> list[Image.Image]:
    width, height = WIDTH // 2, HEIGHT // 2
    result = []
    for tiles in zip(*(frames(shot, width, height) for shot in shots), strict=True):
        image = Image.new("RGB", (WIDTH, HEIGHT))
        for index, (tile, shot) in enumerate(zip(tiles, shots, strict=True)):
            x, y = index % 2 * width, index // 2 * height
            image.paste(tile, (x, y))
            label(image, shot.label, x + 14, y + height - 14, 20)
        result.append(image)
    return result


def montage() -> list[Image.Image]:
    result = wall()
    opening = list(result)
    for entry in BODY:
        if isinstance(entry, Shot):
            for frame in frames(entry, WIDTH, HEIGHT):
                label(frame, entry.label, 24, HEIGHT - 20, 24)
                result.append(frame)
        else:
            result.extend(quad(entry))
    # Close on the second half of the wall, so the loop returns to its start.
    return result + opening[len(opening) // 2:]


def encode(images: list[Image.Image], output: Path, options: list[str]) -> None:
    process = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "-", *options, str(output)],
        stdin=subprocess.PIPE,
    )
    assert process.stdin is not None
    for image in images:
        process.stdin.write(image.tobytes())
    process.stdin.close()
    if process.wait():
        raise SystemExit(f"ffmpeg failed on {output}")
    print(f"{output}: {output.stat().st_size} bytes")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", type=Path, default=MEDIA, help="output directory")
    out = parser.parse_args().out
    images = montage()
    print(f"{len(images)} frames, {len(images) / FPS:g} s")
    encode(images, out / "rne-montage.mp4",
           ["-c:v", "libx264", "-crf", "21", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    encode(images, out / "rne-montage.webp",
           ["-vf", "fps=12.5,scale=800:-2:flags=lanczos", "-c:v", "libwebp_anim", "-quality", "54",
            "-compression_level", "4", "-loop", "0"])
    images[0].save(out / "rne-montage.png", optimize=True)


if __name__ == "__main__":
    main()
