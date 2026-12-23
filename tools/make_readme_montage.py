#!/usr/bin/env python3
"""Cut the README montage from the committed demo captures in docs/media.

The montage renders nothing new: every shot is a stretch of a capture that is
already in the repository, cropped, sometimes sped up, and labelled. Captures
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


SHOTS = (
    Shot("uav-race.gif", 16.5, 2.2),
    Shot("unitree-g1-robosim-native-backflip.gif", 0.35, 1.6, "G1 backflip, no assist forces",
         crop=(0, 180, 720, 405)),
    Shot("showcase-go2-door.gif", 1.9, 1.5, "Go2 turns a door knob"),
    Shot("showcase-go2-door.gif", 4.3, 1.6, "... and walks through on its own LiDAR"),
    Shot("house-mobile-manipulation.gif", 0.0, 2.2, "Pick and place in a captured 3DGS room", 1.3),
    Shot("car-race.gif", 7.6, 1.6, "Racing at the tire limit"),
    Shot("visual-slam-replicacad-tsdf.mp4", 3.0, 2.2, "Visual SLAM explores and maps an apartment", 5.0),
    Shot("go2-mid360-explore-chase.gif", 5.0, 2.0, "Go2 explores with a simulated Livox Mid-360", 1.5),
    Shot("kick-physical-g1.gif", 1.35, 1.8, "Kicked, and still standing", crop=(170, 90, 590, 332)),
    Shot("showcase-openarm.gif", 2.0, 1.9, "OpenArm: two-handed handoff", 1.6, crop=(150, 60, 720, 405)),
    Shot("warehouse-fleet.gif", 5.0, 2.0, "Forty robots, one warehouse", 2.0, crop=(250, 180, 640, 360)),
    Shot("plateau-gnss-suburb-golden-hour.gif", 0.5, 2.0, "GNSS signals ray-traced against buildings", 1.5,
         crop=(48, 0, 592, 333)),
)
WALL = (
    Shot("showcase-factory.gif", 0.0, 2.8),
    Shot("lifelong-slam.gif", 4.0, 2.8, speed=2.0),
    Shot("g1-sim2sim.gif", 3.0, 2.8, crop=(160, 90, 720, 405)),
    Shot("warehouse-logistics.gif", 0.0, 2.8, speed=2.0),
    Shot("uav-race.gif", 13.2, 2.8),
    Shot("showcase-nav.gif", 0.0, 2.8, speed=1.5),
    Shot("vehicle-dynamics.gif", 4.0, 2.8, speed=1.8),
    Shot("showcase-uav.gif", 0.0, 2.8, speed=2.0),
    Shot("go2-mid360-explore-chase.gif", 9.0, 2.8),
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


def label(image: Image.Image, text: str) -> None:
    draw = ImageDraw.Draw(image, "RGBA")
    face = font(24)
    x, y = 24, HEIGHT - 60
    draw.rounded_rectangle((x, y, x + draw.textlength(text, face) + 28, y + 40), 6, (10, 14, 20, 205))
    draw.text((x + 14, y + 20), text, font=face, fill="white", anchor="lm")


def title(image: Image.Image) -> Image.Image:
    image = Image.blend(image, Image.new("RGB", image.size, (8, 11, 16)), 0.5)
    draw = ImageDraw.Draw(image)
    draw.text((WIDTH / 2, HEIGHT / 2 - 16), TITLE, font=font(68), fill="white", anchor="mm")
    draw.text((WIDTH / 2, HEIGHT / 2 + 42), TAGLINE, font=font(26), fill=(205, 213, 224), anchor="mm")
    return image


def montage() -> list[Image.Image]:
    result = []
    for index, shot in enumerate(SHOTS):
        for frame in frames(shot, WIDTH, HEIGHT):
            if index == 0:
                frame = title(frame)
            else:
                label(frame, shot.label)
            result.append(frame)
    width, height = WIDTH // 3, HEIGHT // 3
    tiles = [frames(shot, width, height) for shot in WALL]
    for step in range(len(tiles[0])):
        wall = Image.new("RGB", (WIDTH, HEIGHT))
        for index, tile in enumerate(tiles):
            wall.paste(tile[step], (index % 3 * width, index // 3 * height))
        result.append(title(wall) if step >= FPS else wall)
    return result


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
           ["-vf", "fps=12.5,scale=800:-2:flags=lanczos", "-c:v", "libwebp_anim", "-quality", "62",
            "-compression_level", "4", "-loop", "0"])
    images[-1].save(out / "rne-montage.png", optimize=True)


if __name__ == "__main__":
    main()
