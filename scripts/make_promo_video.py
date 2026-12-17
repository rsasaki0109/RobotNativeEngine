#!/usr/bin/env python3
"""Cuts the committed GIFs into a promotional MP4 with captions.

A title card, then each GIF (sped up where it is long) or still on a dark
1280x720 frame with its caption in a band below the picture (so it never
covers the GIF's own labels), then a closing card. `--preset rne` (the
default) is the README showcase; `--preset plateau` is example 152, real
Tokyo streets from open data checked against a real drive:

    python3 scripts/make_promo_video.py docs/media target/rne-promo.mp4
    python3 scripts/make_promo_video.py docs/media target/plateau-promo.mp4 --preset plateau

`--skip kitti-splat-hero` leaves out the KITTI banner, whose data is
CC BY-NC-SA 3.0 (non-commercial); see docs/README_SHOWCASE.md. Needs ffmpeg
(with libx264) and Pillow. The video is not committed: it is about 17 MB and
rebuilds from the committed GIFs in a minute.
"""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

WIDTH, HEIGHT, FPS = 1280, 720, 30
# Height of the caption band under the picture, pixels.
BAND = 120
BACKGROUND = (14, 17, 23)
ACCENT = (255, 140, 40)
CARD_S = 3.5
OUTRO_S = 4.0
FONTS = {
    "bold": [
        "/usr/share/fonts/opentype/inter/Inter-Bold.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
    ],
    "regular": [
        "/usr/share/fonts/opentype/inter/Inter-Regular.otf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ],
}
# (GIF in the media directory, speed-up, caption, subcaption), in the
# README's order. A PNG name is a still, shown for STILL_S.
STILL_S = 4.0
CLIPS = [
    ("kitti-splat-hero", 2.0, "Real street, rebuilt as a driving simulator",
     "KITTI drive as 3D Gaussian Splatting from LiDAR SLAM poses"),
    ("house-mobile-manipulation", 1.0, "Mobile manipulation in a real indoor scan",
     "Grasp, lift, carry and place with live wrist RGB-D"),
    ("showcase-openarm", 1.0, "OpenArm v2 bimanual control",
     "Pick, hand off and place, gated on real fingertip contact"),
    ("showcase-factory", 1.2, "Humanoid factory inspection",
     "Unitree G1 touches each part the conveyor brings"),
    ("showcase-go2-door", 1.0, "Go2 opens a door",
     "Steering only on its own Livox Mid-360 localization"),
    ("showcase-uav", 1.6, "RGB-D flight over PLATEAU Tokyo",
     "Onboard camera and depth over a real city model"),
    ("kick-comparison", 1.0, "Push recovery", "Go2 and G1 take the same kicks"),
    ("g1-sim2sim", 1.4, "Sim-to-sim policy transfer",
     "The same G1 walking policy in RNE and in MuJoCo"),
    ("gnss-lidar-navigation-3d", 2.6, "GNSS + LiDAR navigation in Nishi-Shinjuku",
     "Ray-traced multipath and RTK on PLATEAU buildings"),
    ("urbannav-lidar-sim2real", 1.5, "Sim2real: real LiDAR against the simulation",
     "UrbanNav Tokyo scans and RNE's model along the same beams"),
    ("showcase-nav", 1.0, "Office AGV among people and carts",
     "LiDAR tracking and costmap navigation"),
    ("lifelong-slam", 1.8, "Lifelong SLAM",
     "A warehouse mapped on four days as the pallets move"),
    ("car-race", 2.0, "Vehicle dynamics on a circuit",
     "Tire-limited cars racing under one controller"),
    ("uav-race", 2.4, "Drone racing at night", "Quads fly a course of LED gates"),
]
# Example 152, as a story: the city, the signals, the hard places, and the
# check against a real drive.
PLATEAU_CLIPS = [
    ("plateau-gnss-shibuya", 1.5, "Shibuya at rush hour, in the rain",
     "PLATEAU's city, crowds and traffic; ray-traced GNSS and 3D LiDAR"),
    ("plateau-gnss-shinjuku", 1.8, "Among the Nishi-Shinjuku towers",
     "Signals reflect off the facades; RTK comes from libgnss++"),
    ("plateau-gnss-shibuya-sky.png", 1.0, "What the antenna sees",
     "Satellites in line of sight along the route, from the 3D city"),
    ("plateau-shinjuku-aliasing.png", 1.0, "Where a LiDAR map can be fooled",
     "Places on the route that look like somewhere else"),
    ("plateau-gnss-suburb-promo", 1.8, "When the city runs out",
     "Across open fields, only GNSS holds the robot"),
    ("plateau-gnss-long-tunnel", 1.4, "Out of a long tunnel",
     "LiDAR in the tunnel, then RTK takes over on the fields"),
    ("plateau-gnss-shibuya-unknown-start", 1.6, "Started 25 m from where it thinks",
     "Without GNSS, the localizer never finds itself"),
    ("plateau-gnss-lidarloc-unknown-start", 1.0, "A global search finds it at once",
     "lidar_localization_ros2 places the robot in its first scan"),
    ("urbannav-lidar-sim2real", 1.5, "Checked against a real drive",
     "UrbanNav Tokyo's LiDAR scans against the simulation, same beams"),
]


def font(kind: str, size: int) -> ImageFont.FreeTypeFont:
    for path in FONTS[kind]:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


def titles() -> dict:
    """Title and closing card lines of each preset: (text, font, colour, gap)."""
    grey = (190, 195, 205)
    return {
        "rne": (
            [("Robot Native Engine", font("bold", 84), (255, 255, 255), 28),
             ("Robots are not plugins.", font("regular", 40), ACCENT, 40),
             ("A Rust robot-native game engine for deterministic simulation,",
              font("regular", 26), grey, 12),
             ("embodied AI, synthetic sensors and policy evaluation", font("regular", 26), grey, 0)],
            [("Robot Native Engine", font("bold", 72), (255, 255, 255), 30),
             ("Deterministic · replayable · wgpu-rendered · ROS 2 optional",
              font("regular", 28), grey, 40),
             ("github.com/rsasaki0109/RobotNativeEngine", font("bold", 34), ACCENT, 0)],
        ),
        "plateau": (
            [("Real Tokyo, from open data", font("bold", 76), (255, 255, 255), 28),
             ("GNSS + LiDAR navigation in streets built from PLATEAU,", font("regular", 30), grey, 12),
             ("OpenStreetMap and Tokyo's laser survey, checked against a real drive",
              font("regular", 30), grey, 40),
             ("Shibuya · Nishi-Shinjuku · Shinjuku Central Park", font("regular", 30), ACCENT, 0)],
            [("Open data in, real streets out", font("bold", 64), (255, 255, 255), 30),
             ("PLATEAU (MLIT) · OpenStreetMap · Tokyo's 2023 point cloud · UrbanNav Tokyo",
              font("regular", 24), grey, 40),
             ("github.com/rsasaki0109/RobotNativeEngine", font("bold", 34), ACCENT, 14),
             ("examples/152_plateau_gnss_navigation", font("regular", 26), grey, 0)],
        ),
    }


def run(cmd: list) -> None:
    if cmd[0] == "ffmpeg":
        cmd = ["ffmpeg", "-v", "error", *cmd[1:]]
    subprocess.run([str(c) for c in cmd], check=True, stdout=subprocess.DEVNULL)


def duration_s(path: Path) -> float:
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "json", str(path)],
        check=True, capture_output=True, text=True,
    ).stdout
    return float(json.loads(out)["format"]["duration"])


def card(path: Path, lines: list) -> None:
    """A centred title card: lines of (text, font, colour, gap below)."""
    image = Image.new("RGB", (WIDTH, HEIGHT), BACKGROUND)
    draw = ImageDraw.Draw(image)
    boxes = [draw.textbbox((0, 0), text, font=f) for text, f, _, _ in lines]
    total = sum(b[3] - b[1] + gap for b, (_, _, _, gap) in zip(boxes, lines))
    y = (HEIGHT - total) // 2
    for box, (text, f, colour, gap) in zip(boxes, lines):
        draw.text(((WIDTH - (box[2] - box[0])) // 2 - box[0], y - box[1]), text, font=f, fill=colour)
        y += box[3] - box[1] + gap
    image.save(path)


def caption(path: Path, title: str, sub: str) -> None:
    """A transparent overlay with the caption in the band under the picture."""
    image = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    draw = ImageDraw.Draw(image)
    big, small = font("bold", 34), font("regular", 22)
    tb, sb = draw.textbbox((0, 0), title, font=big), draw.textbbox((0, 0), sub, font=small)
    th, sh = tb[3] - tb[1], sb[3] - sb[1]
    y = HEIGHT - BAND + (BAND - th - 12 - sh) // 2
    draw.rectangle((40, y - 4, 46, y + th + 12 + sh + 4), fill=ACCENT + (255,))
    draw.text((66, y - tb[1]), title, font=big, fill=(255, 255, 255, 255))
    draw.text((66, y + th + 12 - sb[1]), sub, font=small, fill=(200, 205, 215, 255))
    image.save(path)


def encode_still(png: Path, out: Path, seconds: float) -> None:
    fade = f"fade=t=in:st=0:d=0.5,fade=t=out:st={seconds - 0.5}:d=0.5"
    run(["ffmpeg", "-y", "-loop", "1", "-t", seconds, "-i", png,
         "-vf", f"fps={FPS},format=yuv420p,{fade}",
         "-c:v", "libx264", "-preset", "slow", "-crf", "20", out])


def encode_clip(gif: Path, overlay: Path, out: Path, speed: float) -> float:
    length = duration_s(gif) / speed
    picture = HEIGHT - BAND
    graph = (
        f"[0:v]setpts=PTS/{speed},fps={FPS},"
        f"scale={WIDTH}:{picture}:force_original_aspect_ratio=decrease:flags=lanczos,"
        f"pad={WIDTH}:{HEIGHT}:(ow-iw)/2:({picture}-ih)/2:color=0x0e1117,format=yuva420p[v];"
        f"[v][1:v]overlay=0:0,format=yuv420p,"
        f"fade=t=in:st=0:d=0.35,fade=t=out:st={length - 0.35:.3f}:d=0.35[out]"
    )
    run(["ffmpeg", "-y", "-i", gif, "-loop", "1", "-t", f"{length:.3f}", "-i", overlay,
         "-filter_complex", graph, "-map", "[out]", "-t", f"{length:.3f}",
         "-c:v", "libx264", "-preset", "slow", "-crf", "20", out])
    return length


def encode_still_clip(png: Path, overlay: Path, out: Path) -> float:
    picture = HEIGHT - BAND
    graph = (
        f"[0:v]fps={FPS},"
        f"scale={WIDTH}:{picture}:force_original_aspect_ratio=decrease:flags=lanczos,"
        f"pad={WIDTH}:{HEIGHT}:(ow-iw)/2:({picture}-ih)/2:color=0x0e1117,format=yuva420p[v];"
        f"[v][1:v]overlay=0:0,format=yuv420p,"
        f"fade=t=in:st=0:d=0.35,fade=t=out:st={STILL_S - 0.35:.3f}:d=0.35[out]"
    )
    run(["ffmpeg", "-y", "-loop", "1", "-t", STILL_S, "-i", png, "-loop", "1", "-t", STILL_S,
         "-i", overlay, "-filter_complex", graph, "-map", "[out]", "-t", STILL_S,
         "-c:v", "libx264", "-preset", "slow", "-crf", "20", out])
    return STILL_S


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("media", type=Path, help="directory of the showcase GIFs (docs/media)")
    parser.add_argument("output", type=Path, help="MP4 to write")
    parser.add_argument("--preset", choices=["rne", "plateau"], default="rne",
                        help="the README showcase, or example 152's real Tokyo streets")
    parser.add_argument("--skip", action="append", default=[], metavar="GIF",
                        help="leave out a clip by its GIF name (repeatable)")
    args = parser.parse_args()
    clips = [c for c in (CLIPS if args.preset == "rne" else PLATEAU_CLIPS)
             if c[0] not in args.skip]
    intro, outro = titles()[args.preset]
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        segments = [work / "intro.mp4"]
        card(work / "intro.png", intro)
        encode_still(work / "intro.png", segments[0], CARD_S)
        for k, (name, speed, title, sub) in enumerate(clips):
            overlay, out = work / f"caption_{k:02d}.png", work / f"clip_{k:02d}.mp4"
            caption(overlay, title, sub)
            if name.endswith(".png"):
                length = encode_still_clip(args.media / name, overlay, out)
            else:
                length = encode_clip(args.media / f"{name}.gif", overlay, out, speed)
            segments.append(out)
            print(f"{name}: {length:.1f} s", flush=True)
        card(work / "outro.png", outro)
        segments.append(work / "outro.mp4")
        encode_still(work / "outro.png", segments[-1], OUTRO_S)
        listing = work / "segments.txt"
        listing.write_text("".join(f"file '{s}'\n" for s in segments))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", listing,
             "-c", "copy", "-movflags", "+faststart", args.output])
    size_mb = args.output.stat().st_size / 1e6
    print(f"{args.output}: {duration_s(args.output):.1f} s, {size_mb:.1f} MB")


if __name__ == "__main__":
    main()
