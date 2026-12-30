#!/usr/bin/env python3
"""Cuts the committed GIFs into a promotional MP4 with captions.

A cold open of quick full-screen cuts, each with a big tag, then the title
fading in over darkened footage, then each GIF (sped up where it is long) or
still on a dark 1280x720 frame with its caption in a band below the picture
(so it never covers the GIF's own labels), then the closing lines over
footage again. `--preset rne` (the
default) is the README showcase; `--preset plateau` is example 152, real
Tokyo streets from open data checked against a real drive:

    python3 scripts/make_promo_video.py docs/media target/rne-promo.mp4
    python3 scripts/make_promo_video.py docs/media target/plateau-promo.mp4 \\
        --preset plateau --footage target/promo

`--preset plateau-short` is a one-minute cut of it. Both open on full-size
footage, which is not committed: `--footage DIR` holds
`tokyo-pointcloud-{towers,park}.mp4` (scripts/render_tokyo_pointcloud.py),
`plateau-gnss-{shibuya,shinjuku}.mp4`
(scripts/street_film/scene.py), `localizer-claim.mp4`
(scripts/render_claim_scene.py) and `urbannav-lidar-sim2real.mp4` (example
152's README, "Full-size footage"). An MP4 there stands in for the
GIF of the same name, at its own speed. `--lang ja` writes these two in
Japanese (needs Noto Sans CJK, `fonts-noto-cjk`), and takes `NAME.ja.mp4`
before `NAME.mp4` for footage with words in it.

`--skip kitti-splat-hero` leaves out the KITTI banner, whose data is
CC BY-NC-SA 3.0 (non-commercial); see docs/README_SHOWCASE.md. Needs ffmpeg
(with libx264) and Pillow. The video is not committed: it rebuilds in a
minute.
"""

import argparse
import json
import subprocess
import tempfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFilter, ImageFont

WIDTH, HEIGHT, FPS = 1280, 720, 30
# Height of the caption band under the picture, pixels.
BAND = 120
BACKGROUND = (14, 17, 23)
ACCENT = (255, 140, 40)
TITLE_S = 4.5
OUTRO_S = 5.0
RESULTS_S = 6.5
CUT_S = 1.4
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
    ("tokyo-pointcloud-park", 1.0, "Shinjuku Central Park, tree by tree",
     "Tokyo's 2023 laser survey; holes in facades closed with PLATEAU's walls"),
    ("plateau-gnss-shibuya", 1.0, "Shibuya, as the robot's LiDAR meets it",
     "16 simulated lasers; the city from PLATEAU and the survey, people and robot computer graphics"),
    ("plateau-gnss-shinjuku", 1.0, "Among the Nishi-Shinjuku towers",
     "Simulated satellite signals: direct green, reflected red, diffracted purple"),
    ("localizer-claim", 1.0, "Honest about how far off it may be",
     "The robot's own estimate against the truth, in simulation"),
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
# The same in a minute: the full-size footage and the check against the drive.
PLATEAU_SHORT_CLIPS = [
    *PLATEAU_CLIPS[1:4],
    (PLATEAU_CLIPS[-1][0], 2.2, *PLATEAU_CLIPS[-1][2:]),
]
PRESETS = {"rne": CLIPS, "plateau": PLATEAU_CLIPS, "plateau-short": PLATEAU_SHORT_CLIPS}


# The language of the words, set by `--lang`.
LANG = "en"


def say(text: str) -> str:
    """The words in the video's language; a name or an address stays."""
    return JAPANESE.get(text, text) if LANG == "ja" else text


def font(kind: str, size: int) -> ImageFont.FreeTypeFont:
    if LANG == "ja":
        # The first face of the collection is the Japanese one.
        return ImageFont.truetype(
            f"/usr/share/fonts/opentype/noto/NotoSansCJK-{kind.capitalize()}.ttc", size)
    for path in FONTS[kind]:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


# Per preset: the cold open's cuts (GIF, start in it, s; tag; length, s), and the
# footage under the title and under the closing lines (GIF, start, s).
OPENERS = {
    "rne": (
        [("kitti-splat-hero", 4.0, "REAL STREETS", CUT_S),
         ("showcase-go2-door", 3.0, "LEGGED ROBOTS", CUT_S),
         ("uav-race", 8.0, "DRONES", CUT_S),
         ("car-race", 6.0, "VEHICLES", CUT_S),
         ("g1-sim2sim", 3.0, "HUMANOIDS", CUT_S)],
        ("kitti-splat-hero", 10.0),
        ("car-race", 2.0),
    ),
    "plateau": (
        [("tokyo-pointcloud-towers", 0.0, "REAL TOKYO", 5.5),
         ("plateau-gnss-shibuya", 6.0, "SHIBUYA", 2.0),
         ("tokyo-pointcloud-park", 1.5, "SHINJUKU PARK", 2.0),
         ("plateau-gnss-shinjuku", 6.8, "NISHI-SHINJUKU", 2.0)],
        ("tokyo-pointcloud-towers", 5.5),
        ("tokyo-pointcloud-towers", 7.0),
    ),
}
# The footage under the figures before the closing lines (`results`).
RESULTS_FOOTAGE = ("tokyo-pointcloud-park", 1.0)
# The short cut's opening: the flight in full, then quicker cuts.
OPENERS["plateau-short"] = (
    [OPENERS["plateau"][0][0], *((*cut[:3], CUT_S) for cut in OPENERS["plateau"][0][1:])],
    *OPENERS["plateau"][1:],
)


# The rows of a GIF that are picture, as fractions of its height: the
# example 152 renders carry a text HUD above and a legend below, which the
# cold open and the title footage leave out.
BANDS = {
    "plateau-gnss-": (0.31, 0.905),
    "urbannav-lidar-sim2real": (0.165, 0.875),
}


# `--lang ja`: what the two `plateau` presets say, in Japanese.
JAPANESE = {
    "REAL TOKYO": "本物の東京",
    "SHIBUYA": "渋谷",
    "SHINJUKU PARK": "新宿中央公園",
    "NISHI-SHINJUKU": "西新宿",
    "Real Tokyo, from open data": "オープンデータで、本物の東京",
    "GNSS + LiDAR navigation in streets built from PLATEAU,":
        "PLATEAU・OpenStreetMap・東京都の点群から街を再現し、",
    "OpenStreetMap and Tokyo's laser survey, checked against a real drive":
        "GNSSとLiDARでロボットが走る。実走データとも比較",
    "Shibuya · Nishi-Shinjuku · Shinjuku Central Park": "渋谷・西新宿・新宿中央公園",
    "Open data in, real streets out": "オープンデータから、本物の街へ",
    "PLATEAU (MLIT) · OpenStreetMap · Tokyo's 2023 point cloud · UrbanNav Tokyo":
        "PLATEAU(国土交通省)・OpenStreetMap・東京都 2023年点群・UrbanNav Tokyo",
    "Shinjuku Central Park, tree by tree": "新宿中央公園を、木の1本まで",
    "Tokyo's 2023 laser survey; holes in facades closed with PLATEAU's walls":
        "東京都の航空レーザー測量（2023年）。ビルの壁の抜けはPLATEAUの面で補完",
    "Shibuya, as the robot's LiDAR meets it": "渋谷。レーザーが人と壁をなぞる",
    "16 simulated lasers; the city from PLATEAU and the survey, people and robot computer graphics":
        "線は16本レーザーのLiDAR（計算）。街はPLATEAUの写真と東京都の測量、人とロボットはCG",
    "Among the Nishi-Shinjuku towers": "西新宿。ビルで跳ね返る衛星の電波",
    "Simulated satellite signals: direct green, reflected red, diffracted purple":
        "光の線は衛星の電波（計算）：緑は直接、赤は壁で反射、紫は角で回折",
    "Honest about how far off it may be": "「どれくらいずれているか」を正直に言えるように",
    "The robot's own estimate against the truth, in simulation":
        "ロボットが申告する誤差の範囲と、本当の位置（シミュレーション）",
    "PLATEAU and Tokyo's point cloud: CC BY 4.0 · © OpenStreetMap contributors":
        "PLATEAU・東京都点群：CC BY 4.0（加工して作成）　© OpenStreetMap contributors",
    "With the errors of a real street put in": "現実の「ズレ」まで入れて、測った",
    "An old, shifted map, crowds, a drifting gyro: mostly measured on a real drive": "地図のずれ・街の変化・人混み・センサーの狂い（主に実走データから）",
    "Mean error  0.40 m → 0.29 m": "平均誤差　0.40 m → 0.29 m",
    "once it has learnt from one pass where the map is off": "一度走って、地図のずれを学習すると",
    "Outside its claimed range  8 % → 2 % of the time": "申告した範囲から外れる時間　8 % → 2 %",
    "once it allows for errors that last (nothing learnt)": "長く続く誤差も見込んで申告すると（学習なし）",
    "Means of six simulated runs": "どちらもシミュレーション6走行の平均",
    "What the antenna sees": "アンテナから見える空",
    "Satellites in line of sight along the route, from the 3D city":
        "直接見える衛星の数を、3D都市モデルから計算",
    "Where a LiDAR map can be fooled": "LiDARの地図が間違えやすい場所",
    "Places on the route that look like somewhere else": "ルート上で、ほかの場所とよく似て見えるところ",
    "When the city runs out": "街が途切れると",
    "Across open fields, only GNSS holds the robot": "広い畑の中では、GNSSだけが頼り",
    "Out of a long tunnel": "長いトンネルを抜けて",
    "LiDAR in the tunnel, then RTK takes over on the fields": "トンネル内はLiDAR、畑に出たらRTKへ切り替え",
    "Started 25 m from where it thinks": "25 mずれた位置からスタート",
    "Without GNSS, the localizer never finds itself": "GNSSがないと、最後まで自分の位置がわからない",
    "A global search finds it at once": "全体探索なら、すぐ見つかる",
    "lidar_localization_ros2 places the robot in its first scan":
        "lidar_localization_ros2が最初のスキャンで位置を特定",
    "Checked against a real drive": "本物の走行データと見比べる",
    "UrbanNav Tokyo's LiDAR scans against the simulation, same beams":
        "左はUrbanNav Tokyoの実測LiDAR、右は同じビームのシミュレーション",
}


def source(media: Path, footage: Path | None, name: str) -> Path:
    """The full-size footage of that name if there is some, or else the GIF."""
    for file in ([f"{name}.ja.mp4"] if LANG == "ja" else []) + [f"{name}.mp4"]:
        if footage and (footage / file).exists():
            return footage / file
    gif = media / f"{name}.gif"
    if not gif.exists():
        raise SystemExit(f"no {name}.mp4 in --footage and no {gif}: see --help")
    return gif


def band(clip: Path) -> tuple:
    # Full-size footage has no HUD.
    if clip.suffix != ".gif":
        return 0.0, 1.0
    name = clip.stem
    return next((b for prefix, b in BANDS.items() if name.startswith(prefix)), (0.0, 1.0))


def size(path: Path) -> tuple:
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
         "stream=width,height", "-of", "json", str(path)],
        check=True, capture_output=True, text=True,
    ).stdout
    stream = json.loads(out)["streams"][0]
    return stream["width"], stream["height"]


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
             ("PLATEAU and Tokyo's point cloud: CC BY 4.0 · © OpenStreetMap contributors",
              font("regular", 22), grey, 0)],
        ),
    }


def results() -> list:
    """The figures of the `plateau` presets, from example 152's README (`--realistic`
    and `--lasting-errors`, the six runs without a learnt map as the start of both)."""
    white, grey = (255, 255, 255), (205, 210, 220)
    return [
        ("With the errors of a real street put in", font("bold", 42), white, 14),
        ("An old, shifted map, crowds, a drifting gyro: mostly measured on a real drive", font("regular", 26), grey, 52),
        ("Mean error  0.40 m → 0.29 m", font("bold", 58), ACCENT, 16),
        ("once it has learnt from one pass where the map is off", font("regular", 28), grey, 48),
        ("Outside its claimed range  8 % → 2 % of the time", font("bold", 46), ACCENT, 16),
        ("once it allows for errors that last (nothing learnt)", font("regular", 28), grey, 50),
        ("Means of six simulated runs", font("regular", 22), grey, 0),
    ]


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
    """Centred title lines over footage, as a transparent overlay with a
    soft shadow: lines of (text, font, colour, gap below)."""
    text_layer = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    shadow = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    draw, shade = ImageDraw.Draw(text_layer), ImageDraw.Draw(shadow)
    lines = [(say(text), *rest) for text, *rest in lines]
    boxes = [draw.textbbox((0, 0), text, font=f) for text, f, _, _ in lines]
    total = sum(b[3] - b[1] + gap for b, (_, _, _, gap) in zip(boxes, lines))
    y = (HEIGHT - total) // 2
    for box, (text, f, colour, gap) in zip(boxes, lines):
        at = ((WIDTH - (box[2] - box[0])) // 2 - box[0], y - box[1])
        shade.text((at[0] + 3, at[1] + 4), text, font=f, fill=(0, 0, 0, 230))
        draw.text(at, text, font=f, fill=colour + (255,))
        y += box[3] - box[1] + gap
    shadow = shadow.filter(ImageFilter.GaussianBlur(6))
    Image.alpha_composite(shadow, text_layer).save(path)


def tag(path: Path, text: str, bottom_bar: int) -> None:
    """A cold-open tag: big bold words low on the left, underlined, in the
    letterbox's bottom bar when it has room."""
    image = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    shadow = Image.new("RGBA", (WIDTH, HEIGHT), (0, 0, 0, 0))
    draw, shade = ImageDraw.Draw(image), ImageDraw.Draw(shadow)
    big = font("bold", 80 if bottom_bar >= 100 else 88)
    box = draw.textbbox((0, 0), text, font=big)
    text_h = box[3] - box[1]
    x = 56
    y = (HEIGHT - bottom_bar + (bottom_bar - text_h - 26) // 2 if bottom_bar >= 100
         else HEIGHT - 90 - text_h)
    shade.text((x - box[0] + 4, y - box[1] + 5), text, font=big, fill=(0, 0, 0, 240))
    draw.text((x - box[0], y - box[1]), text, font=big, fill=(255, 255, 255, 255))
    draw.rectangle((x, y + (box[3] - box[1]) + 18, x + 140, y + (box[3] - box[1]) + 26),
                   fill=ACCENT + (255,))
    shadow = shadow.filter(ImageFilter.GaussianBlur(7))
    Image.alpha_composite(shadow, image).save(path)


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


def letterbox_bar(gif: Path) -> int:
    """Height of each black bar when the GIF's picture band spans the width."""
    w, h = size(gif)
    lo, hi = band(gif)
    picture = min(HEIGHT, round(WIDTH * h * (hi - lo) / w))
    return (HEIGHT - picture) // 2


def encode_footage(gif: Path, start_s: float, seconds: float, overlay: Path,
                   out: Path, backdrop: bool, fade_s: float, text_in_s: float = 0.0) -> None:
    """`seconds` of `gif` from `start_s`, its picture band only, with
    `overlay` on top (faded in from `text_in_s`). As a backdrop it fills the
    frame, darkened and softened; otherwise it spans the width, letterboxed."""
    lo, hi = band(gif)
    # Small GIFs are softened as a backdrop; full-size footage stays sharp.
    soften = "gblur=sigma=3," if gif.suffix == ".gif" else ""
    picture = f"crop=iw:ih*{hi - lo:.3f}:0:ih*{lo:.3f},"
    if backdrop:
        fit = (f"scale={WIDTH}:{HEIGHT}:force_original_aspect_ratio=increase:flags=lanczos,"
               f"crop={WIDTH}:{HEIGHT},eq=brightness=-0.2:saturation=1.1,{soften}"
               f"vignette=PI/3,")
    else:
        fit = (f"scale={WIDTH}:-2:flags=lanczos,crop={WIDTH}:'min(ih,{HEIGHT})',"
               f"pad={WIDTH}:{HEIGHT}:0:(oh-ih)/2:color=black,")
    graph = (
        f"[0:v]trim=start={start_s}:duration={seconds},setpts=PTS-STARTPTS,fps={FPS},"
        f"{picture}{fit}format=yuva420p[v];"
        f"[1:v]format=rgba,fade=t=in:st={text_in_s}:d=0.7:alpha=1[t];"
        f"[v][t]overlay=0:0,format=yuv420p,"
        f"fade=t=in:st=0:d={fade_s},fade=t=out:st={seconds - fade_s:.3f}:d={fade_s}[out]"
    )
    run(["ffmpeg", "-y", "-i", gif, "-loop", "1", "-t", seconds, "-i", overlay,
         "-filter_complex", graph, "-map", "[out]", "-t", seconds,
         "-c:v", "libx264", "-preset", "slow", "-crf", "25", out])


def encode_clip(gif: Path, overlay: Path, out: Path, speed: float) -> float:
    """The clip above its caption band; full-size footage fills the frame,
    with the band shaded over it."""
    length = duration_s(gif) / speed
    picture = HEIGHT - BAND
    if gif.suffix == ".gif":
        # Its own labels are in English: the Japanese caption says what they do.
        lo, hi = band(gif) if LANG == "ja" else (0.0, 1.0)
        fit = (f"crop=iw:ih*{hi - lo:.3f}:0:ih*{lo:.3f},"
               f"scale={WIDTH}:{picture}:force_original_aspect_ratio=decrease:flags=lanczos,"
               f"pad={WIDTH}:{HEIGHT}:(ow-iw)/2:({picture}-ih)/2:color=0x0e1117,")
    else:
        fit = (f"scale={WIDTH}:{HEIGHT}:flags=lanczos,"
               f"drawbox=y={picture}:h={BAND}:color=0x0e1117@0.72:t=fill,")
    graph = (
        f"[0:v]setpts=PTS/{speed},fps={FPS},{fit}format=yuva420p[v];"
        f"[v][1:v]overlay=0:0,format=yuv420p,"
        f"fade=t=in:st=0:d=0.35,fade=t=out:st={length - 0.35:.3f}:d=0.35[out]"
    )
    run(["ffmpeg", "-y", "-i", gif, "-loop", "1", "-t", f"{length:.3f}", "-i", overlay,
         "-filter_complex", graph, "-map", "[out]", "-t", f"{length:.3f}",
         "-c:v", "libx264", "-preset", "slow", "-crf", "25", out])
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
         "-c:v", "libx264", "-preset", "slow", "-crf", "25", out])
    return STILL_S


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("media", type=Path, help="directory of the showcase GIFs (docs/media)")
    parser.add_argument("output", type=Path, help="MP4 to write")
    parser.add_argument("--preset", choices=sorted(PRESETS), default="rne",
                        help="the README showcase, or example 152's real Tokyo streets (in full, or in a minute)")
    parser.add_argument("--footage", type=Path, metavar="DIR",
                        help="full-size MP4s to use instead of the GIFs of the same names")
    parser.add_argument("--lang", choices=("en", "ja"), default="en", help="language of the words")
    parser.add_argument("--skip", action="append", default=[], metavar="GIF",
                        help="leave out a clip by its GIF name (repeatable)")
    args = parser.parse_args()
    global LANG
    LANG = args.lang
    if LANG == "ja" and args.preset == "rne":
        parser.error("--lang ja is for the plateau presets")
    clips = [c for c in PRESETS[args.preset]
             if c[0] not in args.skip]
    intro, outro = titles()[args.preset.removesuffix("-short")]
    cuts, title_footage, outro_footage = OPENERS[args.preset]
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        segments = []
        for k, (name, start_s, words, cut_s) in enumerate(cuts):
            overlay, out = work / f"tag_{k:02d}.png", work / f"cut_{k:02d}.mp4"
            gif = source(args.media, args.footage, name)
            tag(overlay, say(words), letterbox_bar(gif))
            encode_footage(gif, start_s, cut_s, overlay, out, backdrop=False, fade_s=0.12)
            segments.append(out)
        card(work / "intro.png", intro)
        segments.append(work / "intro.mp4")
        encode_footage(source(args.media, args.footage, title_footage[0]),
                       title_footage[1], TITLE_S, work / "intro.png", segments[-1],
                       backdrop=True, fade_s=0.4, text_in_s=0.4)
        for k, (name, speed, title, sub) in enumerate(clips):
            overlay, out = work / f"caption_{k:02d}.png", work / f"clip_{k:02d}.mp4"
            caption(overlay, say(title), say(sub))
            if name.endswith(".png"):
                length = encode_still_clip(args.media / name, overlay, out)
            else:
                clip = source(args.media, args.footage, name)
                length = encode_clip(clip, overlay, out, speed if clip.suffix == ".gif" else 1.0)
            segments.append(out)
            print(f"{name}: {length:.1f} s", flush=True)
        if args.preset != "rne":
            card(work / "results.png", results())
            segments.append(work / "results.mp4")
            encode_footage(source(args.media, args.footage, RESULTS_FOOTAGE[0]),
                           RESULTS_FOOTAGE[1], RESULTS_S, work / "results.png", segments[-1],
                           backdrop=True, fade_s=0.4, text_in_s=0.3)
        card(work / "outro.png", outro)
        segments.append(work / "outro.mp4")
        encode_footage(source(args.media, args.footage, outro_footage[0]),
                       outro_footage[1], OUTRO_S, work / "outro.png", segments[-1],
                       backdrop=True, fade_s=0.5, text_in_s=0.3)
        listing = work / "segments.txt"
        listing.write_text("".join(f"file '{s}'\n" for s in segments))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", listing,
             "-c", "copy", "-movflags", "+faststart", args.output])
    size_mb = args.output.stat().st_size / 1e6
    print(f"{args.output}: {duration_s(args.output):.1f} s, {size_mb:.1f} MB")


if __name__ == "__main__":
    main()
