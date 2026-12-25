#!/usr/bin/env python3
"""Draws the real and simulated UrbanNav scans side by side, as a GIF.

Reads what `--urbannav-lidar SCANS --export-scans OUT` writes: per scan, the
real VLP-32C returns of the UrbanNav Tokyo Shinjuku drive and the simulated
returns along the same beams, and each one's fit to the map. Each frame is a
top view around the car, heading up, coloured by height above the road:

    python3 examples/152_plateau_gnss_navigation/urbannav_lidar_frames.py \\
        target/urbannav/export.bin docs/media/urbannav-lidar-sim2real.gif

Needs numpy, matplotlib and ffmpeg.
"""

import argparse
import struct
import subprocess
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# Half-width of the view, meters.
REACH_M = 30.0
# The sensor stands this far above the road, meters (fitted from the road).
SENSOR_HEIGHT_M = 1.93
BACKGROUND = "#0e1117"
TEXT = "#e6e8ee"
DIM = "#9aa0ab"
ACCENT = "#ff8c28"


def read_posed(path: Path) -> list[dict]:
    """Per scan: tow, the two fits, the sensor's pose in the city (east,
    north, up, yaw) and the real and simulated points in its level frame."""
    data = path.read_bytes()
    at, scans = 0, []
    while at < len(data):
        tow, real_fit, sim_fit, n_real, n_sim, *pose = struct.unpack_from("<dffII4d", data, at)
        at += 56
        points = np.frombuffer(data, dtype="<f4", count=3 * (n_real + n_sim), offset=at)
        at += 12 * (n_real + n_sim)
        points = points.reshape(-1, 3)
        scans.append(dict(tow=tow, real_fit=real_fit, sim_fit=sim_fit, pose=pose,
                          real=points[:n_real], sim=points[n_real:]))
    return scans


def panel(ax, points, title, fit):
    ax.set_facecolor(BACKGROUND)
    # Heading up: forward (x) up the page, left (y) to the left.
    height = points[:, 2] + SENSOR_HEIGHT_M
    order = np.argsort(height)
    ax.scatter(-points[order, 1], points[order, 0], c=height[order], s=2.2, cmap="turbo",
               vmin=-3.0, vmax=15.0, linewidths=0)
    ax.plot([0], [0], marker="^", color=ACCENT, markersize=9)
    ax.set_xlim(-REACH_M, REACH_M)
    ax.set_ylim(-REACH_M, REACH_M)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_color("#2a2f3a")
    ax.set_title(title, color=TEXT, fontsize=12, loc="left", pad=6)
    ax.text(0.02, 0.02, f"on the map: {fit:.2f}", transform=ax.transAxes, color=TEXT,
            fontsize=12, fontweight="bold",
            bbox=dict(facecolor=BACKGROUND, edgecolor="#2a2f3a", alpha=0.85, pad=4))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("scans", type=Path, help="file written by --export-scans")
    parser.add_argument("output", type=Path, help="GIF to write")
    parser.add_argument("--fps", type=float, default=6.0, help="frames (scans, 1 s apart) per second")
    parser.add_argument("--every", type=int, default=1, help="draw every nth scan")
    args = parser.parse_args()
    scans = [(s["tow"], s["real_fit"], s["sim_fit"], s["real"], s["sim"])
             for s in read_posed(args.scans)[:: args.every]]
    start = scans[0][0]
    with tempfile.TemporaryDirectory() as tmp:
        for k, (tow, real_fit, sim_fit, real, sim) in enumerate(scans):
            fig = plt.figure(figsize=(9.6, 5.4), dpi=100, facecolor=BACKGROUND)
            fig.text(0.02, 0.955, "Real vs simulated LiDAR on the same Shinjuku drive",
                     color=TEXT, fontsize=15, fontweight="bold")
            fig.text(0.02, 0.915,
                     "UrbanNav Tokyo VLP-32C (2018) against RNE's model along the same beams; "
                     "top view, heading up, 60 m across, coloured by height",
                     color=DIM, fontsize=9.5)
            fig.text(0.98, 0.955, f"t = {tow - start:5.0f} s", color=TEXT, fontsize=12,
                     ha="right", family="monospace")
            left = fig.add_axes([0.02, 0.075, 0.47, 0.78])
            right = fig.add_axes([0.51, 0.075, 0.47, 0.78])
            panel(left, real, "Real scan", real_fit)
            panel(right, sim, "Simulated: PLATEAU + 2023 point cloud + traffic", sim_fit)
            fig.text(0.02, 0.02,
                     "on the map: share of the scan within 0.2 m of the localizer's map "
                     "(PLATEAU and Tokyo's 2023 airborne point cloud)",
                     color=DIM, fontsize=8.5)
            fig.savefig(Path(tmp) / f"frame_{k:04d}.png", facecolor=BACKGROUND)
            plt.close(fig)
        pattern = str(Path(tmp) / "frame_%04d.png")
        palette = str(Path(tmp) / "palette.png")
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(args.fps), "-i", pattern,
                        "-vf", "palettegen=max_colors=128:stats_mode=diff", palette], check=True)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-framerate", str(args.fps), "-i", pattern,
                        "-i", palette, "-lavfi", "paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
                        "-loop", "0", str(args.output)], check=True)
    print(f"{args.output}: {len(scans)} frames, {args.output.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
