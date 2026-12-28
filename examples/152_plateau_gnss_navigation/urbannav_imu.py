#!/usr/bin/env python3
"""How far a real drive's gyro and wheels are off, and how that wanders.

Reads imu.csv (50 Hz body rates and wheel speed) and reference.csv (Applanix
POS LV620, 10 Hz) of UrbanNav Tokyo's drives (IPNL, PolyU; MIT licence;
Tokyo_Data.zip, see urbannav.py):

    python3 examples/152_plateau_gnss_navigation/urbannav_imu.py \\
        target/urbannav/Shinjuku target/urbannav/Odaiba

The gyro: its heading less the reference's, after one fit per drive of its
scale, axes, clock and mean bias. Prints the Allan deviation of what is left
and the angle random walk N (rad per root second) and bias random walk K
(rad/s per root second) that follow it over all drives, with the range of
drives simulated with them. The wheels: the distance's error over L metres
(as the Allan deviation, times L), after a fit of the scale and of the yaw
rate (the speed is one side's: a robot averages both wheels) and the
acceleration, and the random walk W (m per root metre) that follows it.
Example 152's `--realistic-sensors` takes its values from here.
"""

import argparse
import pathlib

import numpy as np

SPANS_S = [1, 3, 10, 30, 60, 100, 200, 300, 500]
SPANS_M = [3, 10, 30, 100, 300, 1000]
EPOCH_S = 0.1


def integral(values, t):
    return np.concatenate([[0.0], np.cumsum((values[1:] + values[:-1]) / 2.0 * np.diff(t))])


def read(folder):
    """The gyro's heading error (rad, per epoch), its scale and mean bias, and
    the wheels' speed error (m/s), scale, lever and the true distance."""
    imu = np.genfromtxt(folder / "imu.csv", delimiter=",", skip_header=1)
    ref = np.genfromtxt(folder / "reference.csv", delimiter=",", skip_header=1)
    t = imu[:, 0]
    ref = ref[(ref[:, 0] > t[0] + 1.0) & (ref[:, 0] < t[-1] - 1.0)]
    at = ref[:, 0]
    heading = np.unwrap(np.radians(ref[:, 10]))
    turned = [integral(g, t) for g in imu[:, 5:8].T]
    # The IMU's clock lags, and its axes are not quite the reference's.
    best = None
    for lag in np.arange(-0.3, 0.3, 0.005):
        steps = [np.diff(np.interp(at + lag, t, c)) for c in turned]
        design = np.vstack([*steps, np.full(len(at) - 1, EPOCH_S)]).T
        fit = np.linalg.lstsq(design, np.diff(heading), rcond=None)[0]
        left = design @ fit - np.diff(heading)
        if best is None or left.std() < best[0]:
            best = (left.std(), lag, fit, left)
    _, lag, fit, left = best
    speed = np.linalg.norm(ref[:, 11:14], axis=1)
    wheel = np.interp(at, t, imu[:, 8])
    design = np.vstack(
        [speed, np.gradient(heading, EPOCH_S), np.gradient(speed, EPOCH_S), np.ones(len(at))]
    ).T
    fast = speed > 1.0
    of_wheel = np.linalg.lstsq(design[fast], wheel[fast], rcond=None)[0]
    return {
        "error": np.concatenate([[0.0], np.cumsum(left)]),
        "lag": lag, "scale": 1.0 / fit[2], "bias": -fit[3],
        "wheel_error": np.concatenate(
            [[0.0], np.cumsum(np.where(fast, wheel - design @ of_wheel, 0.0)[1:] * EPOCH_S)]
        ),
        "wheel_scale": wheel.sum() / speed.sum(), "lever": of_wheel[1],
        "distance": np.concatenate([[0.0], np.cumsum(speed[1:] * EPOCH_S)]),
    }


def allan(angle, spans, epoch=EPOCH_S):
    """Allan deviation of the rate whose integral is `angle`."""
    out = []
    for span in spans:
        n = round(span / epoch)
        second = angle[2 * n:] - 2.0 * angle[n:-n] + angle[: -2 * n]
        out.append(np.sqrt(np.mean(second**2) / 2.0) / span)
    return np.array(out)


def fit_walks(deviations, spans):
    """N and K whose deviation is nearest (in log) to the drives' mean."""
    spans = np.array(spans, float)
    target = np.log(np.exp(np.mean(np.log(deviations), axis=0)))
    n, k = np.meshgrid(np.geomspace(1e-4, 3e-3, 120), np.geomspace(1e-6, 1e-4, 120), indexing="ij")
    model = 0.5 * np.log(n[..., None] ** 2 / spans + k[..., None] ** 2 * spans / 3.0)
    at = np.unravel_index(((model - target) ** 2).sum(-1).argmin(), n.shape)
    return n[at], k[at]


def simulated(rng, n, k, epochs):
    bias = np.cumsum(k * np.sqrt(EPOCH_S) * rng.standard_normal(epochs))
    angle = np.cumsum(bias * EPOCH_S + n * np.sqrt(EPOCH_S) * rng.standard_normal(epochs))
    # As read() does: less the mean bias.
    return angle - np.linspace(angle[0], angle[-1], epochs)


def row(values):
    return " ".join(f"{v:8.2g}" for v in values)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("drives", nargs="+", type=pathlib.Path)
    folders = parser.parse_args().drives
    drives = [read(f) for f in folders]
    print("Gyro, Allan deviation in rad/s over", row(SPANS_S), "s")
    deviations = [allan(d["error"], SPANS_S) for d in drives]
    for folder, d, dev in zip(folders, drives, deviations):
        print(f"  {folder.name:30}", row(dev),
              f"  scale {d['scale']:.4f}, mean bias {d['bias']:+.1e} rad/s, clock {d['lag']:+.2f} s")
    n, k = fit_walks(deviations, SPANS_S)
    spans = np.array(SPANS_S, float)
    print(f"  {'N %.2g, K %.2g' % (n, k):30}", row(np.sqrt(n**2 / spans + k**2 * spans / 3.0)))
    rng = np.random.default_rng(1)
    again = np.array([
        fit_walks([allan(simulated(rng, n, k, len(d["error"])), SPANS_S) for d in drives], SPANS_S)
        for _ in range(200)
    ])
    low, high = np.percentile(again, [2.5, 97.5], axis=0)
    print(f"  drives simulated with them give N {low[0]:.2g}-{high[0]:.2g}, K {low[1]:.2g}-{high[1]:.2g} (95 %)")

    print("Wheels, distance error in m over", row(SPANS_M), "m")
    walks = []
    for folder, d in zip(folders, drives):
        marks = np.arange(0.0, d["distance"][-1], 0.5)
        error = np.interp(marks, d["distance"] + 1e-9 * np.arange(len(d["distance"])), d["wheel_error"])
        over = allan(error, SPANS_M, 0.5) * SPANS_M
        walks.append(over / np.sqrt(SPANS_M))
        print(f"  {folder.name:22}", row(over),
              f"  scale {d['wheel_scale']:.4f}, {d['lever']:+.2f} m/s per rad/s of yaw")
    w = np.exp(np.mean(np.log(walks)))
    print(f"  {'W %.2g' % w:22}", row(w * np.sqrt(SPANS_M)))


if __name__ == "__main__":
    main()
