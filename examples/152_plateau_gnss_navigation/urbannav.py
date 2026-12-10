#!/usr/bin/env python3
"""Satellite directions and measured C/N0 along a real drive through Shinjuku.

Reads the UrbanNav Tokyo "Shinjuku" run (IPNL, PolyU; MIT licence): the
u-blox F9P rover's RINEX observations, the broadcast ephemerides and the
Applanix POS LV620 ground truth. Writes, once a second, every GPS, Galileo,
QZSS and BeiDou satellite above the elevation mask with its azimuth and elevation
at the true antenna position and the C/N0 the receiver measured on L1 (B1I
for BeiDou; empty when it did not track the satellite) and, where the
base station tracked it too, the L1 code's single difference to the base
less the true ranges (the rover's code error plus the receivers' clocks):

    python3 examples/152_plateau_gnss_navigation/urbannav.py \\
        target/urbannav/Shinjuku target/urbannav/shinjuku_sky.csv

Example 152's `--urbannav` then ray traces the same directions through the
PLATEAU model and compares line of sight, NLOS and blocked predictions with
the measured signals and code errors. Fetch the input files from the
dataset's Tokyo_Data.zip (Tokyo_Data/Shinjuku/{reference.csv, base.nav,
rover_ublox.obs, base_trimble.obs}; see
https://github.com/IPNL-POLYU/UrbanNavDataset). Without base_trimble.obs
the code column is left empty.
"""

import argparse
import bisect
import csv
import datetime
import math
import pathlib

MU = {"G": 3.986005e14, "J": 3.986005e14, "E": 3.986004418e14, "C": 3.986004418e14}
OMEGA_E = 7.2921151467e-5
# BeiDou's ephemerides use CGCS2000's rotation rate and BeiDou time (BDT),
# 14 s behind GPS time.
OMEGA = {"G": OMEGA_E, "J": OMEGA_E, "E": OMEGA_E, "C": 7.292115e-5}
BDT_MINUS_GPST_S = -14.0
SYSTEMS = "GEJC"
MASK_DEG = 5.0
C = 299792458.0


def number(text):
    text = text.strip().replace("D", "E").replace("d", "e")
    return float(text) if text else 0.0


def read_nav(path):
    """Kepler ephemerides per satellite: list of dicts."""
    lines = pathlib.Path(path).read_text().splitlines()
    start = next(i for i, l in enumerate(lines) if "END OF HEADER" in l) + 1
    ephs = {}
    i = start
    while i < len(lines):
        line = lines[i]
        sys = line[:1]
        if sys not in "GEJCRSI" or len(line) < 23:
            i += 1
            continue
        count = 4 if sys in "RS" else 8
        record = lines[i : i + count]
        i += count
        if sys not in SYSTEMS:
            continue
        values = [number(record[0][23 + 19 * k : 42 + 19 * k]) for k in range(3)]
        for row in record[1:]:
            values += [number(row[4 + 19 * k : 23 + 19 * k]) for k in range(4)]
        names = [
            "af0", "af1", "af2", "iode", "crs", "dn", "m0", "cuc", "e", "cus", "sqrta",
            "toe", "cic", "omega0", "cis", "i0", "crc", "omega", "omegadot", "idot",
            "codes", "week", "l2p", "accuracy", "health", "tgd", "iodc",
        ]
        eph = dict(zip(names, values))
        eph["system"] = sys
        ephs.setdefault(line[:3].replace(" ", "0"), []).append(eph)
    return ephs


def beidou_geo(prn):
    """BeiDou's geostationary satellites (the BeiDou ICD's list)."""
    return prn <= 5 or 59 <= prn <= 63


def sat_position(eph, sys, tow, prn=0):
    """ECEF of the satellite at GPS time of week `tow` (no light-time)."""
    if sys == "C":
        tow += BDT_MINUS_GPST_S
    a = eph["sqrta"] ** 2
    tk = tow - eph["toe"]
    if tk > 302400:
        tk -= 604800
    elif tk < -302400:
        tk += 604800
    n = math.sqrt(MU[sys] / a**3) + eph["dn"]
    m = eph["m0"] + n * tk
    e = eph["e"]
    big_e = m
    for _ in range(10):
        big_e = m + e * math.sin(big_e)
    nu = math.atan2(math.sqrt(1 - e * e) * math.sin(big_e), math.cos(big_e) - e)
    phi = nu + eph["omega"]
    du = eph["cus"] * math.sin(2 * phi) + eph["cuc"] * math.cos(2 * phi)
    dr = eph["crs"] * math.sin(2 * phi) + eph["crc"] * math.cos(2 * phi)
    di = eph["cis"] * math.sin(2 * phi) + eph["cic"] * math.cos(2 * phi)
    u = phi + du
    r = a * (1 - e * math.cos(big_e)) + dr
    inc = eph["i0"] + di + eph["idot"] * tk
    x, y = r * math.cos(u), r * math.sin(u)
    w = OMEGA[sys]
    if sys == "C" and beidou_geo(prn):
        # In an inertial frame tilted by -5 deg about x, then turned with
        # the Earth.
        omega = eph["omega0"] + eph["omegadot"] * tk - w * eph["toe"]
        gx = x * math.cos(omega) - y * math.cos(inc) * math.sin(omega)
        gy = x * math.sin(omega) + y * math.cos(inc) * math.cos(omega)
        gz = y * math.sin(inc)
        c5, s5 = math.cos(math.radians(-5)), math.sin(math.radians(-5))
        gy, gz = c5 * gy + s5 * gz, -s5 * gy + c5 * gz
        cr, sr = math.cos(w * tk), math.sin(w * tk)
        return (gx * cr + gy * sr, -gx * sr + gy * cr, gz)
    omega = eph["omega0"] + (eph["omegadot"] - w) * tk - w * eph["toe"]
    return (
        x * math.cos(omega) - y * math.cos(inc) * math.sin(omega),
        x * math.sin(omega) + y * math.cos(inc) * math.cos(omega),
        y * math.sin(inc),
    )


def best_ephemeris(candidates, tow):
    if candidates and candidates[0].get("system") == "C":
        tow += BDT_MINUS_GPST_S
    healthy = [e for e in candidates if e["health"] == 0] or candidates
    return min(healthy, key=lambda e: abs(((tow - e["toe"] + 302400) % 604800) - 302400))


def az_el(rx, lat, lon, sat):
    d = [s - r for s, r in zip(sat, rx)]
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    east = -so * d[0] + co * d[1]
    north = -sl * co * d[0] - sl * so * d[1] + cl * d[2]
    up = cl * co * d[0] + cl * so * d[1] + sl * d[2]
    return math.degrees(math.atan2(east, north)) % 360, math.degrees(
        math.atan2(up, math.hypot(east, north))
    )


def read_obs(path, every=1.0):
    """L1 code and C/N0 per satellite at the epochs a multiple of `every`
    seconds apart: {tow: {sat: (pseudorange_m, cn0)}} (either may be None)."""
    code_index, snr_index = {}, {}
    epochs = {}
    with open(path) as f:
        for line in f:
            if "SYS / # / OBS TYPES" in line and line[0] != " ":
                sys = line[0]
                types = line[7:58].split()
                code_index[sys] = next((k for k, t in enumerate(types) if t.startswith("C1")), None)
                snr_index[sys] = next((k for k, t in enumerate(types) if t.startswith("S1")), None)
            if "END OF HEADER" in line:
                break
        current = None
        for line in f:
            if line.startswith(">"):
                parts = line[1:].split()
                y, mo, d, h, mi = (int(v) for v in parts[:5])
                sec = float(parts[5])
                # GPS time of week (the run is within one week, 2018-12-19).
                days = (datetime.date(y, mo, d) - datetime.date(1980, 1, 6)).days
                tow = (days % 7) * 86400 + h * 3600 + mi * 60 + sec
                whole = round(tow / every) * every
                current = {} if abs(tow - whole) < 0.01 else None
                if current is not None:
                    # The receiver's own time tag, which may be off whole
                    # seconds (the u-blox tags 2 ms late).
                    current["_tag"] = tow
                    epochs[round(whole)] = current
                continue
            if current is None or line[:1] not in SYSTEMS:
                continue
            field = lambda k: (
                None if k is None or not line[3 + 16 * k : 17 + 16 * k].strip()
                else number(line[3 + 16 * k : 17 + 16 * k])
            )
            code, cn0 = field(code_index.get(line[0])), field(snr_index.get(line[0]))
            if code is not None or cn0 is not None:
                current[line[:3].replace(" ", "0")] = (code, cn0)
    return epochs


def sat_clock_m(eph, sys, tow):
    if sys == "C":
        tow += BDT_MINUS_GPST_S
    dt = ((tow - eph["toe"] + 302400) % 604800) - 302400
    return C * (eph["af0"] + eph["af1"] * dt)


def range_m(eph, sys, prn, tow, rx):
    """Geometric range from the satellite at emission to `rx` (ECEF) at GPS
    time `tow`, with the Earth's rotation during the flight."""
    rho = 2.0e7
    for _ in range(3):
        pos = sat_position(eph, sys, tow - rho / C, prn)
        theta = OMEGA_E * rho / C
        pos = (
            pos[0] * math.cos(theta) + pos[1] * math.sin(theta),
            -pos[0] * math.sin(theta) + pos[1] * math.cos(theta),
            pos[2],
        )
        rho = math.dist(pos, rx)
    return rho, pos


def clock_s(epoch, ephs, tow_tag, rx):
    """The receiver's clock offset (s) from its pseudoranges: the median of
    code minus range plus satellite clock, good to the few meters of
    atmosphere, which is all the time tag needs."""
    offsets = []
    for sat, value in epoch.items():
        if sat == "_tag" or value[0] is None or sat not in ephs:
            continue
        code = value[0]
        eph = best_ephemeris(ephs[sat], tow_tag)
        rho, _ = range_m(eph, sat[0], int(sat[1:]), tow_tag, rx)
        offsets.append(code - rho + sat_clock_m(eph, sat[0], tow_tag))
    offsets.sort()
    return offsets[len(offsets) // 2] / C if offsets else 0.0


def interpolate(reference, times, tow):
    """The reference (lat, lon, h, x, y, z) at `tow`, linearly interpolated."""
    k = bisect.bisect_left(times, tow)
    if k == 0 or k >= len(times) or times[k] - times[k - 1] > 0.2:
        return None
    w = (tow - times[k - 1]) / (times[k] - times[k - 1])
    return tuple(a + w * (b - a) for a, b in zip(reference[k - 1][1:], reference[k][1:]))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=pathlib.Path)
    parser.add_argument("output", type=pathlib.Path)
    args = parser.parse_args()
    ephs = read_nav(args.run / "base.nav")
    obs = read_obs(args.run / "rover_ublox.obs")
    base_path = args.run / "base_trimble.obs"
    base = read_obs(base_path) if base_path.exists() else {}
    base_rx = None
    if base:
        with open(base_path) as f:
            for line in f:
                if "APPROX POSITION XYZ" in line:
                    base_rx = tuple(float(v) for v in line[:42].split())
                    break
    reference = []
    with open(args.run / "reference.csv") as f:
        rows = csv.reader(f)
        next(rows)
        for r in rows:
            reference.append(tuple(float(v) for v in (r[0], r[2], r[3], r[4], r[5], r[6], r[7])))
    times = [r[0] for r in reference]
    rows = []
    for tow in sorted(obs):
        epoch = obs[tow]
        at_tag = interpolate(reference, times, epoch["_tag"])
        if at_tag is None:
            continue
        # The pseudoranges were measured at the true time of the receiver's
        # tag: the tag less its clock offset. Satellites move up to 800 m/s
        # in range, so a millisecond matters.
        rover_t = epoch["_tag"] - clock_s(epoch, ephs, epoch["_tag"], at_tag[3:])
        truth = interpolate(reference, times, rover_t)
        if truth is None:
            continue
        lat, lon, h, x, y, z = truth
        rx = (x, y, z)
        base_epoch = base.get(tow)
        base_t = (
            base_epoch["_tag"] - clock_s(base_epoch, ephs, base_epoch["_tag"], base_rx)
            if base_epoch and base_rx
            else None
        )
        for sat, candidates in sorted(ephs.items()):
            eph = best_ephemeris(candidates, tow)
            pos = sat_position(eph, sat[0], tow - 0.075, int(sat[1:]))
            # Earth rotation during the signal's flight.
            theta = OMEGA_E * 0.075
            pos = (
                pos[0] * math.cos(theta) + pos[1] * math.sin(theta),
                -pos[0] * math.sin(theta) + pos[1] * math.cos(theta),
                pos[2],
            )
            az, el = az_el(rx, math.radians(lat), math.radians(lon), pos)
            if el < MASK_DEG:
                continue
            code, cn0 = epoch.get(sat, (None, None))
            # Between-receiver single difference: the rover's code minus its
            # true range, less the base's. The satellite clock and orbit
            # cancel, and over the 9 km to the base so does nearly all of the
            # atmosphere: what remains is the rover's multipath and NLOS
            # delay, its noise and the two receivers' clocks (common to every
            # satellite of a system at an epoch).
            single_difference = ""
            base_code = base_epoch.get(sat, (None, None))[0] if base_t else None
            if code is not None and base_code is not None:
                rover_range, _ = range_m(eph, sat[0], int(sat[1:]), rover_t, rx)
                base_range, _ = range_m(eph, sat[0], int(sat[1:]), base_t, base_rx)
                single_difference = f"{(code - rover_range) - (base_code - base_range):.3f}"
            rows.append(
                [tow, lat, lon, h, sat, f"{az:.2f}", f"{el:.2f}",
                 "" if cn0 is None else cn0, single_difference]
            )
    # Satellites the receiver never tracked anywhere on the drive say nothing
    # about the street: its 2018 firmware decoded neither BeiDou's
    # geostationary satellites nor the then-new BDS-3.
    tracked = {r[4] for r in rows if r[7] != ""}
    dropped = sorted({r[4] for r in rows} - tracked)
    rows = [r for r in rows if r[4] in tracked]
    with open(args.output, "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(
            ["tow_s", "lat_deg", "lon_deg", "height_m", "sat", "az_deg", "el_deg", "cn0_dbhz",
             "code_sd_m"]
        )
        w.writerows(rows)
    written = len(rows)
    differenced = sum(1 for r in rows if r[8] != "")
    print(f"never tracked, left out: {' '.join(dropped) or 'none'}")
    print(
        f"wrote {args.output}: {written} satellite-epochs over {len(obs)} epochs, "
        f"{differenced} with a code single difference to the base"
    )


if __name__ == "__main__":
    main()
