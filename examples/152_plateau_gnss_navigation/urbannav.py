#!/usr/bin/env python3
"""Satellite directions and measured C/N0 along a real drive through Shinjuku.

Reads the UrbanNav Tokyo "Shinjuku" run (IPNL, PolyU; MIT licence): the
u-blox F9P rover's RINEX observations, the broadcast ephemerides and the
Applanix POS LV620 ground truth. Writes, once a second, every GPS, Galileo,
QZSS and BeiDou satellite above the elevation mask with its azimuth and elevation
at the true antenna position, the C/N0 the receiver measured on L1 (B1I
for BeiDou; empty when it did not track the satellite) and the error of its
pseudorange (see `pseudorange_errors`; empty where the base station did not
track the satellite):

    python3 examples/152_plateau_gnss_navigation/urbannav.py \\
        target/urbannav/Shinjuku target/urbannav/shinjuku_sky.csv

Example 152's `--urbannav` then ray traces the same directions through the
PLATEAU model and compares line of sight, NLOS and blocked predictions with
the measured signals. Fetch the four input files from the dataset's
Tokyo_Data.zip (Tokyo_Data/Shinjuku/{reference.csv, base.nav,
rover_ublox.obs, base_trimble.obs}; see https://github.com/IPNL-POLYU/UrbanNavDataset).
"""

import argparse
import bisect
import csv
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
# Satellites that set the receiver clock each epoch: high and strong, so
# almost surely line of sight whatever the city model says.
CLOCK_MIN_EL_DEG = 30.0
CLOCK_MIN_CN0 = 42.0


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


def read_obs(path):
    """L1 (B1I) C/N0 and pseudorange per satellite for whole-second epochs:
    {second: (epoch tow, {sat: (cn0, pseudorange)})}; either may be None."""
    snr_index = {}
    code_index = {}
    epochs = {}
    with open(path) as f:
        for line in f:
            if "SYS / # / OBS TYPES" in line:
                sys = line[0]
                types = line[7:58].split()
                snr_index[sys] = next(
                    (k for k, t in enumerate(types) if t.startswith("S1")), None
                )
                code_index[sys] = next(
                    (k for k, t in enumerate(types) if t.startswith("C1")), None
                )
            if "END OF HEADER" in line:
                break
        current = None
        for line in f:
            if line.startswith(">"):
                parts = line[1:].split()
                y, mo, d, h, mi = (int(v) for v in parts[:5])
                sec = float(parts[5])
                # GPS time of week (the run is within one week, 2018-12-19).
                days = (
                    __import__("datetime").date(y, mo, d)
                    - __import__("datetime").date(1980, 1, 6)
                ).days
                tow = (days % 7) * 86400 + h * 3600 + mi * 60 + sec
                current = {} if abs(tow - round(tow)) < 0.01 else None
                if current is not None:
                    epochs[round(tow)] = (tow, current)
                continue
            if current is None or line[:1] not in SYSTEMS:
                continue

            def field(k):
                if k is None:
                    return None
                text = line[3 + 16 * k : 3 + 16 * k + 14]
                return number(text) if text.strip() else None

            cn0 = field(snr_index.get(line[0]))
            code = field(code_index.get(line[0]))
            if cn0 is not None or code is not None:
                current[line[:3].replace(" ", "0")] = (cn0, code)
    return epochs


def approx_position(path):
    with open(path) as f:
        for line in f:
            if "APPROX POSITION XYZ" in line:
                return tuple(float(v) for v in line[:42].split())
            if "END OF HEADER" in line:
                break
    raise ValueError(f"{path}: no APPROX POSITION XYZ")


def sat_clock_s(eph, sys, tow):
    if sys == "C":
        tow += BDT_MINUS_GPST_S
    dt = ((tow - eph["toe"] + 302400) % 604800) - 302400
    return eph["af0"] + eph["af1"] * dt + eph["af2"] * dt * dt


def geometric_range(eph, sat, rx, tow):
    """Range from the satellite at transmission to `rx` receiving at GPS
    time `tow`, with the Earth's rotation during the flight (Sagnac)."""
    tau = 0.075
    for _ in range(3):
        pos = sat_position(eph, sat[0], tow - tau, int(sat[1:]))
        theta = OMEGA_E * tau
        pos = (
            pos[0] * math.cos(theta) + pos[1] * math.sin(theta),
            -pos[0] * math.sin(theta) + pos[1] * math.cos(theta),
            pos[2],
        )
        rho = math.dist(pos, rx)
        tau = rho / C
    return rho, pos


def receiver_residuals(ephs, sats, rx_at, tag):
    """P + c·dt_sat − ρ per satellite at one receiver, with ρ evaluated at
    the true receive time (the epoch tag less the receiver clock, which the
    u-blox leaves a few milliseconds off): {sat: (residual, unit vector)}."""
    clock_s = 0.0
    out = {}
    for _ in range(2):
        rx = rx_at(tag - clock_s)
        out = {}
        for sat, (_, code) in sats.items():
            if code is None or sat not in ephs:
                continue
            eph = best_ephemeris(ephs[sat], tag)
            rho, pos = geometric_range(eph, sat, rx, tag - clock_s)
            unit = tuple((p - r) / rho for p, r in zip(pos, rx))
            out[sat] = (code + C * sat_clock_s(eph, sat[0], tag) - rho, unit)
        if not out:
            return out
        values = sorted(v for v, _ in out.values())
        clock_s = values[len(values) // 2] / C
    return out


def pseudorange_errors(ephs, rover, base, base_xyz, rover_at, quality):
    """Each rover pseudorange's error, meters: rover minus base (the
    satellite clock, the ionosphere and the troposphere cancel over the 9 km
    between them), minus the true geometry, less the receivers' clock
    difference (per epoch, the median over the high strong GPS satellites,
    `quality`) and each other system's constant bias against GPS (the two
    receivers' code biases differ, by up to 2 m for BeiDou). What remains is the rover's multipath and NLOS delay (plus the
    base's multipath and noise, small in the open). A constant 3-vector
    fitted over the drive takes up the base's position error and the
    antenna's height over the reference point. {(tow, sat): metres}."""
    single = {}
    for second, (tag, sats) in rover.items():
        if second not in base:
            continue
        b_tag, b_sats = base[second]
        r_res = receiver_residuals(ephs, sats, rover_at, tag)
        b_res = receiver_residuals(ephs, b_sats, lambda t: base_xyz, b_tag)
        for sat, (value, unit) in r_res.items():
            if sat in b_res:
                single[(second, sat)] = [value - b_res[sat][0], unit]
    offset = (0.0, 0.0, 0.0)
    for _ in range(3):
        def corrected(key):
            value, unit = single[key]
            return value - sum(u * o for u, o in zip(unit, offset))

        clocks = {}
        for key in single:
            if key[1][0] == "G" and quality(key):
                clocks.setdefault(key[0], []).append(corrected(key))
        clocks = {t: sorted(v)[len(v) // 2] for t, v in clocks.items() if len(v) >= 3}
        bias = {"G": 0.0}
        for sys in "EJC":
            v = sorted(
                corrected(k) - clocks[k[0]]
                for k in single
                if k[1][0] == sys and k[0] in clocks and quality(k)
            )
            bias[sys] = v[len(v) // 2] if v else 0.0
        # Least squares for the offset over the same strong satellites.
        normal = [[0.0] * 3 for _ in range(3)]
        rhs = [0.0] * 3
        for key, (value, unit) in single.items():
            if key[0] not in clocks or not quality(key):
                continue
            r = value - clocks[key[0]] - bias[key[1][0]]
            for i in range(3):
                rhs[i] += unit[i] * r
                for j in range(3):
                    normal[i][j] += unit[i] * unit[j]
        offset = solve3(normal, rhs)
    errors = {}
    for key in single:
        if key[0] in clocks:
            errors[key] = corrected(key) - clocks[key[0]] - bias[key[1][0]]
    print(
        f"pseudorange errors: {len(errors)} satellite-epochs; system biases "
        + " ".join(f"{s} {b:+.2f} m" for s, b in bias.items())
        + f"; fitted offset {math.hypot(*offset):.2f} m"
    )
    return errors


def solve3(a, b):
    det = lambda m: (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )
    d = det(a)
    out = []
    for k in range(3):
        m = [row[:] for row in a]
        for i in range(3):
            m[i][k] = b[i]
        out.append(det(m) / d)
    return tuple(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=pathlib.Path)
    parser.add_argument("output", type=pathlib.Path)
    args = parser.parse_args()
    ephs = read_nav(args.run / "base.nav")
    obs = read_obs(args.run / "rover_ublox.obs")
    base_path = args.run / "base_trimble.obs"
    base = read_obs(base_path)
    base_xyz = approx_position(base_path)
    reference = []
    with open(args.run / "reference.csv") as f:
        rows = csv.reader(f)
        next(rows)
        for r in rows:
            reference.append(tuple(float(v) for v in (r[0], r[2], r[3], r[4], r[5], r[6], r[7])))
    times = [r[0] for r in reference]

    def rover_at(tow):
        k = min(max(bisect.bisect_left(times, tow), 1), len(times) - 1)
        a, b = reference[k - 1], reference[k]
        f = (tow - a[0]) / (b[0] - a[0])
        return tuple(a[i] + f * (b[i] - a[i]) for i in (4, 5, 6))

    elevations = {}
    rows = []
    for tow in sorted(obs):
        k = bisect.bisect_left(times, tow)
        if k >= len(times) or abs(times[k] - tow) > 0.06:
            continue
        _, lat, lon, h, x, y, z = reference[k]
        rx = (x, y, z)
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
            cn0 = obs[tow][1].get(sat, (None, None))[0]
            elevations[(tow, sat)] = (el, cn0)
            rows.append([tow, lat, lon, h, sat, f"{az:.2f}", f"{el:.2f}", "" if cn0 is None else cn0])

    def quality(key):
        el, cn0 = elevations.get(key, (0.0, None))
        return el >= CLOCK_MIN_EL_DEG and cn0 is not None and cn0 >= CLOCK_MIN_CN0

    errors = pseudorange_errors(ephs, obs, base, base_xyz, rover_at, quality)
    for r in rows:
        e = errors.get((r[0], r[4]))
        r.append("" if e is None else f"{e:.2f}")
    # Satellites the receiver never tracked anywhere on the drive say nothing
    # about the street: its 2018 firmware decoded neither BeiDou's
    # geostationary satellites nor the then-new BDS-3.
    tracked = {r[4] for r in rows if r[7] != ""}
    dropped = sorted({r[4] for r in rows} - tracked)
    rows = [r for r in rows if r[4] in tracked]
    with open(args.output, "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["tow_s", "lat_deg", "lon_deg", "height_m", "sat", "az_deg", "el_deg", "cn0_dbhz", "pr_error_m"])
        w.writerows(rows)
    written = len(rows)
    print(f"never tracked, left out: {' '.join(dropped) or 'none'}")
    print(f"wrote {args.output}: {written} satellite-epochs over {len(obs)} epochs")


if __name__ == "__main__":
    main()
