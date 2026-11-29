# Example 165: the real GNSS sky from open IGS data

```bash
cargo run -p real_sky_gnss --example 165_real_sky_gnss            # 10 simulated minutes
cargo run -p real_sky_gnss --example 165_real_sky_gnss -- --smoke # 20 s
```

The simulated constellations are idealised slot layouts by default. Real
broadcast ephemerides are open data: the IGS merges every satellite's
navigation message into daily RINEX 3 files (CC BY 4.0). This example reads
an excerpt of `BRDC00IGS_R_20263300000_01D_MN.rnx`
([`assets/gnss/brdc_20261126_0204.rnx`](../../assets/gnss/README.md)),
builds the GPS + Galileo + QZSS + BeiDou sky over Tsukuba at 2026-11-26
03:00 GPS time with `RinexNavigation::constellation_at`, takes the
Klobuchar coefficients from the file header, and runs the same receiver in
open sky and in a 20 m wide north-south street between 40 m glass
buildings, next to the nominal constellation.

```
IGS broadcast ephemerides: 247 records, 105 satellites; real sky has 104 satellites (82 nominal)
Above 10 deg over Tsukuba at 2026-11-26 03:00 GPST: 38

scenario                above    LOS   NLOS   avail   HDOP  p50 [m]  p95 [m]
open sky / nominal       30.1   30.1    0.0    100%   0.51     0.33     0.57
open sky / real          38.9   38.9    0.0    100%   0.45     0.43     0.64
canyon / nominal         30.1    6.2   14.8    100%   1.20     4.21    11.32
canyon / real            38.9    9.0   19.5    100%   0.67     6.95     8.18
```

The real sky has more satellites than the nominal one (the real BeiDou-3
and Galileo fleets include spares, and QZSS has five active satellites),
so in the canyon more of them line up with the street. Checks against
geometry: BeiDou C01, geostationary at 140° E, appears at azimuth 180.1°
and elevation 47.7° (48.2° expected for 36° N), and the QZSS satellites sit
between 24 and 62° over Japan.

It then reads the JMA AMeDAS observation at Tsukuba for the same instant
(12:00 JST = 03:00 UTC; [`assets/weather`](../../assets/weather/README.md))
and makes it the true troposphere (`AtmosphereConfig::truth_weather`):

```
AMeDAS Tsukuba 2026-11-26 12:00 JST: 1017.8 hPa, 12.2 C, 45 % RH, wind 2.3 m/s
zenith troposphere: 2.395 m measured, 2.419 m standard atmosphere (the receiver's model)
open sky / real, standard truth troposphere: mean vertical error +3.142 m
open sky / real, measured truth troposphere: mean vertical error +3.070 m
the measured weather moves the height by -0.071 m
```

The built-in fix is single-frequency, so the ionosphere that the broadcast
Klobuchar model misses dominates its vertical bias; the dry, high-pressure
day removes 2.4 cm of zenith delay, which the fix sees as 7 cm of height.

To use another day, download that day's `BRDC00IGS_R_*_01D_MN.rnx.gz`
from an IGS data centre (for example
`https://igs.bkg.bund.de/root_ftp/IGS/BRDC/<yyyy>/<ddd>/`), decompress it,
and pass its text to `rne_gnss::parse_rinex3_navigation`
(`scripts/fetch_open_geodata.py brdc --date YYYY-MM-DD` does both). The
receiver follows the real records, uploads and satellite clocks for as
long as the file covers.
