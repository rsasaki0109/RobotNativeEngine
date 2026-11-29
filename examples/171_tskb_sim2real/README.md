# Example 171: the simulated receiver against a real one

```bash
cargo run --release -p tskb_sim2real --example 171_tskb_sim2real
```

TSKB is the IGS reference station operated by GSI in Tsukuba (Trimble
Alloy receiver, AOAD/M_T choke-ring antenna). Its observations for
2026-11-26 02:00-04:00 GPST
([`assets/gnss/tskb_20261126_0204_5min.rnx`](../../assets/gnss/README.md),
every 5 minutes, CC BY 4.0), read with `rne_gnss::parse_rinex3_observation`,
and the broadcast ephemerides of the same hours give a real receiver under
the real sky. The simulated receiver is put at TSKB's coordinates under the
same sky, and both are compared on GPS L1 C/A.

```
TSKB (IGS, Tsukuba) 2026-11-26 02:00-04:00 GPST, GPS L1 C/A, 197 real samples

C/N0 [dB-Hz] by elevation
     elev    TSKB   default  calibrated
 10-20 °     36.2      39.0        36.2
 20-30 °     39.3      40.9        39.7
 30-40 °     43.2      42.9        43.1
 40-50 °     46.6      44.6        46.1
 50-60 °     47.9      45.7        48.1
 60-70 °     49.5      46.8        50.0
 70-80 °     50.2      47.5        51.1
 80-90 °     52.8      47.8        51.9

fit to TSKB: horizon 31.0 dB-Hz, zenith 52.0 dB-Hz (default 36.0 / 48.0)
bin error RMS: default 2.72 dB, calibrated 0.54 dB

GPS above 10°: 7.9 tracked per epoch (TSKB) vs 7.9 (simulated)
pseudorange residual RMS after broadcast corrections and a per-epoch clock:
  TSKB 1.85 m; simulated 1.38 m (ionosphere 1.4 x Klobuchar), 1.42 m (UPC global ionosphere map)
```

* **C/N0.** The default antenna model (36 dB-Hz at the horizon, 48 at the
  zenith) is 2.7 dB off the real station on average across elevation bins:
  too strong low, too weak high. A least-squares fit of the same
  `sin(elevation)` model to TSKB's S1C gives 31.0 / 52.0 dB-Hz, which brings
  the simulation within 0.5 dB. Pass the fitted values as
  `SignalConfig::cn0_horizon_dbhz` / `cn0_zenith_dbhz` to simulate a
  geodetic choke ring; a patch antenna on a robot will differ, and the same
  fit applies to any RINEX file of the receiver to be simulated.
* **Tracking.** Both see 7.9 GPS satellites above 10° per epoch.
* **Pseudorange errors.** After the same single-frequency processing
  (broadcast orbit and clock with group delay, Klobuchar, Saastamoinen, one
  clock per epoch removed), the real residuals have an RMS of 1.85 m and the
  simulated ones 1.38 m: the simulated error budget (satellite errors 0.6 m,
  40 % of the ionosphere left by Klobuchar, thermal noise and multipath) is
  about a quarter too optimistic for this station and hour. The example
  reports this rather than tuning it away.
* **The real ionosphere.** With a UPC global ionosphere map of that hour as
  the truth (`rne_gnss::parse_ionex`, `GnssReceiver::set_true_ionosphere`;
  [`assets/gnss/upc_gim_20261126_0204.inx`](../../assets/gnss/README.md))
  instead of 1.4 x Klobuchar, the simulated residuals barely change (1.42
  m): on this quiet day the ionosphere is not what the simulation misses.

GLONASS is skipped (no GLONASS orbits in `rne_gnss`); GEONET stations can
be compared the same way once their RINEX files are at hand (GSI
distributes them after registration).
