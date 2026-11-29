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
  TSKB 1.85 m; simulated 1.38 m (ionosphere 1.4 x Klobuchar), 1.42 m (UPC global ionosphere map),
  1.60 m (GIM + IGS precise orbits and clocks as truth, no statistical satellite error)

Six IGS stations, same hours, GPS L1 C/A
      receiver / antenna             fit hor/zen |  default  own fit  TSKB fit | res real  res sim
TSKB  TRIMBLE ALLOY / AOAD/M_T      31.0 / 52.0 |  2.72 dB  0.54 dB   0.54 dB |   1.85 m   1.60 m
MIZU  SEPT POLARX5 / SEPCHOKE_B3E6  32.3 / 50.7 |  1.83 dB  0.69 dB   1.18 dB |   2.89 m   1.44 m
USUD  SEPT POLARX5 / AOAD/M_T       25.5 / 50.9 |  3.65 dB  1.22 dB   3.01 dB |   1.69 m   1.75 m
STK2  TRIMBLE ALLOY / TRM59800.00   30.4 / 51.9 |  2.88 dB  1.01 dB   1.01 dB |   1.33 m   1.40 m
CCJ2  TRIMBLE ALLOY / TRM59800.00   29.3 / 51.5 |  2.56 dB  0.42 dB   1.14 dB |   4.39 m   3.23 m
AIRA  TRIMBLE ALLOY / TRM59800.00   30.0 / 51.5 |  2.61 dB  0.68 dB   0.90 dB |   2.75 m   2.29 m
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
* **The real orbits and clocks.** With IGS rapid precise orbits and clocks
  as the truth (`rne_gnss::parse_sp3`, `Constellation::with_precise_truth`;
  [`assets/gnss/igs_rapid_orb_20261126_0045_0515.sp3`](../../assets/gnss/README.md))
  and the statistical satellite error switched off, the receiver suffers the
  real broadcast orbit and clock error of that hour. The simulated residuals
  rise to 1.60 m: the gap to TSKB's 1.85 m shrinks from 25 % to 13 %. What
  is left is the station's own multipath and the centre-of-mass versus
  antenna-phase-centre offset, which this example does not model.

**Six stations.** The same comparison at five more IGS stations in Japan
over the same hours (`assets/gnss/{mizu,usud,stk2,ccj2,aira}_20261126_0204_5min.rnx`),
with the fit now the library's `SignalConfig::fitted_to_cn0`, shows what
transfers:

* The default antenna pattern is 1.8-3.7 dB off every station; each
  station's own fit brings it to 0.4-1.2 dB.
* TSKB's fit transfers to the Trimble Alloy stations with TRM59800
  antennas (STK2, CCJ2, AIRA: 0.9-1.1 dB) but not to USUD's Septentrio
  receiver on the same antenna type (3.0 dB): C/N0 is a receiver's own
  scale, so calibrate on the receiver you simulate.
* With the real ionosphere and orbits as truth, the simulated pseudorange
  residuals match the real ones at USUD and STK2 (within 5 %), are 14-26 %
  short at TSKB, AIRA and CCJ2 (Chichijima, 27° N, also has the largest
  residuals in both), and half the real ones at MIZU. What remains is each
  site's own multipath and surroundings, which open-sky simulation leaves
  out.

GLONASS is skipped (no GLONASS orbits in `rne_gnss`); GEONET stations can
be compared the same way once their RINEX files are at hand (GSI
distributes them after registration).
