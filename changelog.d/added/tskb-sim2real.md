- `rne_gnss::parse_rinex3_observation` reads real receiver observations (RINEX 3), and
  `RinexEphemeris::tgd_s` the broadcast group delay. Example 171 compares the simulated
  receiver with the IGS station TSKB under the same real sky: a fit to TSKB's C/N0 brings
  the antenna model from 2.7 dB to 0.5 dB off, both track the same satellites, and real
  pseudorange residuals are about a quarter larger than simulated ones.
  `scripts/fetch_open_geodata.py igsobs` and the live check cover IGS observation files.
