- `rne_gnss::rinex`: `parse_rinex3_navigation` reads real GPS, Galileo, QZSS and BeiDou
  broadcast ephemerides and Klobuchar coefficients from RINEX 3 navigation files (open
  IGS data), and `RinexNavigation::constellation_at` turns them into the real sky of a
  date for the receiver. `assets/gnss/brdc_20261126_0204.rnx` is an IGS excerpt
  (CC BY 4.0); example 165 compares the real and nominal skies over Tsukuba in open sky
  and a street canyon.
