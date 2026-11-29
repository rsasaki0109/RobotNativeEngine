- `rne_gnss`: real-sky constellations (`RinexNavigation::constellation_at`,
  `Constellation::from_broadcast`) now drive the receiver with the full broadcast model,
  switching to each satellite's nearest upload, and add the broadcast satellite clock
  (`SatelliteObservation::satellite_clock_m`), so scenarios stay on the real orbits for
  as long as the file has records. `BroadcastEphemeris::harmonics` carries the six
  harmonic corrections, which the libgnss++ adapter now passes on; libgnss++ SPP and RTK
  run on the real IGS sky.
