- `rne_gnss::ionex`: `parse_ionex` reads IGS global ionosphere maps (IONEX) and
  `IonexMaps::slant_delay_l1_m` gives the single-layer slant delay;
  `GnssReceiver::set_true_ionosphere` makes them the true ionosphere in place of the
  scaled Klobuchar model. A UPC rapid map excerpt is bundled; example 171 shows the real
  ionosphere does not explain the gap to TSKB's residuals. The fetch script (`gim`) and
  the live check cover IONEX files.
