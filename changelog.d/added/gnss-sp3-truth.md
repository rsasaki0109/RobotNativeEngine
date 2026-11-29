- `rne_gnss::sp3`: `parse_sp3` reads IGS precise orbits and clocks (SP3-c/d) with
  Lagrange interpolation, and `Constellation::with_precise_truth` makes them the truth
  while the receiver keeps the broadcast navigation message, so it suffers the real
  broadcast orbit and clock error. In example 171 this brings the simulated pseudorange
  residuals at TSKB from 25 % to 13 % short of the real ones. The fetch script (`sp3`)
  and the live check cover SP3 files.
