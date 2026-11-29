- `SignalConfig::fitted_to_cn0` fits the antenna C/N0 pattern to measured samples.
  Example 171 now compares six IGS stations in Japan: each station's own fit brings the
  pattern from 1.8-3.7 dB to 0.4-1.2 dB off, a fit transfers within a receiver make but
  not across makes, and with the real ionosphere and orbits as truth the simulated
  residuals come to 0.5-1.04 times the real ones.
