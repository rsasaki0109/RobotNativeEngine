- `rne_slam::HybridLocalizer` can allow for RTK solutions that are off by more than
  they claim (`gnss_error_sigma_m`) and in the same way for a while
  (`gnss_correlation_s`; both off by default): fixes five times a second no longer
  make the estimate certain of an error they share. Example 152 takes it as
  `--gnss-error SIGMA_M,SECONDS`.
  `--realistic` includes it as `0.2,0`.
