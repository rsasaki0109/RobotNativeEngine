# GNSS open data

| File | Source | License |
|------|--------|---------|
| `brdc_20261126_0204.rnx` | Excerpt of the IGS merged broadcast navigation file `BRDC00IGS_R_20263300000_01D_MN.rnx` (2026-11-26), from `https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/330/` | International GNSS Service (IGS), CC BY 4.0 |
| `brdc_20261120_0305.rnx` | The same for `BRDC00IGS_R_20263240000_01D_MN.rnx` (2026-11-20), records at 03:00, 04:00 and 05:00 | IGS, CC BY 4.0 |

The excerpt keeps the header lines `rne_gnss` reads (version, ionospheric
corrections, leap seconds) and every GPS, Galileo, QZSS and BeiDou record
whose clock epoch is exactly 02:00, 03:00 or 04:00 on that day (247
records, 105 satellites). Records are unmodified.
