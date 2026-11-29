# GNSS open data

| File | Source | License |
|------|--------|---------|
| `brdc_20261126_0204.rnx` | Excerpt of the IGS merged broadcast navigation file `BRDC00IGS_R_20263300000_01D_MN.rnx` (2026-11-26), from `https://igs.bkg.bund.de/root_ftp/IGS/BRDC/2026/330/` | International GNSS Service (IGS), CC BY 4.0 |
| `brdc_20261120_0305.rnx` | The same for `BRDC00IGS_R_20263240000_01D_MN.rnx` (2026-11-20), records at 03:00, 04:00 and 05:00 | IGS, CC BY 4.0 |
| `tskb_20261126_0204_5min.rnx` | Observations of the IGS station TSKB (GSI, Tsukuba), `TSKB00JPN_R_20263300000_01D_30S_MO.crx.gz` from `https://igs.bkg.bund.de/root_ftp/IGS/obs/2026/330/`, Hatanaka-decompressed; the epochs at every 5 minutes from 02:00 to 04:00 GPST, records unmodified | IGS, CC BY 4.0 |
| `upc_gim_20261126_0204.inx` | UPC-IonSAT rapid global ionosphere maps `UPC0OPSRAP_20263300000_01D_01H_GIM.INX.Z` (an IGS ionosphere product) from `https://chapman.upc.es/tomion/rapid/2026/330_261126.15min/`, decompressed; the header and the TEC maps of 02:00, 03:00 and 04:00 UTC, unmodified (map count and first/last epoch adjusted) | UPC-IonSAT / IGS, CC BY 4.0 |

The navigation excerpts keep the header lines `rne_gnss` reads (version, ionospheric
corrections, leap seconds) and every GPS, Galileo, QZSS and BeiDou record
whose clock epoch is exactly 02:00, 03:00 or 04:00 on that day (247
records, 105 satellites). Records are unmodified.
