# Weather open data

| Files | Source | License |
|-------|--------|---------|
| `amedas_40336_20261126_09.json`, `amedas_40336_20261126_12.json` | JMA AMeDAS ten-minute observations at Tsukuba (station 40336, 36°03.4′N 140°07.5′E, 25 m), 2026-11-26 09:00-14:50 JST, from `https://www.jma.go.jp/bosai/amedas/data/point/40336/20261126_<hh>.json` | Japan Meteorological Agency, JMA website terms (compatible with CC BY 4.0). 出典：気象庁 |

| `amedas_44262_20261128_06.json` | JMA AMeDAS 八重見ヶ原 (Hachijojima airport, station 44262, 33°06.9′N 139°47.1′E, 92 m), 2026-11-28 06:00-08:50 JST: a rain band with southerly wind up to 19.4 m/s and 9.5 mm in ten minutes | Japan Meteorological Agency, as above |
| `amedas_54396_20261120_12.json` | JMA AMeDAS 三条 (Sanjo, station 54396, 0.9 km from Kita-Sanjo Station), 2026-11-20 12:00-14:50 JST: westerly 2-7 m/s | Japan Meteorological Agency, as above |
| `sanjo_days/amedas_54396_202611{21..27}_12.json` | JMA AMeDAS 三条, 12:00-14:50 JST on 2026-11-21 to 11-27 | Japan Meteorological Agency, as above |

The files are unmodified. Read them with `rne_opendata::parse_amedas_point_json`.
JMA serves only about the last ten days; fetch other days while they are
online with `scripts/fetch_open_geodata.py amedas`.
