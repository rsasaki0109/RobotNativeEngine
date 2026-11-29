# Weather open data

| Files | Source | License |
|-------|--------|---------|
| `amedas_40336_20261126_09.json`, `amedas_40336_20261126_12.json` | JMA AMeDAS ten-minute observations at Tsukuba (station 40336, 36°03.4′N 140°07.5′E, 25 m), 2026-11-26 09:00-14:50 JST, from `https://www.jma.go.jp/bosai/amedas/data/point/40336/20261126_<hh>.json` | Japan Meteorological Agency, JMA website terms (compatible with CC BY 4.0). 出典：気象庁 |

The files are unmodified. Read them with `rne_opendata::parse_amedas_point_json`.
JMA serves only about the last ten days; fetch other days while they are
online with `scripts/fetch_open_geodata.py amedas`.
