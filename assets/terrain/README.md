# Terrain open data

| Files | Source | License |
|-------|--------|---------|
| `gsi_dem_png/14/{14567,14568}/{6420,6421}.png` | GSI elevation tiles (標高タイル, `dem_png`, DEM10B) around Mt. Tsukuba, from `https://cyberjapandata.gsi.go.jp/xyz/dem_png/14/<x>/<y>.png` | Geospatial Information Authority of Japan, GSI content terms (compatible with CC BY 4.0). 出典：国土地理院 |

| `gsi_dem5a_png/15/{29031,29032}/{12681,12682}.png` | GSI elevation tiles `dem5a_png` (laser survey DEM5A, about 5 m) around Kita-Sanjo Station, Sanjo City | as above |
| `gsi_dem_png/14/{14515,14516}/{6340,6341}.png` | GSI `dem_png` (DEM10B) of the same area, to fill DEM5A's voids over water | as above |

The tiles are unmodified. Decode them with `rne_opendata::decode_gsi_png`; fetch
other areas with `scripts/fetch_open_geodata.py dem`.
