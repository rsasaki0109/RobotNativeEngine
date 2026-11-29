# Terrain open data

| Files | Source | License |
|-------|--------|---------|
| `gsi_dem_png/14/{14567,14568}/{6420,6421}.png` | GSI elevation tiles (標高タイル, `dem_png`, DEM10B) around Mt. Tsukuba, from `https://cyberjapandata.gsi.go.jp/xyz/dem_png/14/<x>/<y>.png` | Geospatial Information Authority of Japan, GSI content terms (compatible with CC BY 4.0). 出典：国土地理院 |

The tiles are unmodified. Decode them with `rne_opendata::decode_gsi_png`; fetch
other areas with `scripts/fetch_open_geodata.py dem`.
