#!/usr/bin/env python3
"""Fetches open geodata that rne_gnss and rne_opendata read, into target/opendata/.

    # GSI elevation tiles (国土地理院 標高タイル) around a point:
    python3 scripts/fetch_open_geodata.py dem --lat 36.2265 --lon 140.0977 --radius-km 2
    python3 scripts/fetch_open_geodata.py dem --lat 35.6812 --lon 139.7671 --kind dem5a_png --zoom 15

    # The IGS merged broadcast ephemerides (RINEX 3) of one day:
    python3 scripts/fetch_open_geodata.py brdc --date 2026-11-26

    # Observations of an IGS station (needs `pip install hatanaka`):
    python3 scripts/fetch_open_geodata.py igsobs --station TSKB00JPN --date 2026-11-26

    # IGS rapid precise orbits and clocks (SP3, GPS, about a day late):
    python3 scripts/fetch_open_geodata.py sp3 --date 2026-11-26

    # UPC rapid global ionosphere maps (IONEX, hourly):
    python3 scripts/fetch_open_geodata.py gim --date 2026-11-26

    # OpenStreetMap extract of a small box (OSM API; ODbL):
    python3 scripts/fetch_open_geodata.py osm --bbox 138.9511,37.6287,138.9591,37.6351

    # JMA AMeDAS ten-minute weather of one station and day (last ~10 days only):
    python3 scripts/fetch_open_geodata.py amedas --station 40336 --date 2026-11-26

    # Tokyo's airborne laser point cloud (23 wards, 2023 survey), 1/500 sheets:
    python3 scripts/fetch_open_geodata.py tokyopc --sheets 09LD1648 09LD1649

    # Tokyo's register of the trees along metropolitan roads (23 wards):
    python3 scripts/fetch_open_geodata.py gairoju

Elevation tiles land in target/opendata/<kind>/<z>/<x>/<y>.<ext>, the layout
the tile server uses; decode them with rne_opendata::decode_gsi_png (PNG kinds) or
rne_opendata::parse_gsi_txt (`dem`, `dem5a`, `dem5b`). Kinds: dem_png / dem (DEM10B,
zoom <= 14, about 10 m), dem5a_png / dem5a and dem5b_png / dem5b (laser
survey, zoom 15, about 5 m; not everywhere). Tiles outside the coverage
(open sea) are skipped. Source: Geospatial Information Authority of Japan,
under the GSI content terms (compatible with CC BY 4.0); credit
"出典：国土地理院" when redistributing.

The broadcast file lands in target/opendata/brdc/ decompressed; pass its text
to rne_gnss::parse_rinex3_navigation. Source: International GNSS Service
(IGS) via the BKG data centre, CC BY 4.0.

AMeDAS files land in target/opendata/amedas/<station>_<yyyymmdd>_<hh>.json
(eight three-hour files per day); read them with
rne_opendata::parse_amedas_point_json. Station codes are in
https://www.jma.go.jp/bosai/amedas/const/amedastable.json. Source: Japan
Meteorological Agency, JMA website terms (compatible with CC BY 4.0); credit
"出典：気象庁".

Point cloud sheets land in target/opendata/tokyopc/<sheet>.las (about 200 MB
each, 16+ points per square metre, classified, plane rectangular zone IX,
JGD2011, orthometric heights); stream them with rne_opendata::LasPoints and
find the sheets of a place with rne_opendata::sheet_500. Source: Tokyo
Metropolitan Government, 東京都デジタルツイン実現プロジェクト 区部点群データ
(G-Spatial Information Center, tokyopc-23ku-2024), CC BY 4.0.

The street tree register lands in target/opendata/gairoju/tall_trees.csv:
the tall trees (高木) only, as longitude, latitude (JGD2011), trunk girth
(cm), crown width (m), height (m) and species, in UTF-8. It covers the trees
the metropolitan government manages along its roads, not ward roads or parks.
Source: Tokyo Metropolitan Government Bureau of Construction, 都道の街路樹
(https://www.opendata.metro.tokyo.lg.jp/kensetsu/tokyo_gairoju.csv), CC BY;
credit "出典：東京都建設局".
"""

import argparse
import datetime
import gzip
import math
import pathlib
import subprocess
import sys
import urllib.error
import urllib.request

GSI = "https://cyberjapandata.gsi.go.jp/xyz/{kind}/{z}/{x}/{y}.{ext}"
BKG = "https://igs.bkg.bund.de/root_ftp/IGS/BRDC/{year}/{doy:03d}/BRDC00IGS_R_{year}{doy:03d}0000_01D_MN.rnx.gz"
OUT = pathlib.Path("target/opendata")
AGENT = {"User-Agent": "rne-open-geodata-fetch/1"}


def tile_of(z, lat, lon):
    n = 2**z
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n
    return int(x), int(y)


def get(url):
    request = urllib.request.Request(url, headers=AGENT)
    with urllib.request.urlopen(request, timeout=60) as response:
        return response.read()


def fetch_dem(args):
    ext = "png" if args.kind.endswith("_png") else "txt"
    dlat = args.radius_km / 111.0
    dlon = args.radius_km / (111.0 * math.cos(math.radians(args.lat)))
    x0, y0 = tile_of(args.zoom, args.lat + dlat, args.lon - dlon)
    x1, y1 = tile_of(args.zoom, args.lat - dlat, args.lon + dlon)
    count = 0
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            path = OUT / args.kind / str(args.zoom) / str(x) / f"{y}.{ext}"
            if path.exists():
                count += 1
                continue
            url = GSI.format(kind=args.kind, z=args.zoom, x=x, y=y, ext=ext)
            try:
                data = get(url)
            except urllib.error.HTTPError as error:
                if error.code == 404:
                    print(f"no tile {args.zoom}/{x}/{y} (outside coverage)")
                    continue
                raise
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
            count += 1
            print(f"{path} ({len(data)} bytes)")
    print(f"{count} tile(s) of {args.kind} zoom {args.zoom} in {OUT / args.kind}")


def fetch_brdc(args):
    date = datetime.date.fromisoformat(args.date)
    doy = date.timetuple().tm_yday
    url = BKG.format(year=date.year, doy=doy)
    path = OUT / "brdc" / pathlib.Path(url).name.removesuffix(".gz")
    if not path.exists():
        data = gzip.decompress(get(url))
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    print(path)


IGSOBS = "https://igs.bkg.bund.de/root_ftp/IGS/obs/{year}/{doy:03d}/{station}_R_{year}{doy:03d}0000_01D_30S_MO.crx.gz"


def fetch_igsobs(args):
    date = datetime.date.fromisoformat(args.date)
    doy = date.timetuple().tm_yday
    url = IGSOBS.format(year=date.year, doy=doy, station=args.station)
    path = OUT / "igsobs" / pathlib.Path(url).name.replace(".crx.gz", ".rnx")
    if not path.exists():
        try:
            import hatanaka
        except ImportError:
            sys.exit("igsobs needs the hatanaka package: pip install hatanaka")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(hatanaka.decompress(get(url)))
    print(path)


SP3 = "https://igs.bkg.bund.de/root_ftp/IGS/products/{week}/IGS0OPSRAP_{year}{doy:03d}0000_01D_15M_ORB.SP3.gz"


def fetch_sp3(args):
    date = datetime.date.fromisoformat(args.date)
    doy = date.timetuple().tm_yday
    week = (date - datetime.date(1980, 1, 6)).days // 7
    url = SP3.format(week=week, year=date.year, doy=doy)
    path = OUT / "sp3" / pathlib.Path(url).name.removesuffix(".gz")
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(gzip.decompress(get(url)))
    print(path)


GIM = "https://chapman.upc.es/tomion/rapid/{year}/{doy:03d}_{yy:02d}{month:02d}{day:02d}.15min/UPC0OPSRAP_{year}{doy:03d}0000_01D_01H_GIM.INX.Z"


def fetch_gim(args):
    date = datetime.date.fromisoformat(args.date)
    doy = date.timetuple().tm_yday
    url = GIM.format(year=date.year, doy=doy, yy=date.year % 100, month=date.month, day=date.day)
    path = OUT / "gim" / pathlib.Path(url).name.removesuffix(".Z")
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        # gzip reads Unix compress (.Z) files.
        path.write_bytes(subprocess.run(["gzip", "-dc"], input=get(url), capture_output=True, check=True).stdout)
    print(path)


OSM = "https://api.openstreetmap.org/api/0.6/map?bbox={bbox}"


def fetch_osm(args):
    path = OUT / "osm" / ("bbox_" + args.bbox.replace(",", "_") + ".osm")
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(get(OSM.format(bbox=args.bbox)))
    print(path)


TOKYOPC = "https://gic-tokyo.s3.ap-northeast-1.amazonaws.com/2024/dig/lp/{sheet}.zip"


def fetch_tokyopc(args):
    import io
    import zipfile

    for sheet in args.sheets:
        path = OUT / "tokyopc" / (sheet + ".las")
        if not path.exists():
            path.parent.mkdir(parents=True, exist_ok=True)
            with zipfile.ZipFile(io.BytesIO(get(TOKYOPC.format(sheet=sheet)))) as archive:
                member = next(n for n in archive.namelist() if n.lower().endswith(".las"))
                path.write_bytes(archive.read(member))
        print(path)


GAIROJU = "https://www.opendata.metro.tokyo.lg.jp/kensetsu/tokyo_gairoju.csv"


def fetch_gairoju(args):
    import csv
    import io

    path = OUT / "gairoju" / "tall_trees.csv"
    if not path.exists():
        rows = csv.DictReader(io.StringIO(get(GAIROJU).decode("cp932")))
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", encoding="utf-8", newline="") as out:
            writer = csv.writer(out)
            writer.writerow(["lon", "lat", "girth_cm", "crown_m", "height_m", "species"])
            for row in rows:
                if row["区分"] != "高木":
                    continue
                girth = next(v for k, v in row.items() if k.startswith("幹周"))
                writer.writerow(
                    [row["経度"], row["緯度"], girth, row["枝張(m)"], row["樹高(m)"], row["樹種"]]
                )
    print(path)


AMEDAS = "https://www.jma.go.jp/bosai/amedas/data/point/{station}/{day}_{hour:02d}.json"


def fetch_amedas(args):
    day = datetime.date.fromisoformat(args.date).strftime("%Y%m%d")
    for hour in range(0, 24, 3):
        path = OUT / "amedas" / f"{args.station}_{day}_{hour:02d}.json"
        if path.exists():
            continue
        try:
            data = get(AMEDAS.format(station=args.station, day=day, hour=hour))
        except urllib.error.HTTPError as error:
            print(f"{path.name}: HTTP {error.code} (JMA keeps about ten days)")
            continue
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        print(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    dem = sub.add_parser("dem", help="GSI elevation tiles around a point")
    dem.add_argument("--lat", type=float, required=True)
    dem.add_argument("--lon", type=float, required=True)
    dem.add_argument("--radius-km", type=float, default=1.0)
    dem.add_argument("--zoom", type=int, default=14)
    dem.add_argument("--kind", default="dem_png")
    brdc = sub.add_parser("brdc", help="IGS daily broadcast ephemerides")
    brdc.add_argument("--date", required=True, help="YYYY-MM-DD")
    igsobs = sub.add_parser("igsobs", help="IGS station observations (RINEX 3)")
    igsobs.add_argument("--station", required=True, help="9-character name, e.g. TSKB00JPN")
    igsobs.add_argument("--date", required=True, help="YYYY-MM-DD")
    sp3 = sub.add_parser("sp3", help="IGS rapid precise orbits and clocks (SP3)")
    sp3.add_argument("--date", required=True, help="YYYY-MM-DD")
    gim = sub.add_parser("gim", help="UPC rapid global ionosphere maps (IONEX)")
    gim.add_argument("--date", required=True, help="YYYY-MM-DD")
    osm = sub.add_parser("osm", help="OpenStreetMap extract (OSM API, small boxes)")
    osm.add_argument("--bbox", required=True, help="west,south,east,north in degrees")
    amedas = sub.add_parser("amedas", help="JMA AMeDAS ten-minute weather")
    amedas.add_argument("--station", required=True, help="station code, e.g. 40336")
    amedas.add_argument("--date", required=True, help="YYYY-MM-DD (JST)")
    tokyopc = sub.add_parser("tokyopc", help="Tokyo 23-ward laser point cloud sheets (LAS)")
    tokyopc.add_argument("--sheets", nargs="+", required=True, help="1/500 sheets, e.g. 09LD1648")
    sub.add_parser("gairoju", help="Tokyo's register of trees along metropolitan roads")
    args = parser.parse_args()
    {"dem": fetch_dem, "brdc": fetch_brdc, "igsobs": fetch_igsobs, "gim": fetch_gim, "sp3": fetch_sp3, "osm": fetch_osm, "amedas": fetch_amedas, "tokyopc": fetch_tokyopc, "gairoju": fetch_gairoju}[args.command](args)


if __name__ == "__main__":
    sys.exit(main())
