# Pages top page

The root of the GitHub Pages site,
<https://rsasaki0109.github.io/RobotNativeEngine/>: one card each for the
[G1 playground](../rne_web_viewer/README.md) (`g1/`), the
[visual-inertial SLAM simulator](../vio_sim/README.md) (`vio_sim/`), the
[LiDAR SLAM simulator](../lidar_sim/README.md) (`lidar_sim/`), the
[mobile manipulator simulator](../robot_sim/README.md) (`robot_sim/`) and the
[legged robot simulator](../legged_sim/README.md) (`legged_sim/`), with what each
runs, what it exports and what it needs. Static HTML in English and Japanese
(`?lang=ja` / `?lang=en`, else the browser's language); no images, fonts or
other requests.

The G1 playground was the root until this page. Links to the root that carry a
hash (its share links, `#rne=...`, and its anchors) still work: `portal.js`
forwards them to `g1/` with the query and hash unchanged before the page is
drawn, and also when a hash is added while the page is open. This page has no
anchors of its own.

The Pages workflow (`.github/workflows/pages.yml`) checks and builds each page in a
job of its own, side by side, and then assembles the site: this page at the root,
the G1 bundle in `g1/`, the simulators beside it. Each page links back here.

```bash
node web/portal/portal.test.cjs   # forwarding, language, links, both languages
python3 -m http.server -d web/portal 8000
```
