# KITTI splat drive and visual-localization closed loop

Examples 160 and 161 (`examples/160_kitti_splat_drive`, package `kitti_splat_drive`) drive an
Ackermann car (`rne_robot::ackermann_kinematics`, pure pursuit) through a 3D Gaussian Splatting
reconstruction of KITTI raw drive 0018. The splat is trained with visloc-rs `gsplat_train` on
camera poses from LiDAR SLAM (lidar_slam), so it is metric and gravity-aligned; its manifest
rotates the z-up SLAM frame -90 deg about X into RNE's y-up frame. The car follows the road
height of the SLAM path.

- **160** renders the car's front camera (KITTI `image_02` pinhole, principal point at the
  centre) and a chase view with the car drawn as a box.
- **161** steers on the car's *estimated* pose: dead reckoning from wheel speed and steering
  (2 % scale error, 0.003 rad/s yaw-rate bias) between visual fixes; every 0.5 s the front
  camera is rendered at the true pose (`--manifest`: RNE's renderer; otherwise visloc-rs
  `gsplat_render_server`) and localized by visloc-rs `basalt_euroc_localize_demo` against a
  map built from splat renders at the SLAM camera poses. Fixes more than 3 m from the
  estimate are rejected (3 m, growing by 0.5 m per second without a fix, so the car can
  recover after a gap). The car starts at a known pose.

**Long routes.** One splat of the whole 2.2 km drive does not fit a CPU renderer's 128 MiB
storage-binding limit, so the route is trained as overlapping stretches (about 400 KITTI
frames each). Both examples take `--segments LIST` instead of `--manifest`: one line per
stretch, `start_frame, manifest[, map_dir]` (relative paths from the list's directory). The
path CSV's sixth column is the KITTI frame; the splat switches when the car's path progress
crosses a segment's start frame. In 161 the splat follows the true pose (it is the world the
camera sees) and the localization map follows the car's own estimate. The parsing lives in the
package's library (`lib.rs`) with unit tests.

**Maps the car can recognise.** A localization map built from `gsplat_render_server` renders
does not match what RNE's renderer shows the car closely enough on stretches b-g (KITTI frames
380-2761): on segment b, 22 of 81 fixes with server-built maps against 34 of 81 with maps whose
colour comes from RNE's own renders. `161 --render-poses TUM --manifest SPLAT --out DIR` renders
the RNE camera at the SLAM camera poses for that; the maps take depth from the server and are
built with `tum_rgbd_save_map --track-keyframes 8 --match-radius-px 12`, which tracks each
landmark over more keyframes (segment d, midpoint queries: 39/39 against 22/39). On repetitive
residential stretches the localizer also needs `--loc-args "--ratio 0.9 --min-inliers 12"`.

Inputs (PLY, path CSV, visloc map) are not in the repository; see lidar_slam
`tools/rne_kitti_splat_drive`.

## Traffic: moving splat actors (example 162)

`rne_render_3dgs` can put movable splats ("actors": a car, a bus, a pedestrian) into a splat
background. `GaussianSplatBackground::from_environment_with_actors(device, environment, actors)`
appends each actor's Gaussians to the background's GPU buffer, hidden at first;
`set_actor_pose(queue, index, Some(&world_from_actor))` rewrites only that actor's range of
the buffer. Because the actor shares the scene's buffer, the viewer depth-sorts its Gaussians
together with the scene's, so it occludes and is occluded by the street correctly. Motion is
rigid with uniform scale; view-dependent colour (spherical harmonics above degree 0) is dropped
for actors, as the harmonics would have to rotate with them. `load_splat_actor(path)` reads an
actor PLY authored in the actor's own frame. Proxy depth (`splat_proxy_depth_from_ply`) does
not include actors.

![A 3DGS render with two added cars next to the real KITTI photo of the same spot; the 3DGS view turning its head at a paused photo; a parked black car pulling out in front of the blue ego car (third-person view, ego camera inset); then a fast-forward over the whole 2.2 km drive, with a minimap of the LiDAR SLAM map](media/kitti-splat-cutin.gif)

The GIF opens at KITTI frame 160: the inset holds the real camera photo, and the main view is
the splat with two actor cars that are not in the photo. At frame 186 the photo stays paused
while the splat, rendered from the same camera pose, turns up to 30 degrees left and right
about the vertical. In the cut-in the lead car (red) and the cut-in car (black) are splats cut
from the scene. The ego car is a CG model turned into splats: the surfaces of the
[CarConcept](https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/CarConcept)
glTF sample (Darmstadt Graphics Group, CC BY 4.0; logos left out) are sampled into flat
Gaussians, about 180 000, with lighting baked into their colour. Cars cut from the street were
seen only from a distance, so they turn blurry this close to the chase camera. The GIF ends
with a fast-forward of the closed-loop run over the whole drive (seven splats), and the
minimap shows where each part sits on the 2.2 km route.

`162_kitti_splat_traffic` uses this for car following. A car cut out of the KITTI 0018 splat
(the Gaussians inside an oriented box around a parked car, about 1000) drives ahead of the ego
car on the SLAM path: it cruises, stops and pulls away; the ego follows with the Intelligent
Driver Model (`kitti_splat_drive::Idm`) and its front camera is rendered with the lead car in
the street.

```text
162_kitti_splat_traffic --manifest SPLAT.toml|--segments LIST --actor CAR.ply --path PATH.csv --out DIR
  [--render-every 0.2] [--duration 40] [--lead-start 22] [--stop-at 14] [--cut-in S]
```

With `--cut-in S` a second copy of the car is parked 2.4 m right of the path at arc length `S`
and pulls out into the lane (2.5 s, smoothstep, heading along its motion) when the ego comes
within 20 m; once it is within 1.3 m of the lane centre it becomes the ego's leader.
`--cut-in-actor PLY` gives the cut-in car its own splat. `--ego-actor PLY` draws the ego car as a splat as well, and `--chase BACK,UP,PITCH` adds a
third-person view from `BACK` m behind the ego along the path (`UP` m above the camera height,
pitched down `PITCH` degrees). Because that camera stays on the recorded path near the recorded
height, the street renders as well as from the front camera; views from higher up do not (the
splat was trained from street level only).

With `--segments` the route can span several splats; each switch reloads the next splat with
the same actors, so the cars carry on across it.

The actor frame is +x forward, +y left, +z up with the origin at the bottom centre; the
example turns it into RNE's y-up car frame. `cut_actor.py` (in the example directory) cuts the Gaussians inside an oriented box out of a
splat PLY into an actor PLY; `--largest-cluster R` keeps only the largest group of Gaussians
linked within `R` m, dropping bins or poles caught in the box. A cut-out car was only ever seen
from the road, so
it looks right from behind and from its kerb-side flank, not from the front.

`mesh_to_actor.py` turns a textured car mesh (glTF/GLB and other formats trimesh reads) into
an actor PLY instead. It samples each part evenly into flat Gaussians (`--spacing`, 2 cm by
default), picks colours from the material names (paint, glass, tyres, rims, lamps; licence
plate textures are dropped), bakes a fixed sun, sky light, paint reflections and a soft contact
shadow into the colours, and leaves out interior parts behind opaque glass. The ego car in the
GIF is the CarConcept glTF sample (CC BY 4.0) made this way:

```sh
pip install trimesh
python3 examples/160_kitti_splat_drive/mesh_to_actor.py CarConcept.glb ego.ply --paint 0.08,0.20,0.50
cargo run --release -p kitti_splat_drive --example 162_kitti_splat_traffic -- ... --ego-actor ego.ply
```

## Splat colour pass fixes

- `rne_render_3dgs` draws the splat through a non-sRGB view of the hybrid target: splat colours
  are display-referred sRGB and were encoded a second time (washed out).
- `third_party/wgpu-3dgs-viewer` (vendored 0.2.0, see its `RNE_PATCH.md`): the shader used 2f as
  the focal length for the 2D covariance and an `exp(-|q|^2)` falloff, drawing every splat
  sqrt(2) too wide. It now follows the Inria EWA splatting (focal f, +0.3 px^2 low-pass, 3-sigma
  quads, `exp(-0.5 q^T Sigma^-1 q)`). Synthetic isotropic splats at 10 m measure 1.52 / 3.58 /
  7.17 px against 1.52 / 3.58 / 7.09 px expected (upstream: 2.04 px for the first).

## Results (KITTI 0018, first 290 m, 7 m/s, CPU lavapipe)

| | visual fixes | cross-track mean / max | estimate error mean / max |
|---|---|---|---|
| odometry only | - | 5.55 / 17.17 m | 5.97 / 17.37 m |
| closed loop, visloc-rs renderer | 65 / 86 | 0.07 / 0.71 m | 0.13 / 0.82 m |
| closed loop, RNE renderer (sqrt(2) workaround) | 52 / 86 | 0.10 / 0.80 m | 0.16 / 0.98 m |
| closed loop, RNE renderer (shader fix) | 59 / 86 | 0.11 / 0.85 m | 0.18 / 0.96 m |

Open-loop localization of 172 RNE front-camera frames: none before the footprint fix,
115 (median 5.2 cm) with a 1/sqrt(2) size workaround, 128 (median 6.2 cm) with the shader fix.

![Car driving itself 2.2 km through the KITTI 0018 splats, steering by camera only](media/kitti-splat-drive.gif)

First the real KITTI photo above the splat render from the same pose; then the drive, the car's
front camera (RNE render) above the LiDAR map with the car steering by visual fixes (orange) and
the same car on wheel odometry only (red); halfway, the car stops and the camera sways 1.5 m
off the recorded path to show the street is 3D. KITTI is CC BY-NC-SA 3.0.

## Results (KITTI 0018, whole drive 2.2 km, seven splats, 7 m/s, CPU lavapipe)

| | visual fixes | cross-track mean / max | estimate error mean / max |
|---|---|---|---|
| odometry only | - | 34.99 / 227.19 m | 115.81 / 388.67 m |
| server-colour maps | 127 / 626 | 6.92 / 66.34 m | 21.04 / 134.44 m |
| RNE-colour maps, 8-keyframe tracks | 412 / 655 | 2.73 / 33.75 m | 3.45 / 31.78 m |
| + ratio 0.9, 12 inliers | 580 / 633 | 0.11 / 0.84 m | 0.25 / 2.54 m |

## A spinning LiDAR in the splat (example 165)

The splat street has no surfaces to ray-cast, but visloc-rs `gsplat_render_server --depth`
renders its depth. Example 165 renders four 90-degree pinhole depth faces around the sensor
(yaw 0, 90, 180, 270 degrees) and sweeps them into a Velodyne HDL-64E-like scan: 64 beams
evenly spread from +2.0 to -24.8 degrees, 1800 azimuth steps, 1-120 m. Each beam reads the
pixel its direction falls in; that pixel's depth over the cosine to the face's axis is the
range. The beam and range model is `kitti_splat_drive::spin_lidar` (unit-tested on a square
room, without a renderer). A sweep is taken at one pose and stamped with it (no motion within
a sweep), with no latency; `--noise-m` adds seeded Gaussian range noise.

```text
cargo run --release -p kitti_splat_drive --example 165_kitti_splat_lidar -- \
  --render-server visloc-rs/target/release/examples/gsplat_render_server --ply SPLAT.ply \
  --poses VELODYNE.tum --out DIR [--face-size 512] [--noise-m 0.02] [--seed 0] [--ground GRD] \
  [--ground-snap 0.3] [--planar-depth]
```

![KITTI 0018 segment c: the real camera photo above the real Velodyne scan (left) and example 165's scan simulated from the depth-supervised splat at the same pose (right), top view, coloured by height](media/kitti-splat-lidar.gif)

The real KITTI photo above the real Velodyne scan (left) and example 165's scan of the
LiDAR-depth-supervised splat at the same pose (right), every fourth frame of segment c, top
view 50 m wide, coloured by height. KITTI is CC BY-NC-SA 3.0.

`--poses` gives the sensor poses in the splat's own z-up frame (TUM: `t x y z qx qy qz qw`,
the sensor's x forward, y left, z up). Each pose writes `NNNNNN.bin` in KITTI's format (f32
x, y, z, intensity 0), which LiDAR tools read directly.

**How close it is to the real Velodyne.** KITTI 0018 segments c and e (frames 762-1158 and
1522-1918), the 25 held-out frames of each (every 8th camera view, not used to train the
splat). Each real return (3-60 m) is compared with the simulated range along its own ray, on
returns inside the front camera's image and outside it:

| splat | segment | in the camera's view: median range error | within 5 % | outside it: median range error |
|---|---|---:|---:|---:|
| photometric only | c | 7.4 % | 39 % | 13.5 % |
| with LiDAR depth supervision | c | 2.5 % | 71 % | 7.7 % |
| photometric only | e | 7.9 % | 39 % | 17.8 % |
| with LiDAR depth supervision | e | 3.4 % | 60 % | 10.8 % |

"With LiDAR depth supervision" is `gsplat_train --depth-prior` with the synced Velodyne scan
projected into each training image (`--depth-weight 10 --depth-every 4`). The splat answers
on 98-100 % of the real returns' rays, also behind the car, where the front camera saw the
street only from further back. The depth-supervised splat was fitted to the same Velodyne
on the training frames, so this measures agreement with that sensor, not an independent
ground truth. Example 165's own scans of segment c lie a median 0.16 m from the nearest real
return (0.25 m for the photometric-only splat); that figure also holds the beam spacing and
the beam layout, which is evenly spread rather than the HDL-64E's own.

**The road from the LiDAR map (`--ground`).** The splat's road is uneven: fitted with a plane
over a 30 x 8 m strip around the car, its simulated returns leave a 6 cm residual against the
real scan's 3 cm, and a third of them lie more than 15 cm off it. A beam meets the road at a
grazing angle, so a few centimetres of height become large range errors, and the real scan's
rings came out as straight streaks across the street. Rendering the planar median depth, a
flatten loss that thinned every splat into a disc, a depth-normal loss, denser LiDAR depth
priors (scans of 11 frames per image) and a sub-pixel depth lookup each left the road error at
6-8 %. So the road comes from LiDAR data instead: `--ground GRD` is a height field in the
splat's frame, and a beam takes its ground hit when the splat gives none, when the ground
comes first, or when the splat's return lies less than 0.3 m (`--ground-snap`) above the ground; everything
standing on the road keeps the splat's range (`GroundHeightField::combine`).

```text
python3 examples/160_kitti_splat_drive/ground_field.py lidar_slam/RUN/map.pcd ground.grd
```

`ground_field.py` reads a point cloud in the splat's frame (a lidar_slam `map.pcd`, binary
compressed or not, or an `.npy` of N x 3 points) and keeps, per 0.25 m cell, the 10th-percentile
height, then the median of its 3 x 3 neighbourhood within 0.3 m of their lowest, so walls and
cars on the road do not lift it.

| splat, segment | in the camera's view | outside it | the road (returns 1.3 m below the sensor) |
|---|---:|---:|---:|
| depth-supervised, c, splat only | 2.5 % | 7.7 % | 6.1 % |
| depth-supervised, c, with `--ground` | 2.3 % | 5.4 % | 3.1 % |
| depth-supervised, e, splat only | 3.4 % | 10.8 % | 9.7 % |
| depth-supervised, e, with `--ground` | 2.5 % | 8.5 % | 3.8 % |

Median range error along each real return's ray, the same 25 held-out frames per segment as
above. For this measurement the height field was built from the scans of the training frames
only, so the held-out frames' own scans are not in it. Example 165's scans of segment c lie a
median 0.13 m from the nearest real return with `--ground` (0.16 m without).

![The real camera photo above three top views of the same frame: the real Velodyne scan, the scan simulated from the splat alone, and with the road from the LiDAR map](media/kitti-splat-lidar-ground.gif)

The real KITTI photo above the real Velodyne scan (left), example 165's scan from the
depth-supervised splat alone (middle) and with `--ground` (right): the rings around the car
come back. Top view 44 m wide, coloured by height. KITTI is CC BY-NC-SA 3.0.

**LiDAR SLAM on the simulated scans.** lidar_slam (RKO-LIO odometry and its graph backend, the
settings that mapped segment c from the real Velodyne) was run on example 165's scans of segment
c instead of the real ones: 199 scans at 5 Hz (every second KITTI frame), the real IMU, the same
stamps. Against the trajectory mapped from the real scans at 10 Hz, after an SE(3) alignment:

| scans (5 Hz) | travelled | trajectory error RMSE | median | max |
|---|---:|---:|---:|---:|
| real Velodyne | 283.4 m | 0.11 m | 0.07 m | 1.04 m |
| example 165, splat only | 285.2 m | 0.24 m | 0.19 m | 0.49 m |
| example 165, `--ground` | 285.1 m | 0.16 m | 0.14 m | 0.30 m |

Both simulated runs complete the 285 m, within 0.6 % of the real run's length. The splat and the
camera poses it was trained on come from a LiDAR SLAM run of the same scans, so this shows the
simulated scans are consistent enough for scan matching, not an independent ground truth.

**Training the splat from the LiDAR's own views.** The camera sees only the front of the car, so
the splat is least accurate where most of the LiDAR's returns are. visloc-rs `gsplat_train
--lidar-views DIR [--lidar-weight 10] [--lidar-every 4]` adds depth-only training views at the
Velodyne: per training frame, four 90-degree faces around the sensor (pitched 11 degrees down,
at the training image size) with that frame's real scan projected in; every fourth step trains
one of them instead of a photo. On the same held-out frames, splat only (without `--ground`):

| segment, LiDAR-view weight | in the camera's view | outside it | the road | held-out photo PSNR |
|---|---:|---:|---:|---:|
| c, none | 2.5 % | 7.7 % | 6.1 % | 20.34 dB |
| c, 1 | 2.6 % | 6.5 % | 5.9 % | 19.73 dB |
| c, 3 | 2.2 % | 5.9 % | 5.5 % | 19.80 dB |
| c, 10 | 2.2 % | 5.7 % | 5.5 % | 19.49 dB |
| e, none | 3.4 % | 10.8 % | 9.7 % | 19.89 dB |
| e, 10 | 2.9 % | 8.5 % | 6.7 % | 19.52 dB |

Outside the camera's view the error drops by a quarter on both segments (with `--ground`: c 5.4
-> 3.7 %, e 8.5 -> 5.1 %). The photos cost 0.4-0.9 dB, already at weight 1, so no weight gives
one splat that is as good for the camera as without the LiDAR views: keep a separate splat for
each sensor, or take weight 3 when one splat must serve both. Example 165's scans of segment c
from the weight-10 splat with `--ground` gave the same SLAM result as the table above (0.16 m).

**The whole drive.** The same test over the whole of KITTI 0018 (frames 2-2678, 2.1 km), each
frame simulated from the nearest of seven segment splats (LiDAR views weight 10, `--ground` from
each segment's training scans), 1339 scans at 5 Hz, against the trajectory mapped from all 2677
real scans at 10 Hz:

| scans (5 Hz) | travelled | trajectory error RMSE | each segment aligned on its own | odometry only |
|---|---:|---:|---:|---:|
| real Velodyne | 2119.4 m | 0.86 m | 0.08-0.17 m | 2.32 m |
| example 165 | 2124.2 m | 4.35 m | 0.14-0.36 m | 4.50 m |

The simulated run completes the drive within 0.2 % of the real run's length, and within each
segment it maps nearly as well as the real scans (lengths over 100 m off by a median 0.10 m, the
real scans 0.07 m). Over the drive it drifts twice as fast, reaching 10 m in the last segment, and
its loop closures fit an order of magnitude worse (median fitness 0.26 against 0.02, 9 loop edges
against 12): where the car comes back, the scans are rendered from another segment's splat and do
not match the first pass as closely as two real scans of the place do.

Two changes close most of that gap. First, a frame where the car comes back (within 3 m of where
it was at least 80 m of travel earlier; 217 of the 1339) is rendered from the splat of the first
pass, at its pose carried into that splat's frame. The loop closures then fit like the real
scans' (median 0.019), but the run still ends 4.4 m off: at the end of the drive, where the car
comes back to the start, the simulated odometry is 10 m off (the real 3-4 m), too far for the
backend's loop registration (0.5 m correspondences) to converge, so that loop never closes. The
simulated odometry's distance is close (0.04-0.15 % longer than the reference trajectory's in
each segment, the real 0.06-0.09 % shorter), and fitting a scale removes none of its error: by the
end of the drive it is 13 m too low (the real 1 m), half of it in the last segment, so the drift
is vertical, not scale. Second, lidar_slam's coarse loop
search (Scan Context candidates with a 3D-BBS initial guess, the values of
`lidarslam_mid360_rko_graph_3dbbs.yaml`) finds that loop, the same settings for both runs:

| scans (5 Hz), coarse loop search | travelled | trajectory error RMSE | max | loop edges |
|---|---:|---:|---:|---:|
| real Velodyne | 2119.5 m | 0.95 m | 2.24 m | 15 |
| example 165, revisits from the first pass | 2125.0 m | 1.29 m | 2.67 m | 11 |
| ... with `--planar-depth` | 2126.0 m | 1.15 m | 2.35 m | 13 |
| ... with `--planar-depth --ground-snap 0.5` | 2125.6 m | 0.92 m | 1.79 m | 12 |

Both runs close the loop from the end of the drive back to its start. With the coarse search the
simulated scans map the drive within 1.4 times the real scans' error, but their odometry alone is
still twice as far off (4.6 m against 2.3 m): the simulated scans need loop closure where the
real ones would not yet. Rendering with `--planar-depth --ground-snap 0.5` (see "Not modelled"
below) brings the mapped drive to the real scans' error (0.92 m against 0.95 m) and the odometry
alone to 4.2 m, ending 9.0 m too low instead of 14.1 m (the real 2.8 m).

**Not modelled.** Intensity is 0: the splat's colour does not predict the Velodyne's intensity
(rank correlation 0.05), and intensity copied from the nearest real map points (0.32) was no
closer than a constant. Every beam that meets the splat returns. Thinning the returns to the
real scans' density per elevation and range brings the per-bin counts close (error 1.5 -> 0.27)
but leaves 17 % fewer points than the real scans, so it is not in the example.

The splat's median depth is range-compressed: against the real return along the same ray (held-out
frames of segments c and f, above the road), near surfaces come back too far (+0.4-0.9 % at 3-10 m)
and far ones too near (-0.5-1.0 % at 45-60 m). As the car drives on, what lies ahead sinks a little
and what lies behind rises, and scan matching reads that as pitch: GICP between consecutive simulated
scans of segment e, started at the true motion, pitches by -0.015 degrees per scan pair on average,
where the real scans show no bias, and over the drive this is the simulated odometry's vertical
drift. Correcting the ranges by the measured compression halves the bias of the returns above the
road; with 1024-pixel faces as well, the whole bias drops by about a third (to -0.0095 degrees per
pair). A splat's centre depth is the
same for every pixel it covers; `--planar-depth` (visloc-rs `gsplat_render_server --planar-depth`)
takes each pixel's depth where its ray passes densest through the splat instead. That removes the
bias of the returns above the road (-0.026 to -0.007 degrees per pair, the real scans -0.006), though
not the range compression, and the whole bias drops to -0.011 degrees per pair; the range errors
against the real scans stay as they were (segment f: 1.9 / 3.3 / 2.1 % in view / outside / road,
against 1.8 / 3.4 / 2.3 % from centre depths). What is left does not come from the ground field: the
returns that take the ground field's hit show no bias (-0.001 degrees per pair), and taking the
splat's returns away from the beams with no ground under them removes the bias (+0.0005), so it comes
with the splat's surfaces standing on and beyond the road, spread over near range and below the
sensor's height. The splat's returns 0.3-0.5 m above the ground carry about half of it:
`--ground-snap 0.5` takes them as the road and the bias drops to -0.006 degrees per pair (a higher
snap does no better), at the cost of flattening kerbs and other objects lower than that.
Neither a range correction fitted on segments c and f (-0.0062 to -0.0067 degrees per pair) nor a
depth-variance loss on the LiDAR views at training time (-0.010, and 8.4 % range error outside the
camera's view against 5.1 %) removed what is left.

**Off the recorded path, and against the real world's map.** On segment e, each odd frame's scan
was localized by GICP against a map of the even frames' real scans, started 0.6 m and 1 degree off.
Real scans land 0.011 m from the truth (median; an optimistic control, the map being the same
sensor's scans). Example 165's scans (`--planar-depth --ground --ground-snap 0.5`) land 0.13 m off
on the recorded path and 0.13-0.16 m off with the sensor moved 0.5-2 m sideways, 93-97 % of them
within 0.3 m and 1 degree: leaving the path costs little. The 0.13 m is the splat's geometry, not
the rendering or the poses: against a map of simulated scans, simulated scans land 0.018 m off; the
error against the real map changes smoothly along the street (lag-1 autocorrelation 0.5, mostly
forward), and the splat's Velodyne poses agree with the real scans' SLAM trajectory to 1-2 cm over
1-10 frames. So a test run entirely in the simulator sees about 0.02 m, while simulated scans
matched to a map of the real place are off by the splat's range error (2-5 %, 0.1-0.3 m at 5-10 m).
