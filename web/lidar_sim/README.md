# LiDAR SLAM simulator

A browser page, on Pages at
<https://rsasaki0109.github.io/RobotNativeEngine/lidar_sim/>, that carries a
simulated Livox Mid-360 and its IMU through an office, a warehouse, a road tunnel, a parking
garage or a campus and runs [lidar_slam](https://github.com/rsasaki0109/lidar_slam)'s RKO-LIO
odometry and graph_based_slam backend on what they record, against exact ground
truth. It needs no sensor, bag or ROS.

The split is the one of `web/vio_sim`. The sensors, the scenes and the platforms
are simulation, which is RNE's side. lidar_slam provides the estimators, as
WebAssembly builds of the same C++ its ROS 2 nodes run.

## Files

- `sensor/`: the standalone crate `rne_lidar_sim`, built to WebAssembly by
  `build.sh` (wasm-bindgen) and tested natively. It contains:
  - The scene: boxes (turned about z) and vertical cylinders, z-up. They are cast
    against through a 2D grid as a `LidarRaycaster`; its first hits match brute
    force, as a test checks.
  - A world model, optionally (`mesh.rs`): triangles with a material each. They are cast
    against through a four-wide bounding-volume hierarchy, binned by surface area,
    whose nearest hits match brute force. Each material is an entity with
    `rne_sensor`'s `LidarMaterial`, so its reflectivity sets the intensities.
    The platform cannot pass through its walls (triangles steeper than the slope
    limit): a 0.1 m grid keeps the height ranges they cover in each cell. A
    triangulated scene casts and blocks like its boxes and cylinders, as tests
    check.
  - The platform: speed and turn-rate limits, the bob, sway and nod of a gait, or
    a wheeled platform's vibration.
  - The floor: a ray down under the platform at every IMU sample finds the floor
    within a step (`max_step_m`) of the last one, no steeper than 30°. The
    platform climbs ramps and steps up to that height and stops at anything
    higher, at a steeper slope or at a drop. Obstacles count from a step above
    the floor to 0.3 m above the sensor. Wheeled and legged platforms tilt with
    the floor under their footprint (`tilt_with_floor`); a person holds the
    sensor level. The floor height and tilt are filtered over about 30 ms, so a
    step is climbed in a few samples rather than one.
  - People and vehicles on the move (`movers.rs`, below), none by default.
  - The sensor: `rne_sensor`'s `sample_livox_mid360` (the fitted non-repetitive
    pattern, range noise, detection threshold, near-range blanking and each
    return's time over a moving sweep), returned in the `livox_ros_driver2`
    PointCloud2 layout.
  - The IMU: at 200 Hz, the central differences of the true poses (so they agree
    with them), with seeded white noise and biases.
- `gltf.js`: a glTF binary (.glb) reader and writer, with no DOM, for world
  models (below): the triangles and materials of a model in the simulator's
  z-up frame, and a scene's boxes and cylinders as a GLB.
- `models/`: world models, and the contract a model has to meet
  (`models/README.md`), with a brief per scene for an AI modelling tool.
- `scenes.js`: the five scenes and their routes, and the four platforms.
  - Scenes: an office floor (a ring corridor around rooms, with doors, pillars
    and furniture), a warehouse (rack rows with pallets at random heights, and
    a route through the middle aisles), a campus outdoors (buildings, trees,
    lamp posts, parked cars), a road tunnel (`tunnel.js`, below), and a parking garage of three storeys, one above the
    other on the same plan, with the route up two ramps (16 %) to the open deck and
    back down. A route's points carry a floor height there, and the page cuts the
    view above the storey the platform is on.
  - Platforms: a person walking with the sensor held up, a wheeled robot, a
    trotting quadruped and a fast cart. Each has the lidar_slam RKO-LIO preset
    that fits it.
- `bodies.js`: the bodies of the people, cars and forklifts that move, and what the platforms are
  drawn with: closed surfaces made from curves and sizes, so there is no file to load. The LiDAR
  and the page use the same triangles.
- `movers.js`: how the people, cars and forklifts move (below), which bodies there are of each, and
  which of a scene's paths (`traffic` in `scenes.js`) they take.
- `moving.js`: finds the points on what moves and keeps them from the odometry, if asked to (below).
- `interference.js`: the scan window and the spoofer (below), as the simulated LiDAR takes them.
- `compare.js`: draws the scan beside itself, as it should be and as reported (below).
- `guard.js`: finds the directions in which a scan contradicts those before, and keeps their points
  from the odometry, if asked to (below).
- `brake.js`: stops the platform for what the scan shows, and for what it showed before, if asked to
  (below).
- `autopilot.js`: pure pursuit along a scene's route on the true pose. The
  platform holds still first, while RKO-LIO's initialization levels its map with
  gravity.
- `pipeline.js`: the data path, shared by the workers and the test.
  - `Odometry`: the simulation and RKO-LIO.
  - `Drift`: drift added to its estimates, 0 by default (below).
  - `Backend`: graph_based_slam.
  - `Track`: the truth, the estimates and their errors.
  - `Pipeline`: all three in one thread, for the test.
- `bridge.js`: your own estimator in place of `Odometry` (below), over
  `bridge_client.js`, the connection it shares with `web/vio_sim`.
- `share.js`: settings links and the results file (below), shared with
  `web/vio_sim`.
- `rosbag.js`: a run as a ROS 2 bag (below): an MCAP writer and the CDR
  encoding of the messages it holds, with no DOM. The odometry worker records.
- `worker.js`, `backend_worker.js`: the page runs the odometry and the backend
  in two workers. A loop search can take seconds, and the simulation goes on
  meanwhile; the odometry waits only when it is 50 outputs ahead. The backend
  gets the same outputs in the same order as in `Pipeline`, so the results are
  the same.
- `app.js`, `index.html`: the page.
  - Controls, in English and Japanese.
  - The three.js view: the scene, the current scan, the map coloured by height
    under each submap's pose-graph correction, the ground truth, the odometry
    and SLAM trajectories, and the loop edges.
  - The errors over distance.
- `look.js`: how the view looks: daylight and a sky outdoors, ceiling light indoors, shadows,
  reflections, and a gloss for each material of the bundled models, by its name.
- `surface.js`: the grain of the surfaces, by the materials' names: asphalt, stained concrete,
  grass, leaves, worn paint. Noise in the shaders: no file, no triangle more, and nothing the
  LiDAR sees. The light of the tunnel's lamps is reckoned there too, from those that are there.
- `batch.js`: puts a bundled model's meshes together by material and 40 m square before it is
  drawn. The same picture with 55 to 310 draw calls instead of 66 to 1760, from eight viewpoints
  in the four models.
- `robots.js`: the platforms as they are drawn: a person with the LiDAR, a wheeled robot, a
  quadruped and a cart, whose wheels and legs follow the distance travelled; and the people and
  vehicles of `movers.js`.
- `vendor/three.js`: three.js r186, `OrbitControls` and `GLTFLoader`, only the classes in
  `tools/three_entry.js`, bundled by `tools/make_three.sh`. MIT, see
  `vendor/three.LICENSE`.

## Timing, latency and noise

- Timestamps: one clock from 1 700 000 000 s.
  - IMU samples every 5 ms.
  - LiDAR frames every 0.1 s, stamped at their first firing.
  - Every point carries its absolute emission time, as the Mid-360 driver
    publishes it.
- Latency: none. Each frame is handed over with every IMU sample up to its end.
  The autopilot's command applies from the next IMU sample (5 ms).
- Noise: seeded (the **Random seed** control). The same seed gives the same
  data and the same estimates, which the test checks.
  - LiDAR range noise: `rne_sensor`'s; the page can override it.
  - IMU noise: white noise of 0.002 rad/s and 0.02 m/s² per sample, and constant
    biases of 1σ 0.001 rad/s and 0.02 m/s², scaled by **IMU noise and bias**.
- The simulated IMU sits at the LiDAR's origin (the real Mid-360's is 5 cm
  away), so the odometry's extrinsics are the identity. It reports acceleration
  in g, as the Mid-360's does.

## The road tunnel

Two straight bores of 160 m, out through one and back through the other, with a yard to turn in at
either end. **Tunnel fittings** sets how many of the 198 lamps, jet fans, signs, hydrant cabinets,
emergency exits, cameras, loudspeakers, lane signals, switch boxes and kerb markers are there, from
none to all.

A tunnel is the textbook hard place for LiDAR SLAM. The lining is the same all along, so a scan
gives the height, the distance to the walls and the heading, but not how far in the platform is.
What gives that is what sticks out of the lining, and the portals while they are in range. Take
the fittings away and the odometry slips along the tunnel, taking itself to be slower than it is.

The cart, two laps (842 m), in the detailed model at seed 1. The slip is largest at the far end of
the first bore; on the way back it slips the other way, so part of it cancels:

| Fittings | Largest odometry error on the first lap | Odometry ATE / final | SLAM ATE / final |
|---|---|---|---|
| 100 % | 1.2 m | 0.51 / 1.14 m | 0.35 / 0.12 m, 6 loops |
| 100 %, 8 cars | 1.0 m | 0.93 / 3.09 m | 0.82 / 2.70 m, 6 loops |
| 50 % | 9.1 m | 8.7 / 22 m | 8.6 / 22 m, 6 loops |
| none | 89 m | 41 / 1.3 m | 41 / 1.3 m, 5 loops |

The small final error of the bare tunnel is luck, slips one way and the other that cancelled: look at
the ATE. Over the first lap at seeds 1 to 3, the largest error was 0.8 to 1.2 m with all fittings, 1.0
to 1.4 m with 8 cars as well, 6.7 to 9.1 m with half the fittings and 82 to 98 m with none. The loops
close on the second lap. With all of the fittings each one joined two places within about 4 m of
each other. With half of them one joined places 29 m apart, and in the bare tunnel up to 102 m:
there is nothing to tell them by. The cars, which overtake and so move along the one direction that
is hard to tell, can cost more here than in the other scenes: the SLAM's ATE over the two laps was
0.36 to 0.82 m with 8 of them (seeds 1 to 3). They can be left out (below).

The pipes, cable trays, handrails, gutters and kerbs run from portal to portal without a joint, so
they are there at any setting and tell as little as the lining.

`tunnel.js` generates the detailed model on the page, so there is no file to load and it follows
the slider. The fittings come in a fixed order, spread over the length: a higher setting has the
same ones and some more. The page draws the lining from inside only, and the hill cut away, to
look into the bores from above.

## People and vehicles on the move

**People and vehicles on the move** puts up to 12 of them in the scene: cars and people on the
campus and on the garage's lowest storey, forklifts and people in the warehouse, people in the
office, cars that overtake in the tunnel. At 0, the default, the data and the estimates are those of a world that stands still. A settings link
carries the number; the random seed varies where they start and how fast they are.

There are six cars (a saloon, a hatchback, an SUV, a taxi, a small van and a pickup with cartons),
five people (with a shoulder bag, a backpack or a telephone; in the warehouse with a helmet and a
vest, and a clipboard or a carton) and three loads on the forklifts (cartons, drums, a wrapped
pallet), of 3,500 to 14,500 triangles each. They come in turn.

- Each follows a closed path of its scene on the scene's floor. Ten times a second it looks 3 s ahead and
  slows or stops for the platform, for whoever is ahead on its path, and, a person, for a car or
  a forklift. So a car waits behind the platform in its own lane, and passes it in the next one
  where the two run side by side at least 0.8 m apart; a person waits at a crossing until it has gone.
- In manual driving, running into one stops the platform. It can back away.
- The LiDAR sees each where it is when the ray leaves the sensor (`LidarRaycaster::lidar_raycast_at`),
  so a passing car is smeared over the 0.1 s of a frame, by up to 0.5 m. Walking legs and arms swing.
  Legs, swinging arms and wheels are plain capsules and cylinders to it; only the page gives
  them shoes, hands and spokes.
- The SLAM is not told: what moves goes into the scan matching, and leaves a trail in the map, unless
  it is left out (below).

But for the tunnel (above), they hardly disturb the SLAM here: enough of the world stands still. The ATE in metres, odometry
/ SLAM, in the detailed models (seed 1, the default laps):

| Movers | 0 | 4 | 8 | 12 |
|---|---|---|---|---|
| Office, handheld | 0.044 / 0.044 | 0.034 / 0.034 | 0.041 / 0.040 | 0.041 / 0.041 |
| Warehouse, wheeled | 0.032 / 0.028 | 0.032 / 0.030 | 0.036 / 0.032 | 0.034 / 0.030 |
| Warehouse, cart | 0.029 / 0.029 | 0.027 / 0.028 | 0.029 / 0.028 | 0.034 / 0.034 |
| Campus, cart | 0.099 / 0.105 | 0.082 / 0.089 | 0.107 / 0.107 | 0.073 / 0.068 |
| Campus, handheld | 0.046 / 0.042 | 0.071 / 0.059 | 0.061 / 0.048 | 0.056 / 0.046 |
| Parking garage, wheeled | 0.155 / 0.153 | 0.154 / 0.153 | 0.150 / 0.148 | 0.150 / 0.149 |

One seed each, so differences of a few centimetres either way are not a trend. With 8 movers the
cart's loop on the campus did not close. The platform ran
into nobody in any of these runs. The trails are what remains to be seen: a map for navigation
would have to drop them.

## Leave out what moves

**Leave out what moves** (`moving.js`, off by default) finds the points on people and vehicles that
move, from the scans and the odometry alone: it is told nothing of the movers. RKO-LIO does not
get those points, so they are not in the map either. The page draws them in yellow, and a settings
link carries the switch. Your own estimator gets every point, and so does a recorded bag.

- Where rays went through and nothing stood, space is free. What appears there came.
- Points off the ground are joined into clusters. One that is no larger than a car, stands on the
  ground and largely came into free space moves. Lamps, fans and signs hang, so they are not taken
  for a car that has just come into view.
- A car that drives away ahead shows only its back, which never comes into free space. So clusters
  are followed from scan to scan: one moves if both of its ends do and rays go through where it was.
- What moves is expected in the next scan at its place and with its size, and what is there is taken
  for it: far away a car falls into pieces.

It is made for the tunnel, where the few points missed matter most: a car's back, ahead for a long
time, moves along the one direction that is hard to tell. With 8 cars and the cart's two laps, at
seeds 13 to 18, which it was not tuned on:

| Tunnel, 8 cars, mean of 6 seeds | SLAM ATE | SLAM final |
|---|---|---|
| All points | 0.59 m | 0.44 m |
| Without what it finds | 0.28 m | 0.17 m |
| Without the points truly on the cars | 0.33 m | 0.26 m |

The ATE was lower at each of the six. That it did better than the truth is no merit of its own: six
seeds do not tell the two apart.

Elsewhere it changes little. The mean SLAM ATE without and with it, in metres: 0.29 and 0.28 in the
tunnel without cars (seeds 1 to 6); with 8 movers (seeds 1 to 3) 0.06 and 0.05 in the office, 0.05
and 0.05 in the warehouse, 0.10 and 0.10 on the campus, 0.12 and 0.12 in the garage.

Over the first 50 s at seed 1 with 8 movers, it found 96 % of the points on them in the tunnel and on the campus,
89 % in the office and 86 % in the warehouse, and took 0.1 to 1 % of the other points for moving. So
some of the trails remain in the map. What stands still when it comes into view is not
found until it moves. It takes about 20 ms per scan here, within the time shown for the odometry.

**On real scans it did not help.** Tried unchanged, with the same RKO-LIO, on two drives of
[UrbanNav-HK](https://github.com/IPNL-POLYU/UrbanNavDataset) (a car in Hong Kong traffic, a Velodyne
HDL-32E, about 55,000 points per scan), one run each:

| Drive | Horizontal ATE, all points | Without what it finds |
|---|---|---|
| Tunnel-1, the harbour tunnel, 398 s, 3.15 km | 770.5 m | 768.5 m |
| Medium-Urban-1, the first 400 s, 1.83 km | 1.62 m | 1.73 m |

- In the tunnel the odometry takes itself to stand still while the car drives at 12 m/s, as in the bare
  tunnel here. Leaving out nearly all that is between the walls above the road, vehicles included,
  did not free it either: the tunnel's shape is what fails it, not the traffic.
- In the city, the traffic hardly disturbs the odometry to begin with. The filter finds cars that drive, but
  also takes parts of the road and the pavement for moving, which the flat floors here do not show.
- It took 150 to 270 ms per scan there, with other work running beside it: too slow for 10 scans a second.

So it helps where there is something to tell the way along by and the traffic hides it, as in the
tunnel here. It is a switch of this simulator, not a filter for a real vehicle.

## Change the scan range, spoof the LiDAR

**Scan range and spoofing** holds `rne_sensor`'s optional
[scan window and spoofer](../../docs/LIDAR_SIMULATION.md#scan-window-and-spoofing-optional). They take
effect from the next frame, also while a run goes on. As the page starts, both are off, and the
data are those of the plain Mid-360.

- The window: the horizontal field of view and its direction, the lowest and highest elevation, and
  the longest range.
- The spoofer keeps pace with the platform at 5 m, or closer where a wall is in the way, in the
  direction that is set. It acts within 30° of that. It shows a phantom (a panel of 1.8 by 1.5 m at a
  set distance), removes the returns, or shifts them away. The page draws the phantom's and the
  shifted points in orange. The SLAM and your own estimator are not told.
- A settings link carries the settings of the moment. The results file has every change with its
  time, under `config.interference`. A recorded bag holds the scans as they were spoofed, and the
  settings at its start.

**Compare the scan side by side** (under **View**, `compare.js`) draws only the current scan: the true
one on the left, and on the right the one that the window and the spoofer leave, from the same
camera. The scene is faint edges, the spoofed points are orange, and a red sector shows where the
spoofer acts (it goes on beyond the 9 m that are drawn). It works during a run.

What RKO-LIO makes of it: the office among plain boxes, handheld, one lap, set 5 s into the run.
Odometry ATE / final error in metres:

| | Seed 1 | Seed 2 | Seed 3 |
|---|---|---|---|
| Off | 0.06 / 0.01 | 0.11 / 0.02 | 0.10 / 0.02 |
| Phantom 3 m ahead | 0.13 / 0.21 | 0.12 / 0.20 | 0.10 / 0.16 |
| Removal ahead | 0.18 / 0.34 | 0.17 / 0.31 | 0.20 / 0.29 |
| Shift by 3 m ahead | 1.17 / 1.16 | 1.11 / 1.14 | 1.10 / 1.08 |
| Field of view 90° | 0.27 / 0.07 | 0.22 / 0.02 | 0.11 / 0.00 |
| Longest range 5 m | 8.8 / 12.6 | 8.8 / 14.6 | 8.7 / 14.6 |

### Leave out what contradicts earlier scans

**Leave out what contradicts earlier scans** (`guard.js`, off by default) looks for spoofed returns
with what an odometry has: the scans so far and its own poses. It is not told of the spoofer.

- A point contradicts if its ray went through something that stands, or if it is where rays went
  through and nothing stood. A spoofer falsifies directions, not places, so this is counted in cells
  of 5° in the sensor's frame. Where neighbouring cells go on contradicting, all points of that
  region are left out, true ones too, until it agrees again.
- The page draws what is left out in violet. Spoofed points that stay orange were missed.

The same office runs as above, with it on. Odometry ATE / final error in metres, and the points left
out of all spoofed ones and of all true ones:

| | Seed 1 | Seed 2 | Seed 3 | Spoofed | True |
|---|---|---|---|---|---|
| Off | 0.09 / 0.01 | 0.14 / 0.02 | 0.10 / 0.02 | – | 0.2 % |
| Off, 8 people | 0.13 / 0.42 | 0.11 / 0.02 | 0.06 / 0.02 | – | 0.7–1.0 % |
| Shift by 3 m ahead | 0.16 / 0.38 | 0.15 / 0.51 | 0.23 / 0.13 | 98 % | 9–11 % |
| Shift by 1 m ahead | 0.42 / 0.79 | 0.56 / 0.67 | 0.60 / 0.51 | 26–48 % | 3–4 % |
| Phantom 3 m ahead | 0.18 / 0.53 | 0.17 / 0.47 | 0.17 / 0.28 | 98 % | 2 % |
| Removal ahead | 0.16 / 0.49 | 0.18 / 0.49 | 0.21 / 0.32 | – | 0.5–0.6 % |

The shift by 3 m goes from 1.1 m to what is left if exactly the spoofed points are taken out (0.18,
0.17 and 0.20 m). In the first 90 s of other scenes (seed 4) it goes from 0.12 to 0.03 m in the
warehouse, from 0.22 to 0.05 m in the garage and from 0.59 to 0.20 m on the campus, where 84 % of the
spoofed points are found. It takes 10 to 24 ms per scan in Node.

What it does not do:

- It misses most of a shift by 1 m, which is hard to tell from the odometry's own error, and does not
  help there.
- A phantom hardly disturbs RKO-LIO. Taking its direction out costs more than the phantom does.
- It cannot bring back removed returns.
- It needs some seconds of true scans first. What is false from the start, it takes for the world.

### Stop for what the scan shows

The autopilot follows the route and runs into what stands on it. **Stop for what the scan shows**
(`brake.js`, off by default) brakes for returns in the way of the speed and turn asked for, in manual
driving too. It does not go round. **A crate across the route** puts one 16 m from the start to try it
on, reaching 0.3 m above the sensor. The brake can be switched during a run; it needs RKO-LIO.

- **For what it sees now**: only the current scan counts. A spoofer that hides the crate gets it hit.
- **Also for what it saw before**: it remembers what stood near the way, in the odometry's frame, until
  rays go through the place. When most of the view ahead is gone or farther away in three scans in a
  row, it crawls at 0.2 m/s and forgets nothing until the view comes back. The page draws in green what
  it remembers and no longer sees. Like the guard, it is not told of the spoofer.

Runs up to the crate, among plain boxes, the spoofer ahead and set 4 to 10 s into the run:

| | Sees now | Saw before |
|---|---|---|
| No spoofing | stops | stops |
| Removal | hits it | stops |
| Shift by 1 or 3 m | hits it | stops |
| Phantom 1.5 m ahead, which hides the crate | hits it | stops |
| Removal or shift from the first frame on | – | **hits it** |

That is the wheeled robot in the office, three runs for each. In one run each, the handheld and the
quadruped there and the cart on the campus do the same with removal and a shift by 3 m, from 4 to 6 s
into the run. It stops 0.35 m before the crate without spoofing, and 0.08 to 0.47 m before it with.
Without spoofing it neither stopped nor crawled in a lap of every scene, twelve runs with the platforms
among them. Remembering takes 1 to 6 ms more per scan in Node.

What it does not do:

- It cannot know of what was hidden before it was ever seen.
- A phantom right ahead (0.7 m) still stops it, for as long as it is there.
- While the view stays hidden, it only crawls. Choosing another setting starts it anew.
- It tells a hidden view only where enough returns: ten of the 5° cells ahead.
- People wait for the platform, and the platform stops for them: face to face, neither goes on. That
  ended the run of the office with eight people after 92 m, with both settings.

It is a switch of this simulator to see what spoofing does to a robot, not a safety function.

## Add drift to the odometry

RKO-LIO drifts by centimetres here, so its loops have little to correct. **Drift added to
the odometry** (`Drift` in `pipeline.js`) turns the estimates further to the left with every
metre, by 0 to 8° per 100 m, and moves each deskewed scan with its pose. The backend and the
page get only those. The odometry's errors then include the added drift, its name in the table
says how much, and a settings link carries it. A recorded bag keeps the estimate without it.

The final error in metres, odometry → SLAM, in the detailed models (seed 1, the default laps):

| Added drift per 100 m | 1° | 2° | 4° | 6° | 8° |
|---|---|---|---|---|---|
| Office, handheld | 0.82 → 0.34 | 1.65 → 0.69 | 3.28 → 1.39 | 4.89 → 1.88 | 6.48 → 2.54 |
| Parking garage, cart | 1.86 → 0.12 | 3.70 → 0.05 | 7.35 → 0.65 | 10.9 → 0.62 | 14.4 → 1.14 |
| Warehouse, wheeled | 2.04 → 0.20 | 4.06 → 0.09 | 8.00 → 0.26 | 11.8 → 0.53 | 15.5 → 4.56 |
| Campus, cart | 3.20 → 0.02 | 6.37 → 0.03 | 12.6 → 0.01 | 18.5 → 0.00 | 24.3 → 0.01 |

A loop ties the path to the place it revisits, not to the start: the office's last loop, just
before the end, joins the end of the second lap to the end of the first within 5 cm, and
keeps the error the first lap had there. The campus has one place to close a loop, the end of
its lap, and whether it is found with much drift is partly luck. The row above is seed 1, where it
closed at every drift. Of seeds 1 to 3, all closed it at 2°, two at 2.5° and 3°, and only seed 1
from 3.5° on; where it was missed, the error stayed as it was. Among the plain boxes, seed 1 closed
it up to 2.5° and no longer at 3°.

## Run your own estimator

Under **SLAM**, set **Odometry** to **Your own estimator (WebSocket)**. The page
then sends every scan and its IMU samples to a program on your machine and waits
for the pose, in place of RKO-LIO. Errors, trajectories, the map, loop closure,
the results file and the ROS 2 bag work as before. To try it with the example:

```bash
python3 -m pip install numpy
python3 web/bridge/ndt_lio.py     # listens on ws://127.0.0.1:8765
```

Then press **Start**. [`web/bridge/README.md`](../bridge/README.md) has the
protocol, a template for your own estimator, and what browsers ask before a page
may reach your machine.

- The run is lock-step: the simulation waits for each answer, so a slow
  estimator slows the run and loses no data. The same seed gives it the same
  data every time.
- The truth, the scene and the start pose are never sent.
- The loop closure and the map need the scan in the map frame. The page moves
  each point by the pose at its own time, interpolated between the last two
  answers.
- The settings link carries the choice of estimator but not its address, so
  a link cannot decide where the data goes.
- In the bag, the estimate is on `/estimator/pose` in place of `/rko_lio/pose`.

## Download a run as a ROS 2 bag

Tick **Record the run as a ROS 2 bag (MCAP)** before Start, then **Download bag
(.mcap)**. The download ends the recording; the run goes on. The file is
rosbag2's storage format, so `ros2 bag play run.mcap` feeds any ROS 2 LiDAR or
LiDAR-inertial SLAM exactly what the in-page RKO-LIO got:

| topic | type | contents |
|---|---|---|
| `/livox/lidar` | `sensor_msgs/msg/PointCloud2` | every 0.1 s frame in `livox_ros_driver2`'s layout (x y z intensity tag line, and each point's absolute `timestamp` in ns as a float64), `livox_frame`, stamped at the first point and logged when the frame ends |
| `/livox/imu` | `sensor_msgs/msg/Imu` | 200 Hz, `livox_frame`, acceleration **in g** as the Mid-360's driver publishes it, no orientation |
| `/ground_truth/pose` | `geometry_msgs/msg/PoseStamped` | exact: the sensor's pose in the z-up `world` at every IMU sample |
| `/rko_lio/pose` | `geometry_msgs/msg/PoseStamped` | the in-page RKO-LIO estimate, in its gravity-levelled `odom` map (`/estimator/pose` when your own estimator ran) |

The IMU and the LiDAR share one frame, so the extrinsics are the identity. An
MCAP metadata record, `rne_lidar_sim`, holds the scene, platform, seed, noise
settings and the sensor options. The messages are unchunked, uncompressed and
in log-time order, with no summary section; MCAP readers scan such a file from
the start. A frame is about 0.5 MB, so a minute is about 300 MB. Recording stops
at 1.5 GB, and the page says so. `window.lidarSim.bag()` returns the file as a
Blob for headless use. The test reads a bag back record by record. The Python
`mcap` and `mcap-ros2-support` packages decode it too.

## World models

**3D model** puts a detailed model (glTF binary, `.glb`) in place of the scene's
boxes and cylinders, or beside them with **Keep the boxes and cylinders as well as the model**. The LiDAR
sees the model's triangles with each material's reflectivity. The platform
follows its floor up ramps and steps, and cannot pass through its walls. The page draws it with three.js's glTF loader. At
the start of a run the worker walks the scene's route every 0.1 m, and the page
marks with red dots where the model blocks it. A model comes from a file, or
from `models/<scene>.glb` when the scene has one. **Download the scene's layout (.glb)**
exports the boxes and cylinders in the model's frame and units, as a layout for
modelling. `models/README.md` gives the contract (units, axes, the clear
corridor along each route, materials, the triangle budget) and a brief per scene.

The page starts with the scene's model (1.7 to 3.9 MB to download, compressed). The boxes stand
in while it loads, and stay if it cannot. **Shadows, reflections, surface detail** (`look.js`, `surface.js`) go off by
themselves where the page draws fewer than 10 frames a second. How the page draws a world, and
the platform in it (`robots.js`), changes nothing the LiDAR sees: it scans the model file as it
is, and not its own platform. On a dense screen the view first gets coarser, below 25 frames a
second, down to one pixel per CSS pixel.

Each scene but the tunnel, which makes its own (below), has one, on the floor plan of its boxes, modelled by Codex Astra from the brief and
generated by a script in `models/src/`. Smaller things were added to three of them later:

- `models/office.glb`: furnished rooms and a dressed corridor, things on the desks, coat stands, a
  water cooler, a plotter (181,636 triangles).
- `models/warehouse.glb`: racking with mixed pallet loads, docks, packing and charging areas,
  ladders, trolleys, a stretch wrapper, a tool board (256,596 triangles).
- `models/campus.glb`: eleven different buildings, trees, cars, street furniture, bus
  shelters, vending machines, bicycles, scooters, a roadworks (226,730 triangles).
- `models/garage.glb`: 95 parked cars of six kinds, ramps, ducts, pipes, signs and the
  neighbouring buildings (241,366 triangles).

Against the boxes, at seed 1 and each scene's own number of laps:

| Scene, platform | Boxes: odometry / SLAM ATE | Model: odometry / SLAM ATE |
| --- | --- | --- |
| office, handheld | 0.060 m / 0.061 m, 2 loops | 0.044 m / 0.044 m, 2 loops |
| office, wheeled | 0.235 m / 0.232 m, 2 loops | 0.185 m / 0.185 m, 2 loops |
| office, quadruped | 0.062 m / 0.062 m, 1 loop | 0.029 m / 0.029 m, 2 loops |
| warehouse, wheeled | 0.032 m / 0.034 m, 7 loops | 0.032 m / 0.028 m, 9 loops |
| warehouse, handheld | 0.038 m / 0.034 m, 9 loops | 0.019 m / 0.019 m, 7 loops |
| warehouse, cart | 0.041 m / 0.038 m, 7 loops | 0.029 m / 0.029 m, 7 loops |
| campus, cart | 0.495 m / 0.374 m, 1 loop | 0.099 m / 0.105 m, 1 loop |
| campus, handheld | 0.435 m / 0.294 m, 1 loop | 0.046 m / 0.042 m, 1 loop |
| campus, quadruped | 0.361 m / 0.306 m, 1 loop | 0.087 m / 0.073 m, 1 loop |
| garage, cart | 0.125 m / 0.124 m, 4 loops | 0.121 m / 0.121 m, 4 loops |
| garage, wheeled | 0.176 m / 0.176 m, 4 loops | 0.155 m / 0.153 m, 6 loops |
| garage, handheld | 0.061 m / 0.057 m, 7 loops | 0.029 m / 0.028 m, 6 loops |
| garage, quadruped | 0.140 m / 0.138 m, 6 loops | 0.115 m / 0.117 m, 6 loops |

On the campus the odometry drifts a quarter as much or less as among plain boxes. Where the
odometry is already within a few centimetres, the loops leave it about as it is.

A frame's simulation takes longer than with the boxes: 46 ms against 29 ms in the office, 55 ms
against 33 ms in the warehouse and 41 ms against 26 ms on the campus, on a slow cloud CPU at its
quietest. That was before the smaller things were added; they make the campus about 8 % slower and
the other two 2 % or less. The page ran at 1.1 to 1.6 times real time there. Building the hierarchy at the start
takes a few seconds.

On the campus with its ground as rolling hills (a heightfield of ±1.5 m, slopes
up to about 9°; `hillyCampus` in the test), one lap at seed 1:

| Platform | Sensor height range | Odometry ATE | SLAM ATE | Final error, odometry | Final error, SLAM |
| --- | --- | --- | --- | --- | --- |
| cart, 3 m/s, tilting | −0.32 to 2.32 m | 0.516 m | 0.336 m | 0.60 m | 0.79 m |
| handheld | −0.05 to 2.65 m | 0.290 m | 0.242 m | 0.83 m | 0.71 m |
| quadruped, tilting | −0.88 to 1.78 m | 0.371 m | 0.328 m | 0.76 m | 0.71 m |

The loop at the end lowers the ATE of all three, but takes out little of the
final error, and the cart's grows.

Loop closure in the simulator rejects registrations that fit worse than a mean
squared point distance of 2.5 m² (`SIM_BACKEND_PARAMS` in `pipeline.js`;
lidar_slam's demo allows 15). The office as a 32-sided mesh closed a loop
between places 7.4 m apart at 3.5 m². The 1.9° correction over 104 m was within
the drift gate's allowance, and the SLAM's ATE went from 0.08 m to 1.6 m. True
loops here fit to 0.01–0.02 m² indoors and 1.6 m² on the campus.

## Share settings and keep results

**Copy settings link** copies a link that opens this page with the same
settings (scene, platform, driving, laps, the model choice, sensor noise, seed, estimator, SLAM switches and speed; not the view or a model file) and language. The link also stays shown, for copying by hand. The settings
travel in the URL's hash as versioned base64url JSON (`#sim=...`); nothing is
uploaded. Opening a link checks every value against the page's own controls
before it changes any of them: a select's value must be one of its options, and
a slider's or number box's must be within its range and on its step. A select
that depends on an earlier one (a scene's platforms) is checked against the options the
earlier value gives. An unknown control, version or page rejects the whole link;
the page keeps its defaults and shows why. Opening a link does not start a run.
The same seed and settings give the same run, but a later build of the page or
of lidar_slam can give other numbers.

**Download results (.json)** saves the run so far: its settings link, the settings, the odometry's and the SLAM's errors (ATE, final error, loops) and their error over the distance travelled.
`window.lidarSim.results()` returns the same object.

`share.js` is the same file in `web/vio_sim` and `web/lidar_sim`;
`vio_sim.test.mjs` tests it, and `lidar_sim.test.mjs` checks that the copies
match.

## What it shows

Results from `LIDAR_SIM_FULL=1 node --test web/lidar_sim/lidar_sim.test.mjs` at
seed 1, with place recognition (ScanContext), as is the page's default.

| Scene, platform | Distance | Odometry ATE | SLAM ATE | Loops |
| --- | --- | --- | --- | --- |
| office, handheld, 2 laps | 228 m | 0.060 m | 0.061 m | 2 |
| campus, cart at 3 m/s, 1 lap | 327 m | 0.495 m | 0.378 m | 1 |
| warehouse, wheeled, 2 laps | 463 m | 0.032 m | 0.036 m | 5 |

ATE is the error after the best yaw-and-translation alignment. The page draws
the estimates through the start pose only, so the drift on screen is the
estimate's own.

- **Indoors, RKO-LIO alone is already very accurate.** The geometry is clean
  and the walls are near, so a loop has to be good to a centimetre not to do
  harm. Registered by NDT at a 5 m resolution alone, the loops were 6 cm off on
  average, with a good fit, and the SLAM's ATE over 18 runs was 1.4 times the
  odometry's (0.16 m against 0.03 m at worst). The simulator now refines each
  loop with GICP (lidar_slam's `NDT_SMALL_GICP`) and weights the graph as its
  walking preset does: 0.95 times over those runs, the hills and a second seed,
  and at worst 1.13. The NDT has the preset's 2 m cells. With 5 m the simulator's
  errors are the same, but on real MID-360 recordings of three parking garages
  each run closed a loop 1 to 3 m off (lidar_slam's `bench_report`, chapter 68).
- **Outdoors, at 3 m/s, the odometry drifts by half a metre** over the lap.
  Closing the loop at the end brings the final error from 0.47 m to 0.07 m.
- **Loops also correct odometry that has drifted far.** The graph's weights trust the
  odometry to about a centimetre a submap, so once it was metres off, its true loops
  looked like outliers and hardly pulled. When more than half of the loops are held
  back that way, lidar_slam's `soften_odometry_to_loops` lowers the odometry's weight.
  With 2° of heading drift per 100 m added to 17 runs in the detailed models, the final
  error went from 2.0 m to 0.10 m (measured before the smaller things were added; geometric mean; 3.6 m for the odometry), at 8° per
  100 m from 11.7 m to 1.1 m in the 14 runs with loops. The runs in the tables here,
  without added drift, are unchanged. A lone wrong loop within that range is followed.
- **The warehouse's aisles look alike.** Before lidar_slam 3ddfb2f
  (rsasaki0109/lidar_slam#797), ScanContext matched an aisle with its mirror
  image across the warehouse, driven the other way (a 37 m, 167° correction),
  and the SLAM's ATE went from 0.08 m to 0.71 m. lidar_slam's drift gate now
  allows a loop only the correction its heading drift can explain (2% of the
  travel, plus the travel times the correction's rotation, and the rotation
  at most 5° + 0.1° per metre), so look-alikes are rejected and the true loops
  kept.
- **The garage's storeys look alike, too.** They share columns, beams and bays, one
  above the other, so a loop between two of them needs hardly any correction in the
  plane and passes the drift gate. With the cart in the garage's model, three such
  loops, 0.26 to 0.56 m off in height, took the SLAM's ATE to 0.163 m. A scene with
  storeys turns on lidar_slam's `multi_floor_loop_gate` (`sceneBackendParams` in
  `pipeline.js`), which refuses them before any registration: 0.121 m, as the odometry.

## Speed

A frame costs about 30 ms of simulation among boxes and 40 to 55 ms in the models,
2 to 30 ms of odometry and a few ms of backend. In the warehouse's model the
backend takes about 78 ms, most of it registering the place recognition's
candidates. It runs in its own worker, so the simulation does not wait for it,
but above 1× its corrections can come late there. A frame is
100 ms, so all of this is faster than real time; the page reports the ratio. The
scene's raycasts take 0.2 µs a ray natively, as
`cargo test --release -- --ignored --nocapture` shows. In a model of 141,000
triangles, a frame takes 24 ms natively, against 17 ms in the boxes; the
hierarchy builds in 0.3 s.

## Build and run

```bash
web/lidar_sim/build.sh --node             # everything into web/lidar_sim/pkg
python3 -m http.server -d web/lidar_sim 8000   # then open http://127.0.0.1:8000/
node --test web/lidar_sim/lidar_sim.test.mjs   # headless checks
# LIDAR_SIM_PART=1/4 runs a fourth of them, to run the parts side by side.
(cd web/lidar_sim/sensor && cargo test --release)
```

The test also runs the estimator bridge against `web/bridge` with `python3`; the
example's lap needs numpy and is skipped without it.

`build.sh` needs the following:

- Rust with RNE's toolchain. It adds the `wasm32-unknown-unknown` target.
- wasm-bindgen-cli matching `sensor/Cargo.lock`. It installs it if needed.
- Optionally ccache. The SLAM's builds for the page and for the test then share
  what they compile.
- Emscripten with lidar_slam's header-only dependencies. Without
  `$WASM_INCLUDE_DIR`, lidar_slam's `web/install_wasm_toolchain.sh` installs
  them with apt-get (Ubuntu 24.04).

To build the SLAM, it fetches the lidar_slam commit in `LIDARSLAM_REV`, or uses
a checkout in `$LIDARSLAM_DIR`. It runs that commit's `web/build_wasm.sh` and
`web/build_wasm_backend.sh` and copies its browser-demo parameters. To move to a
newer lidar_slam, change `LIDARSLAM_REV` and rerun the test. The C API is the one
in lidar_slam's `web/slam_web.cpp` and `web/slam_backend_web.cpp`.

The Pages workflow (`.github/workflows/pages.yml`) does the following on every
pull request that touches this directory:

- checks the sensor crate (fmt, clippy for both targets, tests);
- builds everything;
- runs the headless test, which gates the office's first lap and the campus;
- publishes the page under `lidar_sim/`.
