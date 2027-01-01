# Active SLAM plan

Status: P0 and P1 done (2026-11-26); P2 next. Target: a robot that is given **no map and no
goals** decides where to go so that the map gets complete and stays
accurate, in a headless deterministic test and a rendered demo.

## What exists and what is missing

RNE already has everything active SLAM drives, except the decision:

| Needed | Already in RNE |
| --- | --- |
| Online SLAM with loop closure | `rne_slam::Slam2d` (scan matching on a likelihood field, `PoseGraph` with loop-closure edges and diagonal information, robust optimization); `rne_slam` 3D LIO and `pose_graph3d` |
| Map with unknown space | `rne_nav::OccupancyGrid` (`-1` unknown, `0` free, `100` occupied) |
| Planning and control | `rne_nav::plan_path` (with `allow_unknown`), costmap layers, DWA, pure pursuit, `drive` |
| Navigating with no map given | example 131: Go2 + Mid-360, `Slam2d` online, A* through unknown space to **hand-given** goals |
| Camera world | example 163 (3DGS street), visloc-rs localization as a subprocess ([VISLOC_NAVIGATION_PLAN.md](VISLOC_NAVIGATION_PLAN.md)) |
| Determinism, replay | `SimClock`, `WorldRandom`, replay hash tests, `xtask ci-headless` |

Missing: **where to go next**. Example 131 still lists its goals by hand.
No frontier extraction, information-gain scoring or loop-closure-seeking
behaviour exists in the repository.

## Boundary

- New crate **`crates/rne_explore`**: exploration decisions only. It reads an
  `OccupancyGrid`, the robot's pose and a pose graph, and returns ranked goal
  poses (or "done"). It does not plan paths, drive or estimate:
  `rne_nav` plans and drives, `rne_slam` estimates.
- Allowed dependencies: `rne_nav`, `rne_slam`, `rne_core`, `rne_ecs`,
  `rne_math`. Not a renderer, physics backend, ROS 2 or visloc-rs. See
  [ADR 036](adr/036-active-slam-crate.md).
- Kept separate from `rne_slam` (estimation and decision have different
  lifecycles and tests) and from `rne_nav` (`rne_nav` must not gain a
  dependency on `rne_slam`).
- Camera-based belief (visloc-rs) enters later through an example crate,
  as in [VISLOC_NAVIGATION_PLAN.md](VISLOC_NAVIGATION_PLAN.md), never through
  `rne_explore`'s dependencies. `rne_explore` sees it only through a trait.
- `publish = false` until the API settles; then it joins
  `PUBLIC_RELEASE_PACKAGES` and the API baseline.

## Design of `rne_explore`

Plain functions over `rne_nav` / `rne_slam` types first, ECS resources and
systems (`resources.rs`, `systems.rs`) once an example needs them.

1. **Frontiers.** Free cells with an unknown 4-neighbour, grouped by
   8-connected flood fill in row-major order (deterministic). Clusters below
   `min_frontier_cells` are dropped. Each cluster yields a goal: the free
   cell nearest its centroid that the inflated costmap allows.
2. **Information gain.** Unknown cells a sensor of range `r` and field of
   view `fov` would see from the goal, by ray casting on the grid. The
   sensor model is a parameter so lidar (360°) and camera (90°) share it.
3. **Cost.** Path length from `plan_path` (not Euclidean, so goals behind
   walls are not favoured), plus a turn term.
4. **Uncertainty (P2).** The pose graph's D-optimality, approximated by the
   weighted tree connectivity `log det` of the reduced weighted Laplacian
   built from `PoseGraphEdge::information`. A *revisit* candidate is a past
   keyframe where a loop closure is likely; its utility is the expected
   `log det` gain of adding that edge. When the gain per metre beats the
   best frontier's, the robot closes the loop first.
5. **Selection.** `utility = gain - lambda * cost` (P1), plus
   `mu * uncertainty_gain` (P2). Ties broken by cell index. Hysteresis: keep
   the current goal until another beats it by `switch_margin`.
6. **Termination.** No reachable frontier cluster left, or a distance or
   time budget spent.
7. **Belief trait (P4).** `trait Belief { pose_covariance(); localizability(pose) }`
   so a camera localizer can say where it would fail to localize (bare
   walls) without `rne_explore` depending on it.

## Phases

Each phase ends with a headless test and a short docs entry.

### P0: frontiers on a fixed grid

- `rne_explore` with frontier extraction, gain, cost and selection on a
  given `OccupancyGrid`.
- Exit: unit tests on hand-made grids (one room, two rooms joined by a
  door, a dead end); the result is identical across runs and platforms.
- Done: `crates/rne_explore` with 12 unit tests. On a room with a dead end
  next to the robot and a doorway onto a hall far from it, nearest-frontier
  picks the dead end and the information-gain policy the hall; hysteresis
  keeps a goal until it is cleared; a closed room is `Done`. Not yet: ECS
  resources and systems (with P1's example), the pose-graph term (P2).

### P1: exploration with lidar SLAM (diff drive)

- New example: a diff-drive robot with a 2D lidar in the warehouse of
  example 127 (`warehouse.rs`: walls, two racks, a column, the office block,
  and pallets in their first day's slots, held fixed), `Slam2d` online, `rne_explore` choosing goals,
  `rne_nav` planning and driving. Ground truth only for scoring.
- Baseline: nearest-frontier (Yamauchi 1997) with the same code, `lambda`
  large and `gain` ignored.
- Metrics: explored free area against distance and time (coverage curve),
  map agreement with the true grid (cell accuracy), ATE of the SLAM
  trajectory, collisions, replay hash.
- Exit: full coverage of the scene with no collisions; the gain-weighted
  policy reaches 95% coverage in less distance than nearest-frontier; two
  runs give the same world hash.
- Done, with one exit criterion not met: example 164
  (`active_slam_explore`), below.

#### P1 result

![Two robots explore the same warehouse from the same start, top-down. Left: nearest frontier; right: information gain. The SLAM map grows from dark unknown to light free floor with black walls; orange frontier cells, a pink goal and a blue path show where each robot is heading; the green trail is the true path, and thin grey outlines are the true walls, racks and pallets. Both finish with the floor mapped; the left map sits visibly off the true outlines, the right one on them.](media/active-slam-explore.gif)

```bash
cargo run --release -p active_slam_explore --example 164_active_slam_explore
```

A diff-drive robot (0.25 m radius, 0.6 m/s) with a 360-beam 4 m LiDAR at
0.5 m and odometry with a 2 % scale error and a yaw bias runs `Slam2d` on
keyframes (0.3 m / 0.3 rad) and steers on the SLAM estimate. Every second
`Explorer::decide` picks a frontier; `Explorer::path_to` gives the path; a
heading-first follower drives it. On a bump (none happened) it backs off
and chooses afresh. Ground truth only scores: coverage is the share of the
true free floor, sampled every 10 cm, that the map knows; SLAM error is the
mean keyframe position error in the map frame, without alignment.

Four starts, one per aisle (start 0 is the GIF):

| start | policy | time | driven | mapped | driven to 90 % | SLAM error |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 0 (-5.0, -2.0) | nearest frontier | 72 s | 35.8 m | 93.0 % | 20.8 m | 0.239 m |
| | information gain | 70 s | 38.2 m | 96.1 % | 18.7 m | 0.113 m |
| 1 (5.0, -2.0) | nearest frontier | 72 s | 36.3 m | 95.7 % | 22.5 m | 0.142 m |
| | information gain | 65 s | 34.9 m | 96.3 % | 25.6 m | 0.070 m |
| 2 (-5.0, 1.9) | nearest frontier | 66 s | 31.2 m | 93.6 % | 21.5 m | 0.125 m |
| | information gain | 54 s | 28.5 m | 96.3 % | 19.2 m | 0.069 m |
| 3 (3.0, 1.5) | nearest frontier | 58 s | 28.1 m | 95.4 % | 23.0 m | 0.181 m |
| | information gain | 62 s | 30.5 m | 96.5 % | 25.7 m | 0.053 m |
| **mean** | nearest frontier | 67 s | 32.8 m | 94.4 % | 21.9 m | 0.172 m |
| | **information gain** | 63 s | 33.0 m | **96.3 %** | 22.3 m | **0.076 m** |

No run collided, and every run ended with `Decision::Done`.

- **Information gain maps more and keeps SLAM tighter, at the same cost.**
  It finishes in the same time and distance and leaves less of the floor
  unmapped on every start. Its SLAM error is lower on all four starts here,
  less than half on average; on the four held-out starts below it is lower
  on two and slightly higher on two (0.077 against 0.072 m, 0.150 against
  0.138 m), and less than half on average again. It sets fewer goals (158
  against 174 over the four starts); a likely reason for the tighter SLAM,
  not measured, is fewer short hops and turns between small frontiers. It
  was not designed for SLAM accuracy; P2 adds that on purpose.
- **Not met: reaching 90 % (or 95 %) coverage in less driving.** The mean
  distance to 90 % is 22.3 m against 21.9 m; start by start it wins two and
  loses two. In a warehouse this small a 4 m LiDAR sees most of an aisle
  from anywhere in it, so the order of the frontiers matters little.
- **The distance weight was chosen on these starts.** A sweep on starts
  0–3 (with a 24 m grid): weight 0.1 / 0.25 / 0.5 / 1 / 2 / 4 drove
  46.9 / 46.1 / 41.6 / 38.9 / 34.5 / 34.6 m in all; small weights chase
  far, large frontiers and drive much more. Weight 4 was then checked on
  four starts not used to choose it ((0, -2), (-2.3, 2), (6, 0),
  (-6.2, -3.9)): 54 s, 28.7 m, 96.0 % mapped, 20.6 m to 90 %, SLAM error
  0.078 m, against 56 s, 26.8 m, 95.2 %, 21.7 m and 0.148 m for nearest
  frontier.
- **Results move with small changes.** Changing only the grid from 24 m to
  32 m moved start 0's nearest-frontier run from 94.0 % to 93.0 % mapped and
  its SLAM error from 0.201 m to 0.239 m. Read the differences in coverage
  speed above as no difference.

What was found and fixed on the way:

- A robot whose estimate drifted into the inscribed band near a wall found
  nothing reachable and stopped exploring: `escape_radius_m`.
- Frontiers chosen by the explorer had no path in `rne_nav::plan_path`,
  which treats inscribed cells differently: `Explorer::path_to`.
- LiDAR bins left empty by the binning of returns were cleared as free
  space through walls, which mapped the outside of the warehouse (and
  inflated coverage by about 1 %): such bins are now skipped.
- `rne_nav::Costmap::cost_at` panicked one cell outside the map.

The gates in `--smoke` and the full run: done, no collision, coverage at
least 92 % (the lowest measured, over all eight starts, is 93.0 %; the
strip between the north pallets and the wall is narrower than the robot
with its clearance, and the LiDAR cannot see over the pallets), SLAM error
under 0.3 m, and a replay with the same hash.

#### Generated worlds and the benchmark

One warehouse and four starts is too little to compare policies, and the
warehouse is too small for a 4 m LiDAR to make the order of frontiers
matter. Example 164 also builds three kinds of building from a seed
(`worlds.rs`, `WorldRandom`; a seed always gives the same world):

- **office**: a 2.2 m corridor with 3–5 rooms on each side, each with a
  1.4 m door, some joined to a neighbour, furniture against the outer wall;
- **loop**: a 20–26 m by 13–17 m ring corridor, 2.2–2.8 m wide, round a
  block with dead-end notches cut into it;
- **maze**: 6–8 by 4–5 cells of 2.6 m carved by a randomized depth-first
  search, with about 12 % of the remaining walls removed so it has loops.

Walls get small bumps (0.24–0.7 m wide, 0.12–0.3 m deep, 1.2–2.5 m apart)
from a separate random stream. Without them `Slam2d` lost the distance
along bare corridors: on seed 0 the maze's SLAM error was 1.0 m (nearest
frontier) and 0.86 m (information gain); with them 0.27 m and 0.16 m.
Tests check, on 20 seeds of each kind, that every start and every room or
cell centre is reachable with the robot's clearance, and that a seed gives
the same world.

```bash
cargo run --release -p active_slam_explore --example 164_active_slam_explore -- --world maze --seed 3
cargo run --release -p active_slam_explore --example 164_active_slam_explore -- --bench 10
```

`--bench 10`, both policies from each world's first start, seeds 0–9
(information gain at distance weight 4, chosen on the warehouse):

| world | policy | time | driven | mapped | driven to 90 % (runs reaching it) | SLAM error | IG better (distance / mapped / SLAM) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| office | nearest frontier | 77 s | 37.2 m | 95.7 % | 30.5 m (10) | 0.131 m | |
| | information gain | 85 s | 42.3 m | 95.5 % | 29.8 m (10) | 0.127 m | 3 / 4 / 5 of 10 |
| loop | nearest frontier | 107 s | 61.2 m | 85.3 % | 50.4 m (2) | 0.696 m | |
| | information gain | 115 s | 65.4 m | 82.9 % | 43.4 m (1) | 0.944 m | 4 / 4 / 2 of 10 |
| maze | nearest frontier | 113 s | 62.2 m | 96.6 % | 54.3 m (10) | 0.228 m | |
| | information gain | 116 s | 64.6 m | 97.1 % | 49.5 m (10) | 0.195 m | 4 / 7 / 7 of 10 |

All 60 runs ended with `Decision::Done`, none collided.

- **The warehouse's halved SLAM error does not generalize.** In the office
  the two policies are even on SLAM error (5 of 10) and coverage, and
  information gain drives 14 % more. In the maze information gain is ahead
  on coverage and SLAM error on 7 of 10 seeds and reaches 90 % about 5 m
  sooner, but drives more in total. On the loop it is worse.
- **The loop breaks SLAM, whichever policy.** SLAM error is 0.3–1.8 m,
  coverage (of the true floor, in the map frame) 72–96 %, and only 3 of 20
  runs reach 90 %: the heading error built up turning the corners is not
  corrected, and `Slam2d`'s loop closure rarely fires when the robot comes
  round (no closure at all in 15 of the 20 runs). That is the failure P2 is for:
  exploration that knows its uncertainty and goes back to close the loop.
- The distance weight 4 was chosen on the warehouse; it was not tuned on
  these worlds.

### P2: uncertainty-aware exploration (active loop closure)

- Pose-graph D-optimality and revisit candidates (design item 4).
- The generated **loop** worlds (P1's benchmark above), where both P1
  policies lose the map: SLAM error 0.7–0.9 m on average. The warehouse
  stays as a check that nothing regresses where SLAM already holds.
- Exit: on `--bench` loop seeds, lower SLAM error and higher coverage than
  both P1 policies, with no loss on the office and maze seeds; the distance
  spent on revisits is reported.

#### P2 result

Configuration: example 164 with `--rebuild-map --submap-loops --revisit`
(map rebuild, verified submap loop closure, longest-loop revisits; all
opt-in, so P1's numbers and the CI replay hash `afcbe980c2c754a1` are
unchanged). Means over 10 seeds (warehouse: 4 starts), against P1:

| world | policy | SLAM err P1 → P2 | mapped P1 → P2 | distance P1 → P2 | closures (bad) |
| --- | --- | --- | --- | --- | --- |
| loop | nearest | 0.696 → 0.667 m | 85.3 → 86.4 % | 61.2 → 87.2 m | 396 (0), both policies |
| loop | information gain | 0.944 → 0.836 m | 82.9 → 83.3 % | 65.4 → 90.8 m | |
| office | nearest | 0.131 → 0.113 m | 95.7 → 96.0 % | 37.2 → 43.5 m | 368 (3) |
| office | information gain | 0.127 → 0.119 m | 95.5 → 95.4 % | 42.3 → 46.9 m | |
| maze | nearest | 0.228 → 0.227 m | 96.6 → 96.6 % | 62.2 → 72.6 m | 416 (2) |
| maze | information gain | 0.195 → 0.211 m | 97.1 → 96.9 % | 64.6 → 79.1 m | |
| warehouse | nearest | 0.172 → 0.129 m | 94.4 → 95.3 % | 32.8 → 35.6 m | 72 (0) |
| warehouse | information gain | 0.076 → 0.065 m | 96.3 → 96.3 % | 33.0 → 37.5 m | |

- On the loop seeds, P2 lowers SLAM error on 7 (nearest) and 8
  (information gain) of 10 seeds and raises coverage on 7 and 6. With
  nearest frontier it beats both P1 policies on error and coverage, so the
  exit is **met for nearest frontier, narrowly**: the mean gain is 4 % in
  error and 1 point in coverage. Information gain improves on its own P1
  (11 % lower error) but stays behind nearest frontier.
- "No loss on office and maze" holds for nearest frontier; information
  gain loses a little on the maze (0.195 → 0.211 m, 97.1 → 96.9 %) and
  0.1 point of office coverage.
- The price is driving: revisits cost 13–15 m per loop run (40 % more
  driving in total), 3 m in the office, 8–10 m in the maze.
- Wrong loop closures, the failure that blocked P2 at first, are down from
  14–43 % to 5 of 1,252 (0.4 %). Without revisits, the loop worlds rarely
  bring the robot back near an old pose (58 closures in 20 runs, 4 bad),
  and the means stay at P1's.

What landed:

- `Slam2d::close_loops_against_submaps(SubmapLoopConfig)`: a closure
  candidate is an earlier keyframe within 2.5 m of the estimate and at
  least 8 m back along the trajectory. The current scan is matched, with a
  1 m window, against a submap of only the keyframes around the candidate;
  the default closure matches against the whole map, which already holds
  the robot's own recent scans, so it mostly confirmed the drifted
  estimate and could not see drift beyond its 0.3 m window. A match is
  rejected when it is degenerate (weaker score curvature under 0.1 of the
  stronger: a corridor), when its correction exceeds 0.3 m plus 5 % of the
  path since the candidate, or when the next keyframes do not confirm it
  (two closures in a row agreeing within 0.15 m). After an accepted
  closure, none is searched for over the next 2 m; corrections under 5 cm
  are added without re-optimizing.
- `Slam2d::rebuild_map_on_loop_closure()`: after a closure that moved the
  graph, re-integrate every keyframe scan at its optimized pose and move
  the live pose to the optimized node. Before it, a closure changed the
  pose graph and nothing else.
- `PoseGraph` factors only each row's envelope in its Cholesky solve. The
  skipped entries are exact zeros, so results are unchanged (examples 127,
  131, 132 and 164 print identical output), but a chain with a few loops
  no longer costs the cube of its length: with frequent closures the
  dense solve had made one loop run take over 20 minutes.
- `Explorer::with_revisits(RevisitConfig)`: once the robot has driven
  `open_loop_m` (15 m) without a closure, it goes back to a pose of its
  trajectory at least `min_loop_m` (6 m) back and within `max_detour_m`
  (15 m) by path, choosing the one that closes the **longest loop for the
  detour** (trajectory length between it and the robot, minus the path
  there). After `max_tries` (3) revisits without a closure it stops
  revisiting until one closes.
- Example 164: flags `--rebuild-map` (raises the default closure's score
  to 0.75), `--submap-loops`, `--loop-min-score`, `--revisit`; reports
  bad loop closures against ground truth (relative pose off by more than
  0.25 m) and why submap closures were rejected.

How it got there (all on the benchmark worlds):

- **Many of `Slam2d`'s loop closures are wrong**, even in the warehouse, at
  the default `loop_min_score` 0.55: on the smoke start, 6 of 12 (nearest
  frontier) and 5 of 26 (information gain). P1 got away with
  this only because closures changed nothing.
- **Rebuilding at score 0.55 is catastrophic.** It spreads the wrong
  closures over the map, so the next scans match against a broken map and
  more closures go wrong: 19 of 31 and 21 of 36 were bad, and SLAM error was
  1.20 m and 13.9 m.
- **At score 0.75 the warehouse is clean**, and rebuilding helps: 0 bad of
  7 and of 20, SLAM error 0.239 → 0.180 m and 0.113 → 0.082 m, and coverage
  93.0 → 95.0 % and 96.1 % (unchanged). Without rebuild, 0.75 still
  accepted 3 bad of 7 and 0 of 20, and 0.85 no fewer (3 of 6, 0 of 18):
  the rebuilt runs, which drive differently, happened to accept none, so
  this is one start, not proof that 0.75 is safe.
  Over all four warehouse starts with rebuild at 0.75, 1 of 36 closures was
  bad, and the means improve on P1: nearest frontier SLAM error 0.172 →
  0.124 m and coverage 94.4 → 95.4 %, information gain 0.076 → 0.067 m at
  96.3 % (unchanged), with the same driving distance.
- **Office and maze, seeds 0–2, rebuild at 0.75:** about neutral. Most runs
  are identical to P1 (no closure accepted); office-1 nearest frontier
  improves (0.268 → 0.242 m), office-1 information gain gets worse
  (0.280 → 0.323 m, coverage 92.2 → 91.5 %), and 4 of 88 closures were bad.
- **The loop worlds, 10 seeds, rebuild at 0.75:**

  | | nearest SLAM err | nearest mapped | IG SLAM err | IG mapped | distance (nearest / IG) |
  | --- | --- | --- | --- | --- | --- |
  | P1 | 0.697 m | 85.3 % | 0.946 m | 83.1 % | 61.2 / 65.8 m |
  | rebuild | 0.697 m | 85.3 % | 0.946 m | 83.1 % | 61.2 / 65.8 m |
  | rebuild + revisit | 0.766 m | 85.8 % | 0.852 m | 83.5 % | 103.6 / 98.7 m |

  Without revisits, closures happen in only 4 of 20 runs (56 closures, 24
  bad), and the means equal P1's to the printed digit. Revisits make
  closures happen in all 20 runs (1,523 closures, 218 bad) at about 20 m of
  revisit driving per run (40–60 % more driving in total), and they help
  where the closures are right: loop-1 nearest 0.311 → 0.229 m, loop-5
  IG 0.972 → 0.601 m. But three runs still accept 40 % bad closures
  (123/48, 120/50, 114/47) and get worse, and on average nearest frontier
  loses (0.697 → 0.766 m) while information gain gains (0.946 → 0.852 m).
  The exit (lower error *and* higher coverage than both P1 policies) is not
  met.
- **Verified submap closures, revisits to the nearest old place:** 0 bad
  closures, but SLAM error barely moved, and wider windows (2 m) or search
  radii (4 m) did not change that. The revisits went back down the
  corridor just driven, closing short loops that correct little. Scoring
  them by loop length with a 15 m detour helped nearest frontier on loop
  seeds 0–2 (0.741 → 0.633 m) but not information gain (0.723 →
  0.758 m); the 10-seed result above is with it.
- The degeneracy threshold was swept on loop seeds 0–2 (mean of both
  policies): 0.2, the covariance model's own, rejected most corridor
  matches (0.804 m); 0.1 gave 0.732 m; 0.05 and 0.02 were identical to
  each other (0.760 m). No setting accepted a bad closure.
- Without a cap, a policy whose revisits never close a loop kept
  revisiting: 190 revisits and 625 m on one run.

Open after P2:

- The gains on the loop worlds are small next to the seed-to-seed spread
  (SLAM error 0.16–1.28 m per run). Where the remaining error comes from
  was not measured; P1 put it on heading error built up at the corners,
  which only a closure around the whole ring removes. D-optimality (design item 4), choosing revisits by the
  pose-graph uncertainty they remove, was tried next; see below.
- The default `Slam2d` closure (whole map, score 0.55) is unchanged; its
  wrong closures are harmless only because it does not rebuild the map.
  Whether submap closure should become the default is a separate
  `rne_slam` decision.

#### D-optimal revisits (tried after P3; no measurable effect)

`Explorer::decide_with_graph` (example 164 `--dopt`) scores a revisit by the
pose graph's effective resistance between the place and the robot, with
odometry steps as resistors of their length and loop closures as 0.5 m,
instead of by the trajectory length between them. Closing a loop multiplies
the graph's weighted spanning trees, its D-optimality measure, by `1 + R/r`,
so the largest resistance is the most informative closure; a place already
tied to the robot by earlier closures counts as close. With no closures the
two scores agree.

On the 10 loop seeds (`--rebuild-map --submap-loops --revisit`, same
binary):

| policy | SLAM error | mapped | runs with lower error |
| --- | --- | --- | --- |
| nearest frontier, trajectory length | 0.667 m | 86.4 % | — |
| nearest frontier, `--dopt` | 0.648 m | 86.8 % | 3 of 10 |
| information gain, trajectory length | 0.836 m | 83.3 % | — |
| information gain, `--dopt` | 0.851 m | 83.2 % | 3 of 10 |

Most runs are identical: most revisits are chosen before any closure
exists, when the two scores agree, and on a ring the best loop to close
stays the same afterwards. `--dopt` stays opt-in.

What does limit the loop worlds was then measured (seeds 0–4, both
policies, per revisit and per third of the trajectory):

- Revisits work: 33 of 41 ended because a loop closed (a confirmed pair
  of closures each); 8 were cut short without one. No closure was wrong.
  The 3 revisits most runs show are not 3 failed tries: going round a ring
  produces about that many.
- The error sits at the end of the trajectory. Mean position error over
  the first, middle and last third of the keyframes: 0.11–0.34 m,
  0.28–1.36 m, 0.62–2.09 m (heading at the end off by up to 0.26 rad).
- Going back once more to close the last open loop before reporting done
  (tried as `RevisitConfig::close_before_done`) made it worse: SLAM error
  0.667 → 0.705 m and 0.836 → 0.921 m, no run better, 3–5 m more driving.
  It was reverted.

So closures happen and are right, yet the trajectory between and after
them stays off by tens of centimetres: the question has moved from the
exploration policy to how `Slam2d` applies a closure.

Measured further, per closure (seeds 0–1):

- No closure lowered the mean position error of the graph by more than a
  few millimetres (e.g. 0.105 → 0.105 m, 0.549 → 0.547 m).
- Most closures are short: 35–60 keyframes back (8 m), where the relative
  drift is small, so they correct little. The closure that matters, around
  the whole ring (370–430 keyframes), corrected about 1.4 m and 0.14 rad.
- Its optimization was not converged: after the 8 Gauss-Newton iterations
  `SubmapLoopConfig` uses, 100 more moved the nodes another 0.5 m. Running
  100 iterations, though, did not help either (SLAM error 0.667 → 0.681 m
  and 0.836 → 0.813 m over 10 seeds, about even per seed), and one run's
  optimization diverged. It was not adopted.

Even converged, then, closing the ring does not bring the trajectory
closer to the truth. What the graph holds is the next suspect: every edge,
odometry or closure, has unit information whatever its length or how well
its scan match was constrained, so a closure's correction is spread evenly
while the drift is not (it comes from heading errors at the corners).
Weighting edges by their match covariance is an `rne_slam` change of its
own.

#### The optimizer was not Gauss-Newton (found after P3)

Weighting edges was tried first and moved nothing (three weightings of
odometry against closures, yaw against position: 0.56–0.65 m against
0.58–0.67 m over 20 loop runs). Rebuilding a finished run's graph with
every odometry edge set to the true relative pose did not move it
towards the truth either, which no correct solver allows. The cause:
`PoseGraph::optimize` (and `PoseGraph3d::optimize`) added only each
node's own block `JᵀΩJ` to the normal equations and dropped the blocks
coupling the two nodes of an edge. Each step was block-Jacobi, not
Gauss-Newton: a 350-node chain bent away from exact measurements barely
moved in 100 iterations. That is why closures corrected nothing above,
and why more iterations did not help.

Both optimizers now add the coupling blocks, and the fixed damping
(`1e-3`, which alone still stalled the chain's softest bending) became
Levenberg-Marquardt that starts as Gauss-Newton. The chain converges in
four iterations; a finished run with true odometry edges now lands within
0.03–0.15 m of the truth.

A working optimizer exposed what the inert one had hidden: `Slam2d`'s
single-scan loop closures, accepted within 0.75 m of the prediction,
included wrong ones (3 of 8 and 7 of 28 on warehouse start 0), and they now
bend the trajectory (SLAM error 0.239 → 0.591 m). A Huber kernel and edge
weights did not stop that; gating closures at 0.1 m of the prediction
(`SlamConfig::loop_max_translation_residual_m`, default 0.75 → 0.1) did:
no wrong closure on the four warehouse starts.

| | warehouse, 4 starts | loop worlds, 20 runs |
| --- | --- | --- |
| nearest frontier, before | 0.172 m | 0.583 m |
| nearest frontier, after | 0.157 m | 0.616 m |
| information gain, before | 0.076 m | 0.671 m |
| information gain, after | 0.091 m | 0.485 m |

(Loop worlds: `--rebuild-map --submap-loops --revisit`, seeds 0–9, both
starts.) The averages move less than the per-run results do, because the
estimate steers the robot and every run takes a different route. With a
converged graph, what is left on the loop worlds is mostly the odometry
edges themselves: replacing them with the true relative poses brings most
runs to 0.03–0.15 m, while replacing the closures does little, except in
two runs where one closure was wrong. Example 164's replay hash is now
`230d7c872fe7b908`.

#### The scan matcher let the odometry's heading bias through

The odometry edges are the matched steps, so the matcher was next. Over a
loop-world run the matched steps' heading errors did not average out:
they summed to +0.12 to +0.20 rad, the sign of the simulated odometry's
yaw bias. `Slam2d`'s correlative matcher searched three coarse-to-fine
levels whose last step is 0.025 rad and 3.75 cm; a correction smaller
than half a step is never made, so the matcher kept the odometry's
prediction and its bias. With five levels (0.006 rad, 9 mm) the sums
fell to within ±0.05 rad and the mean heading error per step halved.
`SlamConfig`'s default matcher now runs five levels; `ScanMatchConfig`'s
own default, used by the hybrid localizer and the session matcher, is
unchanged. Matching costs 5/3 as many score evaluations per keyframe.

Example 164, same binary apart from the levels, mean SLAM error:

| world (runs) | nearest frontier, 3 → 5 levels | information gain, 3 → 5 levels |
| --- | --- | --- |
| warehouse (4) | 0.157 → 0.069 m | 0.091 → 0.053 m |
| office (30) | 0.121 → 0.086 m | 0.165 → 0.131 m |
| maze (10) | 0.229 → 0.190 m | 0.209 → 0.152 m |
| loop (20) | 0.616 → 0.146 m | 0.485 → 0.127 m |

On the loop worlds coverage also rose from 87–90 % to 97–98 %, and every
run reached 90 % (9 and 11 of 20 before), with the same driving: the map
no longer bends, so the frontier search stops chasing ghost corridors.
In the warehouse the two policies are now close on SLAM error (0.069
against 0.053 m), so P1's finding that information gain halves it no
longer holds. Example 164's replay hash is now
`a4409187cc8867aa`.

#### P2 re-measured with the fixed SLAM

P2 was built because both P1 policies lost the map on the loop worlds.
With the two fixes above, they no longer do, and the P2 machinery no
longer earns its driving. Example 164 at `e3435dd`, same binary, means
over 10 seeds (office: 30 runs, loop: 20, maze: 10):

| world | policy | P1 | closures only | P2 | P2 + `--dopt` |
| --- | --- | --- | --- | --- | --- |
| loop | nearest | 0.135 m, 97.4 %, 63 m | 0.119 m, 97.6 %, 63 m | 0.146 m, 97.2 %, 90 m | 0.144 m, 97.2 %, 89 m |
| loop | information gain | 0.141 m, 97.5 %, 68 m | 0.155 m, 96.7 %, 68 m | 0.127 m, 97.7 %, 90 m | 0.122 m, 97.9 %, 89 m |
| office | nearest | 0.086 m, 96.4 %, 36 m | | 0.090 m, 96.1 %, 40 m | |
| office | information gain | 0.131 m, 96.4 %, 42 m | | 0.086 m, 95.9 %, 45 m | |
| maze | nearest | 0.190 m, 97.4 %, 64 m | | 0.211 m, 96.8 %, 77 m | |
| maze | information gain | 0.152 m, 97.9 %, 65 m | | 0.156 m, 97.7 %, 79 m | |

(SLAM error, coverage, distance driven. "Closures only" is
`--rebuild-map --submap-loops`; P2 adds `--revisit`. Warehouse P2:
0.062 / 0.045 m, against P1's 0.069 / 0.053 m.)

- **P1 now meets P2's exit on its own.** On the loop worlds P1 maps
  97.4–97.5 % with 0.135–0.141 m of error, and 39 of 40 runs reach 90 %.
  P2's exit, which asked P2 to beat P1 there, no longer has a gap to close.
- **Revisits cost driving and buy nothing.** P2 drives 40 % more on the
  loop worlds (90 m against 63–68 m) and 20 % more in the maze. Its error
  is within ±0.015 m of P1's on the loop worlds, slightly higher in the
  maze. `--dopt` is again even with longest-loop revisits.
- **One place where P2's closures help:** the office with information
  gain. There P1's single-scan closures include wrong ones (24 of 334 over
  30 runs) and its error is 0.131 m; P2's verified submap closures (0 bad of
  614) bring it to 0.086 m.

So with working SLAM these worlds do not need active loop closure; the
loop worlds' failure in P1 came from `rne_slam`, not from where the robot
went. The P2 options stay opt-in. Two leads remain open: the default
single-scan closures still accept wrong ones in the office, and worlds
whose loops are longer than these (where odometry drift outgrows the 0.1 m
gate) would need revisits again.

#### Confirmed single-scan closures

The first lead above: `Slam2d`'s default closures (one scan matched
against the whole map) now wait for confirmation, as the submap ones do.
A closure is held until one found within the next three keyframes
corrects the pose the same way (within 5 cm and 0.05 rad); then both are
added and the graph optimized once. Same worlds, P1 configuration:

| world | policy | before | confirmed | closures (bad), before → confirmed |
| --- | --- | --- | --- | --- |
| office | nearest | 0.086 m | 0.084 m | 37 (0) → 24 (0) |
| office | information gain | 0.131 m | 0.082 m | 334 (24) → 276 (0) |
| loop | nearest | 0.135 m | 0.126 m | 93 (0) → 82 (0) |
| loop | information gain | 0.141 m | 0.131 m | 227 (0) → 206 (0) |
| maze | nearest | 0.190 m | 0.184 m | 39 (0) → 24 (0) |
| maze | information gain | 0.152 m | 0.148 m | 47 (0) → 26 (0) |
| warehouse | nearest | 0.069 m | 0.066 m | |
| warehouse | information gain | 0.053 m | 0.053 m | |

Coverage and driving are unchanged to the tenth. No wrong closure is
accepted anywhere, and information gain in the office, the one case P2
still helped, now gets P2's error without P2's driving.

### P3: legged robot, no goals given

- Example 131's Go2 + Mid-360, with `rne_explore` instead of the hand-given
  goals.
- Exit: both rooms explored; localization error in the range of 131's
  (0.042 m RMS).

#### P3 result (exit met)

`131_go2_mid360_navigation --explore`: the welded Go2 trots out of room A
with no goals and no map, nearest frontier first, until `rne_explore`
reports nothing reachable left. Same simulation, sensor model, leg odometry
and `Slam2d` as example 131's goal run; CI runs it as a smoke next to the
goal run, whose output is unchanged.

| | goals given (131) | explored (P3) |
| --- | --- | --- |
| finished | both goals, 180 s budget | nothing left to explore at 50 s |
| room A / room B floor mapped | — | 96.4 % / 98.9 % |
| SLAM error | 0.042 m RMS | 0.031 m RMS (0.054 max) |
| odometry alone, max | — | 4.1 m |
| base / body to obstacles | > 0.2 m | 0.50 m / 0.29 m |
| map cells on a real obstacle | 100 % | 100 % |

The body clearance (head, hips, knees and feet against the furniture's
footprints, sampled at 50 Hz, link radii of 2–5 cm not subtracted) is
reported and gated (> 0.10 m): every fall on the way was a leg touching
furniture.

What exploration needs that the goal run does not:

- **An obstacle layer for navigation.** The Mid-360 rides 0.447 m up, above
  the 0.40–0.50 m crates, so a beam to a distant wall still clears a nearby
  crate's top, and the 2D scan's free-space carving erased the crate from
  the SLAM map (in one layout 1 of 400 cells was left). Exploration plans on
  the SLAM map plus a separate layer, updated every frame from the 3D
  returns: the nearest return 0.10–0.55 m above the floor marks a cell, and
  only rays that reach the floor clear cells, up to that nearest return. A
  floor ray descends steeply, so a low obstacle in its way blocks it rather
  than being cleared. SLAM's own map and scan band are 131's.
- **Paths through the middle of free space.** `plan_path` with its default
  cost weight (0.5) runs along the inscribed band, and the trot turning there
  put a foot within 1–2 cm of furniture. Weight 4 keeps paths centred; the
  inscribed band is made lethal (except within 0.3 m of the robot, so it can
  back out), because `plan_path` only refuses lethal cells.
- **A footprint guard** (`guard.rs`). A disc cannot stand for the Go2: its
  head reaches 0.29 m ahead of the base, its rear legs 0.38 m behind and
  0.18 m to the sides, so a turn in place swings the rear through an arc a
  disc does not have. At 20 Hz the guard rolls the footprint rectangle
  (0.40 m back, 0.31 m forward, ±0.20 m, measured from the links over a
  walk) forward 1 s under the follower's command, against a distance field
  of the navigation map. If it would come within 8 cm of an obstacle (or,
  already closer, get any closer), it picks instead the best of 25
  speed/yaw-rate candidates that do not, by heading to the lookahead point,
  progress, clearance and closeness to the command being sent, and holds it
  0.5 s. The disc radius the planner uses is then only about leaving room:
  0.38 m (0.42 m closed the 1.0 m doorway in one layout once its jambs fell
  on 5 cm cells).
- **Commands that change gently.** Speed changes at most 0.5 m/s², yaw rate
  1.0 rad/s²: the guard and the follower can disagree in sign, and a yaw
  rate flipped from +0.5 to −0.25 rad/s within 0.2 s made the trot fall
  without touching anything.
- **Giving up a frontier.** Where the planner's disc fits but the guard
  finds no way for the body, the robot stops making progress and the
  explorer would choose the same frontier forever (one layout ran out its
  300 s). A frontier is given up after 10 s with less than 0.25 m of
  progress toward it, and filled in on the map the explorer chooses on.

**Generated layouts** (`--explore --layout-seed N`, `layouts.rs`): the same
shell with the doorway moved and 6–8 seeded boxes, 0.40–1.20 m tall,
against a wall or at least 1.0 m from walls and each other, every floor
cell reachable (tested on 50 seeds). The dressed scene plus layouts:

| | runs | fell | body > 0.10 m from furniture | passed | worst room mapped |
| --- | --- | --- | --- | --- | --- |
| P3 as first merged (seeds 0–9) | 10 | 1 | 7 | 7 | 69.5 % |
| obstacle layer + step away (dressed, seeds 0–19) | 21 | 0 | 19 | 19 | 96.6 % |
| footprint guard (dressed, seeds 0–39) | 41 | 0 | 41 (closest 0.17 m) | 41 | 96.4 % |
| footprint guard, held out (seeds 40–59) | 20 | 0 | 20 (closest 0.21 m) | 19 | 99.4 % |

Seeds 0–39 were looked at while fixing things (the doorway radius and the
give-up rule came from seeds 32 and 11), so seeds 40–59 were run once,
untouched. The one of them that fails does so on map precision: 93.1 % of
the SLAM map's occupied cells lie within 10 cm of a real obstacle, under
the 95 % gate inherited from the goal run, while exploration itself
finished with 99.8 % of the floor mapped. That is the SLAM map's quality,
not the walk's, and is left open here. Over all 61 runs SLAM error was
0.017–0.061 m RMS; the guard stepped in 195 times over seeds 0–39 (in 21
runs, at most 73 in one), and 4 frontiers were given up (in 2 runs).
Layout seed 4 runs in CI next to the dressed scene.

Run again on seeds 0–59 once the calves were held to the URDF's 15.7 rad/s
(they had 30.1) and scans were matched between the map's cells: none fell, 59
of 60 passed as before, the closest a leg came was 0.14 m (0.17 m before), and
SLAM error averaged 0.034 m RMS (0.035 m before), 0.076 m at worst (0.061 m).
Seed 40 now passes; seed 37 now fails on map precision, 94.0 % (95.5 % before).

On the way: an earlier version kept the SLAM scan band under the lowest
crate (0.35 m) instead of adding the layer. It passed the dressed scene but
not the layouts, because beams from the 0.447 m sensor to distant points
under 0.35 m still clear a crate's top. With the band lowered the explorer
also chose a frontier 0.2 m away over and over (the scan drops returns
within 0.4 m, the robot's body, so standing on a frontier cannot clear it);
skipping reached frontiers fixed that, but it never triggers with the final
settings and was left out. `rne_explore` is unchanged in P3.

### P4: camera-based belief (with visloc-rs)

- An example crate that depends on visloc-rs (VISLOC_NAVIGATION_PLAN's
  pattern), implementing `Belief` from the visloc-rs localizer: pose
  covariance, and localizability from the landmarks a camera at a candidate
  pose would see.
- visloc-rs side, small: the long-lived localizer server planned in
  visloc-rs `docs/rne_migration.md` P2, extended to return the pose
  covariance (`visloc_slam::covariance`) and a periodic map snapshot, so
  candidates are scored inside RNE without a round trip per candidate.
- Scene: an indoor 3DGS interior, then the street of example 163.
- Exit: exploration that avoids routes where the camera cannot localize
  (bare walls), with fewer tracking losses than P1's policy on the same
  scene.

#### P4 first slice: a camera model in RNE (no measurable effect)

The visloc-rs side of P4 needs a localization map of the scene, built from
renders, which this container could not produce in reasonable time. So
the first slice stays inside RNE, behind the interface visloc-rs would
implement:

- `rne_explore::Localizability` scores a pose (0 for lost; the scale is the
  implementer's), `blind_length_m` sums the stretches of a route where a
  camera looking along the direction of travel scores below a minimum, and
  `Explorer::decide_localizable` charges each frontier `blind_weight`
  metres of driving per blind metre (default 3).
- Example 164 `--bare F` makes a fraction `F` of the world's 4 m tiles
  bare. A forward camera (90° field of view, 4 m, 31 rays) tracks while at
  least 8 rays end on textured walls; that truth scores the runs.
  `--camera-aware` scores routes with what the camera has seen so far: a
  texture belief over the SLAM map's wall cells, unseen walls and unmapped
  space counting as textured with probability 0.5.

With `--bare 0.4`, means per run, seeds 0–9:

| world | policy | track losses, plain → aware | time lost, plain → aware |
| --- | --- | --- | --- |
| office (30) | nearest | 7.6 → 7.7 | 20.2 → 20.2 s |
| office | information gain | 9.4 → 9.7 | 24.8 → 23.3 s |
| loop (20) | nearest | 7.8 → 8.1 | 39.4 → 40.9 s |
| loop | information gain | 7.8 → 7.9 | 42.2 → 42.2 s |
| maze (10) | nearest | 15.1 → 15.0 | 41.5 → 40.9 s |
| maze | information gain | 13.7 → 12.9 | 44.2 → 44.3 s |

Coverage, driving and SLAM error are unchanged. The reason is where the
camera is lost: on seeds 0–2 of the maze and the office, 80–90 % of the
lost time is in space the robot entered less than 3 s before (a first
visit), 10–20 % passing through space it had already explored, and a few
seconds turning in place. Exploration has to enter every bare tile once,
and before it does, nothing tells it the walls there are bare; only the
passes, a fifth at most, can be routed around.

So the exit as written ("avoids routes where the camera cannot
localize, with fewer tracking losses than P1") cannot be met by route
choice when exploration must cover the bare areas. What could: looking
at textured walls while crossing bare space (heading, or a camera that is
not fixed forward), or knowing texture before entering (a camera that
sees further than the LiDAR, which the belief would then use). The
interface and the camera model stay, opt-in, for those.

#### P4 with visloc-rs: where the camera localizes, and routes that keep it localized

The camera half of P4, measured with visloc-rs on the Dr Johnson 3DGS
interior instead of a texture model.

- **Map.** Example 113 exported its 40 s route (800 stereo frames, 20 Hz,
  and IMU); visloc-rs `basalt_euroc_online_slam_demo --save-map` built a
  map from it in 19 s: 220 keyframes, 4,859 landmarks, SLAM ATE 1.5 cm.
  A second episode on another route localized 757 of 800 images against it
  (`basalt_euroc_localize_demo`), RMSE 3.8 cm, median 0.9 cm.
- **Where the camera localizes.** Example 113 `--localizability-grid`
  renders the left camera at every pose of a 0.25 m grid over the floor,
  eight headings each (1,248 images, 5 min on CPU). Localized against the
  map one by one, 237 land within 0.3 m of the pose they were rendered at
  and 3 elsewhere. It depends on both place and heading: in the middle of
  the room 2–4 of the 8 headings localize, at the edges none; facing 270°
  localizes at 62 of 156 positions, facing 0° at 13.
- **Routes.** Over that field, between 415 pairs of positions,
  `tools/visloc_localizability.py plan` compares the shortest route with
  one where a metre the camera (facing the direction of travel) would not
  localize costs 4 m. Predicted: 1.64 against 0.19 blind metres, for
  2.16 against 2.97 m of driving.
- **Checked by rendering.** For 8 pairs drawn at random, both routes were
  rendered every 5 cm and localized in order against the map:

| | images localized | longest stretch without a fix |
| --- | --- | --- |
| shortest route | 71 / 310 (23 %) | 0.35–2.30 m |
| localizability-aware route | 431 / 465 (93 %) | 0–0.35 m |

  No fix on either route was more than 0.3 m off. On five of the eight
  pairs the shortest route localized nothing over its whole length
  (1.6–2.3 m).

So, unlike the texture model above, a real camera localizer gives the
planner something to work with: here the camera's heading matters as much
as its position, and a route that faces the room's textured side is longer (2.97
against 2.16 m on average over the 415 pairs) but keeps the camera
localized. This is navigation between
known places, not yet exploration: the Dr Johnson collision scene is a
bare floor, so there is no LiDAR map to explore; the field also had to be
measured beforehand from a map of the room. Next: a pose-graph SLAM in
the room from the renders (or depth), so exploration and localizability
come from the same run.

Reproduce (visloc-rs and RNE checked out side by side; `S` a scratch
directory):

```bash
cargo run --release -p drjohnson_euroc_export --example 113_drjohnson_euroc_export -- target/drjohnson_map
cargo run --release -p drjohnson_euroc_export --example 113_drjohnson_euroc_export -- target/drjohnson_grid --localizability-grid
# in visloc-rs, with --features image-io:
basalt_euroc_online_slam_demo --euroc-dir target/drjohnson_map --calibration target/drjohnson_map/visloc_calib.json \
  --config configs/basalt/variants/official_euroc_ds/euroc_config.json --out-dir $S/slam --save-map $S/map
basalt_euroc_localize_demo --map $S/map --euroc-dir target/drjohnson_grid --out-dir $S/grid_loc
python3 tools/visloc_localizability.py field $S/slam/trajectory_online.tum target/drjohnson_map/gt.tum target/drjohnson_grid $S/grid_loc $S/field.csv
python3 tools/visloc_localizability.py plan $S/field.csv $S/routes
# for each route i and tag short/aware:
RNE_POSES=$S/routes/${i}_${tag}.txt 113_drjohnson_euroc_export $S/routes/${i}_${tag} --localizability-grid
basalt_euroc_localize_demo --map $S/map --euroc-dir $S/routes/${i}_${tag} --out-dir $S/routes/${i}_${tag}_loc
python3 tools/visloc_localizability.py eval $S/slam/trajectory_online.tum target/drjohnson_map/gt.tum $S/routes 8
```

#### Visual active SLAM in a furnished apartment

![Visual active SLAM in the ReplicaCAD apartment](media/visual-active-slam-replicacad.gif)

[![The same run as visual SLAM: tracked map points and the landmarks in 3D](media/visual-slam-replicacad.png)](media/visual-slam-replicacad.mp4)

The [MP4](media/visual-slam-replicacad.mp4) shows the same run as a visual SLAM
system usually is: on the camera, the map points visloc-rs tracks (landmarks a
keyframe within 0.6 s observed, projected with the frame's SLAM pose); on the
right, the landmarks in 3D coloured by height, the SLAM trajectory and the
camera's frustum over the floor the camera has seen, with the frontiers and goal.

Exploration and the camera map now come from the same run. Example 164
`--camera-map` explores what a forward camera (90 deg, 4 m) has seen rather
than the 360 deg LiDAR map: frontiers are the edges of the camera's view,
and at each reached goal the robot turns to the heading that sees the most
unknown space. The route it drove (`--route-out`) is rendered by example 113
as a stereo + IMU `EuRoC` sequence and mapped by visloc-rs online SLAM, so the
landmarks in the GIF are visloc-rs's, appearing at the keyframe that first
saw them.

The world is the [ReplicaCAD](https://aihabitat.org/datasets/replica_cad/)
apartment (Meta, CC BY 4.0; baked-lighting stage
`stages_uncompressed/Baked_sc0_staging_00.glb` from the Hugging Face
`ai-habitat/ReplicaCAD_baked_lighting` dataset, not committed): `--world
replicacad` builds its floor plan from points sampled on the mesh, and 113
renders the textured mesh (`RNE_MESH_SCENE`). With `--camera-map` the costmap
keeps a 0.15 m margin over the robot's 0.25 m radius instead of 0.3 m: at
0.55 m the apartment's doorways and the gaps between its furniture close.

Some rooms stay out of reach even so, behind doors narrower than the
robot's clearance, but a camera can see into them from outside.
`ExplorerConfig::viewpoint_standoff_m` (2 m with `--camera-map`): once no
reachable frontier is left, the goal for an unreachable one is the best
reachable cell within 2 m of it, facing it, that would see at least
1.2 m² of unknown space. Used for every frontier, or with the robot
turning to face the frontier on arrival instead of looking around, it
made exploration slower; used last, it adds the rooms seen through doors.

| run | time | distance | camera coverage | visloc-rs ATE (RMSE / max) | keyframes / landmarks |
| --- | --- | --- | --- | --- | --- |
| nearest frontier, no viewpoints | 76 s | 26.8 m | 88.7 % | 8.4 / 22.6 cm (150 s export) | 1015 / 3659 |
| nearest frontier | 121 s | 41.9 m | 95.1 % (90 % at 111 s) | | |
| information gain (GIF) | 108 s | 38.3 m | 95.5 % (90 % at 72 s) | 2.3 / 10.9 cm (250 s export) | 875 / 4729 |

In the Dr Johnson room the viewpoints take `--camera-map` from 86.6 to
97.3 % (nearest frontier).

Reproduce (`S` a scratch directory, the stage at `$S/stage.glb`):

```bash
RNE_MESH_SCENE=$S/stage.glb cargo run --release -p active_slam_explore --example 164_active_slam_explore -- \
  --world replicacad --camera-map --dump $S/dump --route-out $S/route
RNE_MESH_SCENE=$S/stage.glb RNE_MESH_OFFSET=-5.04,-5.20 RNE_WAYPOINTS="$(cat $S/route.information_gain)" \
  RNE_ROUTE_ONCE=1 RNE_MAX_STEPS=15000 cargo run --release -p drjohnson_euroc_export --example 113_drjohnson_euroc_export -- $S/export
# in visloc-rs:
basalt_euroc_online_slam_demo --euroc-dir $S/export --calibration $S/export/visloc_calib.json \
  --config configs/basalt/variants/official_euroc_ds/euroc_config.json --out-dir $S/slam --save-map $S/map
python3 tools/visual_active_slam_gif.py $S/export $S/slam $S/map $S/dump/information_gain out.gif \
  --bounds=-8.2,-0.2,-10.4,3.2 --landscape --place apartment --size 480x360 --every 3 --ms 180
# the visual SLAM MP4:
python3 tools/visual_active_slam_video.py $S/export $S/slam $S/map $S/dump/information_gain out.mp4 --every 3 --fps 30
```

#### Steering on visual SLAM

[![The robot steering on visloc-rs: tracked map points and the landmarks in 3D](media/visual-slam-replicacad-closed-loop.png)](media/visual-slam-replicacad-closed-loop.mp4)

Above, visloc-rs mapped a route 164 had already driven on its LiDAR SLAM
estimate. With `--visloc SERVER DIR` the loop is closed: the robot plans,
follows its path and integrates the camera map on visloc-rs's pose. Neither
its pose nor its map comes from the LiDAR any more; the camera map is built
from cam0's depth image, as from an RGB-D camera. (The LiDAR's 2D SLAM
still runs, only for the report's "SLAM err" column.)

- **Sensors** (`visual.rs`, 113's rig). The stereo pair is rendered from
  the ReplicaCAD stage at the true pose at 20 Hz. The IMU is simulated at
  200 Hz from the base's motion. To keep that signal smooth, the base's
  speed and turn rate follow the commands with bounded acceleration
  (2 m/s², 8 rad/s²), in 5 ms steps; a bump stops it dead.
- **Depth.** cam0's depth image is the render's, exact. Points 0.15–1.2 m
  above the floor (the floor plan's obstacle band) are obstacles. A cell an
  obstacle was ever seen in stays an obstacle: under a table the floor
  shows between the legs, but the robot cannot pass. Floor points mark
  their cells free, and so does the space up to the nearest obstacle or
  farthest floor point in each direction. Before this rule the tables were
  free inside and the robot drove at them until the time limit.
- **SLAM.** visloc-rs `basalt_vio_stream_server` takes the frames one at a
  time over stdin. It answers each with the VIO pose, corrected by the
  newest keyframe of the online mapper's last merged optimization (one every
  20 keyframes). The answer becomes the robot's estimate.
- **Output.** `DIR/information_gain` gets the run as a `EuRoC` tree (with a
  colour cam0 preview every third frame), the server's trajectories and
  its map, so the tools above take it like a 113 export.

Information gain, two runs per row:

| pose / camera map from | time | distance | camera coverage | estimate error (mean / max) | mapper corrections | collisions |
| --- | --- | --- | --- | --- | --- | --- |
| LiDAR SLAM / LiDAR in the camera's view (above) | 108 s | 38.3 m | 95.5 % (90 % at 72 s) | | | |
| visual SLAM / LiDAR in the camera's view | 144 s | 47.7 m | 94.3 % (90 % at 83 s) | 3.8 / 13.1 cm | 29 | 2 |
| | 131 s | 46.1 m | 94.1 % (90 % at 85 s) | 3.8 / 13.2 cm | 26 | 1 |
| visual SLAM / depth image (MP4) | 65 s | 25.3 m | 95.7 % (90 % at 54 s) | 11.5 / 24.5 cm | 13 | 1 |
| | 62 s | 24.7 m | 96.0 % (90 % at 55 s) | 10.7 / 18.0 cm | 12 | 1 |

- The error is the estimate's distance from the truth in the start frame,
  with no alignment.
- With the depth image the run is twice as fast. The camera sees the floor
  wider and farther than the 4 m LiDAR beams cut to its view, so frontiers
  clear sooner.
- The estimate is further off with the depth image. It is a consistent
  offset rather than noise: aligned to the truth as a whole, the final
  trajectory of the MP4 run is 2.5 cm off (RMSE). The cause is not traced.
- On the LiDAR map, exploring took longer with the visual estimate than
  with the LiDAR one. The cause is not traced; the bounded acceleration is
  one candidate.
- The runs differ because the mapper optimizes in the background, on wall
  time.
- Rendering and VIO run at about 5 frames a second on 4 CPU cores: a 60 s
  run takes about 4 minutes.

Reproduce (visloc-rs checked out beside RNE and built with
`cargo build --release --features image-io --example basalt_vio_stream_server`):

```bash
RNE_MESH_SCENE=$S/stage.glb cargo run --release -p active_slam_explore --example 164_active_slam_explore -- \
  --world replicacad --camera-map --dump $S/dump \
  --visloc ../visloc-rs/target/release/examples/basalt_vio_stream_server $S/vl
python3 tools/visual_active_slam_video.py $S/vl/information_gain $S/vl/information_gain/slam $S/vl/information_gain/map \
  $S/dump/information_gain out.mp4 --every 1 --fps 30
```

The server's Basalt configuration is
`configs/basalt/variants/official_euroc_ds/euroc_config.json` in the
visloc-rs checkout the server was built in (`VISLOC_CONFIG` overrides it).

#### Dense reconstruction from the same run

[![The apartment reconstructed from the robot's RGB-D camera at the visual SLAM poses](media/visual-slam-replicacad-tsdf.png)](media/visual-slam-replicacad-tsdf.mp4)

The [MP4](media/visual-slam-replicacad-tsdf.mp4) rebuilds the apartment in 3D
from the same camera.

- **Input.** The `--visloc` run also writes cam0's depth every third frame
  (`preview_depth/cam0`, 16-bit millimetres, beside `preview_rgb/cam0`).
- **Fusion.**
  - `tools/visual_active_slam_tsdf.py` fuses each RGB-D frame into a coloured
    TSDF (4 cm voxels, 12 cm truncation, depth up to 4 m).
  - Each frame goes in at the pose visloc-rs answered for it
    (`slam/trajectory_causal.tum`): the pose the robot steered on.
  - Ground truth is not used.
- **Rendering.** The MP4 above draws the TSDF's zero crossings as points,
  shaded by the field's gradient (`--surface points`). The tool now ray casts
  the surface instead by default (`--surface raycast`): sphere tracing on the
  field, a secant step on the trilinear field for the hit, gradient normals.
  The truncation grows with depth (×d/1.5 m beyond 1.5 m): with a fixed one,
  the floor seen at a grazing angle broke into stripes. Everything 1.9 m
  above the floor is cut away (`--cut`), so the rooms can be seen from above.
- **Result.**
  - 417 frames (62 s, 96.3 % explored) give about 115,000 surface voxels.
  - The sofa, tables, chairs, stairs and walls line up across visits. The
    frames checked show no doubled wall where the robot came back.
  - The floor right around the robot stays empty: the camera, 0.6 m up with a
    1.2 rad field of view, does not see the floor within about 1.1 m of the
    base.
- **Cost.** The fusion and the frames take about 5 minutes on 4 CPU cores
  (numpy and Pillow, no GPU).

Reproduce, after the run above:

```bash
python3 tools/visual_active_slam_tsdf.py $S/vl/information_gain out.mp4
```

#### Next-best views in 3D (`--nbv3d`)

The floor plan is done when no frontier is left on it, but the walls above
the obstacle band, the shelves and the furniture's sides are only partly
seen by then. With `--visloc --nbv3d` the robot goes on, for `--nbv-time`
seconds (default 120), to views chosen on a 3D map (`voxels.rs`).

- **Map.** 10 cm voxels from 5 cm under the floor to 1.9 m, log-odds from
  cam0's depth at the estimated pose (every fourth pixel up to 4 m).
- **Gain.** A 3D frontier voxel is unknown and next to a free one. A
  candidate view (every 0.4 m of reachable floor, 8 headings) scores the
  distinct frontier voxels its rays (40 × 24 through the camera's frustum)
  hit first, past 0.3 m. A view needs 30 to be worth going to, and pays 15
  per metre of path (`--nbv-weight`).
- **Bookkeeping.** A view is not chosen twice. Frontier voxels a view
  promised and did not reveal are given up: they are behind something the
  camera cannot get round.
- **Score.** Ground truth only: the mesh voxelized at 10 cm; the surface
  voxels a camera ray from the reachable floor can hit are "observable"; a
  voxel is seen when a depth point, placed with the true pose, lands in it
  or next to it.

Share of the observable surface seen, 120 s after the floor was done:

| next view | floor done | after 120 s | distance | collisions |
| --- | --- | --- | --- | --- |
| best view (`--nbv3d`) | 78.0 % | 87.0 % | 61 m | 1 |
| | 77.0 % | 86.5 % | | |
| random reachable view (`--nbv-random SEED`) | 77.0 % | 86.2 % | 72 m | |
| | 76.1 % | 83.9 % | | |

- The best view gains +9.0 and +9.5 points, the random one +9.2 and +7.8.
  50 s in, about +7.0 against +5.8. The edge is within the run-to-run spread
  of two runs a row.
- What stays unseen was not traced. One reading: from a camera fixed at
  0.6 m on the floor, most views see most of what a better one would, so
  the choice matters little. A drone chooses height too (example 165).

#### Flying (example 165)

[![A drone exploring the apartment in 3D on visual-inertial SLAM, then landing](media/visual-slam-aerial-tsdf.png)](media/visual-slam-aerial-tsdf.mp4)

Example 165 (`aerial_active_slam`) puts the stereo camera and IMU on a
quadrotor in the same apartment. The mission: take off from a pad to 1 m,
turn once round, fly to 3D next-best views until none is worth it (or
`--time`, default 240 s), then land on the nearest flat spot its map shows.

- **Vehicle.** `rne_robot::MultirotorFlight`: position → velocity →
  acceleration cascade with tilt (0.7 m/s, 0.4 m/s climb, 1.5 m/s²). Its
  body is a 0.15 m sphere against a 5 cm grid of the mesh; a contact stops
  it. The IMU (200 Hz) is the flight's acceleration and turn rate; the
  stereo pair (20 Hz) looks 0.35 rad down.
- **Map** (`map3d.rs`). 10 cm voxels up to 2.4 m from the depth camera at
  the estimated pose. Flying space is free and at least 3 voxels from
  anything occupied or unknown; paths are Dijkstra on the 26-neighbourhood
  of that space. Candidate views: every 0.4 m of it at 0.7, 1.1 and 1.5 m,
  8 headings, scored as in 164, then scaled by what the tracker would
  have to hold on to (below).
- **Texture.** Each depth point carries whether cam0's image around it is
  textured: the mean intensity gradient over 9 × 9 pixels is at least 2
  grey levels (edges, grain and patterns pass, blank walls do not). Each
  voxel keeps that evidence (+2 a textured hit, −1 a blank one). A view's
  rays that end on a known textured voxel are counted; under 150 of its
  1200, its gain is scaled down in proportion, to no less than a quarter.
- **Following.** A carrot 0.35 m ahead on the path; the drone faces where it
  flies until 0.6 m from the view, then turns to the view's heading. The
  path is rechecked against the map every second.
- **Bumps.** A contact is what a flight controller would feel: the
  direction it was moving. The map marks a 0.15 m ball just past the body
  that way as occupied, which the camera's rays no longer clear (the
  underside of the stairs, seen from above through its back face, is free
  to the camera), and the drone plans again from there. Contacts less than
  a second apart are one collision.
- **Landing.** A site is an occupied layer flat over 5 × 5 voxels with 0.6 m
  free above it; the nearest by path wins. The drone flies over it and
  descends until it rests, or until its legs touch down: a downward contact
  while descending is a landing, even when the estimate is a few
  centimetres high (without that, one run pressed on the floor for two
  minutes).
- **Score.** Observable surface: what rays from the reachable flying space
  (0.45–2.05 m) can hit; seen as in 164.

| pose | explored | surface seen (end) | views | distance | landed | collisions | estimate error (mean / max) | mapper corrections |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| truth (body 0.18 m) | 244 s (time up) | 97.3 % | 31 | 83.4 m | floor, flat | 1 (a door frame) | | |
| visloc-rs (MP4) | 242 s (time up) | 94.9 % | 29 | 77.0 m | floor, flat, 0.18 m from the site | 0 | 19.1 / 83.0 cm | 47 |
| visloc-rs with the pose graph (below) | 245 s (time up) | 95.0 % | 26 | 60.4 m | a surface 0.65 m up, flat | 5 (one spot) | 8.4 / 17.2 cm | 152 |
| with bumps and texture, run 1 | 253 s (time up) | 95.2 % | 23 | 68.9 m | floor, flat | 3 | 8.2 / 55.5 cm | 45 |
| with bumps and texture, run 2 | 246 s (time up) | 96.2 % | 24 | 67.2 m | floor, flat | 3 | 8.1 / 29.1 cm | 28 |

- 27,445 surface voxels are observable from the flying space.
- On visloc-rs, 90 % is seen at 140 s. After 180 s each view adds under
  0.5 point: the views left promise 30–60 frontier voxels and mostly do not
  deliver them.
- Every view chosen was at 1.5 m, the highest candidate: the camera looks
  0.35 rad down, so from up there it sees the most. The candidate heights
  are worth revisiting.
- Without the pose graph the estimate drifted more than on the ground
  robot (164: 11 cm mean), and the drone landed 0.18 m from the site it
  picked. Traced below.
- With the body at 0.18 m the truth run touched a door frame once: the
  flying space's 3-voxel clearance left about 2 cm. The body is now 0.15 m.
- A 240 s flight takes about 16 minutes on 4 CPU cores with visloc-rs.
- The five collisions of the pose-graph run are one spot touched again and
  again between 162 and 169 s (the drone pushes back towards its target),
  not a correction's jump: the largest jump of the answered pose was 0.14 m,
  at 227 s. The flying space's margin (about 0.15 m past the body) is thin
  against the estimate's error; the truth run touched once too.
- With bumps and texture (the last two rows; collisions counted a second
  apart, so the rows above count more for the same contacts), the stairs
  are touched once instead of again and again, and both runs land on the
  floor. The other two contacts are the same in both runs, at 43 and 125 s:
  a door frame and a shelf's edge beside the drone, out of the camera's
  view. A run with bumps alone hit the stairs seven times and pressed on
  the floor until time ran out (the touchdown above came from it).
- The textured-ray count of the views chosen runs from 17 to 764;
  how much it changes the tracking is not measured yet: the runs vary
  (the mapper's loop search is seeded from the clock), and the mean error
  is the same as without it.

##### Where the drift came from, and the pose graph

The run above answered the drone's pose 19 cm off on average, 83 cm at
worst. Fed the same recording again (the stereo pair is rendered at the true
pose, so the input does not depend on the estimate), the server reproduces
it within a few centimetres, so it could be measured open loop.

- **VIO.** The yaw is good to 0.4 degrees for 90 s, then drifts 4.5 degrees
  in 30 s while the drone turns fast (up to 46 degrees/s) along a hallway of
  blank walls. Halving the turn rate cost views (16 instead of 29); its
  error was not measured, because the run ran out of time before landing
  and a panic lost its trajectories (now the report says "NOT landed" and
  keeps the run).
- **The mapper saw it.** From 184 s it accepted dozens of loops back to the
  hallway's first visit, each measuring a rotation 4.6 degrees off the VIO.
- **It corrected late.** The background global BA ran on one thread; at
  about 1000 keyframes a pass took 50-60 s, so those loops moved the
  answered pose at 235 s. More iterations a pass made the passes slower and
  fewer. With visloc-rs's loop-closure factors the estimate broke (1.3 m
  mean): a loop 21 degrees off was among those accepted.
- **And at the wrong end.** The mapper leaves the gauge free, so the pass
  that took the loops in turned the map's start, not its end. Taken back to
  the first keyframe's VIO pose, the final error went from 28 to 5 cm, but
  the mean did not change.
- **The fix** (visloc-rs `basalt_vio_stream_server --pose-graph`, which 165
  uses). Each accepted loop gets a relative pose from a rigid fit of the
  two keyframes' stereo points, and a 4-DoF pose graph (position and yaw
  over the keyframes' VIO poses, loops that disagree dropped) is solved on
  every loop, in about 90 ms at 1000 keyframes. On the replay: 23 to 9 cm
  mean, 85 to 30 cm worst. Flying on it, the table's last row.

Reproduce (visloc-rs as above):

```bash
RNE_MESH_SCENE=$S/stage.glb cargo run --release -p aerial_active_slam --example 165_aerial_active_slam -- \
  --visloc ../visloc-rs/target/release/examples/basalt_vio_stream_server --out $S/drone
python3 tools/visual_active_slam_tsdf.py $S/drone out.mp4 --aerial
```

##### Over Shibuya (PLATEAU)

![The drone over Dogenzaka, Shibuya: PLATEAU LOD2 buildings with their photos](media/visual-slam-aerial-city.png)

The same mission over a city block: `--city DIR` loads PLATEAU's 2020 Tokyo
LOD2 buildings (`scripts/fetch_plateau_tokyo.py --textures --texture-size
1024`, CC BY 4.0 compatible) in a 220 m square up Dogenzaka from the
scramble crossing, where the LOD2 buildings stand closest (102 of them,
105 photos; round the crossing itself, 66 in a 240 m square).

- **Scale** (`scale.rs`). The mission's distances move into one place: 1 m
  voxels, 35 m camera range, candidate views every 6 m at 8-28 m within
  70 m, a 0.5 m drone at 3 m/s, a 0.6 m stereo baseline (at 20 m a 6 cm
  one sees about a pixel of disparity; the runs in the table below flew
  0.2 m, the loop runs further down 0.6 m). The apartment's values are
  the default, unchanged.
- **Stage** (`city.rs`). Buildings with their photos packed into atlases
  (1024 px a photo), a terrain from the buildings' ground heights, the
  roads draped on it, and both paved with textures that do not repeat
  within 14 m: a regular slab grid gave the tracker look-alike corners. The
  collision grid is a bitset at 0.25 m. The take-off pad is the clear spot
  nearest the centre.
- **Sky.** Pixels that see nothing within range clear the space they look
  through; otherwise the sky above the drone stays unknown and there is no
  flying space.
- **Landing.** With 1 m voxels the map does not know a surface's height to
  the centimetre; the descent aims 1.5 m below it and ends on touchdown.

| run | explored | surface seen | views | distance | landed | collisions | estimate error (mean / max) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| round the crossing, square ground grid | — | 25.0 % | 41 | 317 m | lost (outside the map) | 1 | diverged after 130 s |
| Dogenzaka, irregular paving | 240 s (time up) | 34.8 % | 58 | 523 m | a surface 0.37 m up, flat | 0 | 2.5 / 5.7 m |

- The first run drifted to 3 m in 120 s, then flew out over the empty
  ground east of the crossing, where only the grid was in view, and the
  estimate ran away. The second, among more buildings and on irregular
  paving, held: 2.5 m mean over 523 m (about 0.5 % of the distance).
- A third of the observable surface in 240 s: the block is large for the
  time; coverage was still rising about a point every 4 s.
- A city run takes about 30 minutes on 4 CPU cores with visloc-rs.

###### Closing loops on purpose

The Dogenzaka run above got no correction from visloc-rs: its loops
matched buildings 20-60 m away, and the pose graph's loop fit (a rigid
fit of the two keyframes' stereo points) took points within 8 m only.
Three changes, two in visloc-rs and one in the mission:

- **Reach.** The server takes stereo points out to 60 m for a loop
  (`--loop-depth`, `loop_depth_m` in `scale.rs`).
- **Angles, not points.** At 40 m a 0.6 m stereo pair's depth is good to
  about 4 m, and a rigid fit of such points was off by metres and degrees
  against the truth. The loop is fitted instead to the angles between one
  keyframe's stereo points and the other keyframe's rays
  (`--loop-pointwise 0.5`), which depth errors hardly move: replaying a
  recorded flight, the loop edges came to 0.1-0.4 m of the truth and the
  answers' error from 0.83 m mean / 2.68 m max to 0.52 / 1.30 m.
- **Going back.** A flight that only explores seldom sees a place twice.
  Every 150 m flown (on the estimate) the drone flies back to the earliest
  view it held within 105 m (where it had drifted least), faces the way
  it faced then and holds up to 6 s for visloc-rs to recognise the place,
  then explores on (`--revisit-after M`; off in the apartment).

| run (0.6 m baseline, same mission) | revisits | surface seen | distance | landed | collisions | estimate error (mean / max / at the end) |
| --- | --- | --- | --- | --- | --- | --- |
| exploring only | 0 | 34.8 % | 503 m | a surface 11.4 m up, flat | 0 | 1.02 / 2.92 / 2.79 m |
| going back every 150 m | 3 (each closed a loop) | 32.5 % | 553 m | on the pad's ground, flat | 0 | **0.56 / 1.26 / 0.26 m** |

- Going back costs a little exploration (two points of surface in
  240 s) and halves the error; the final error is a tenth.
- A loop to a view that had already drifted takes only the drift since:
  revisiting the nearest view, the first try's loop at 120 s left the
  error at 1.1 m. The earliest view in reach was the take-off hover each
  time after that.

###### Traffic

`--movers` puts 24 cars (5-10 m/s) and 60 people (1-1.6 m/s) on the
block, each going to and fro along a straight stretch of road (the
PLATEAU roads rasterized at 1 m), drawn in every camera frame but not in
the ground truth's surface. Where each is depends on the time alone, so
a run is reproducible (`movers.rs`). The report now counts the map's
occupied voxels more than a voxel from any surface, and how many of those
are within 3 m over it (where traffic leaves its marks).

| run (with revisits) | estimate error (mean / max / at the end) | stray voxels (of occupied) | landed |
| --- | --- | --- | --- |
| no traffic | 0.38 / 1.48 / 0.30 m | 0 | flat |
| traffic | diverged at 60 s (162 m) | — | not flat, out of the map |
| traffic, `--moving-tracks` | 1.08 / 3.14 / 3.11 m | 4679 (10.9 %) | flat |
| traffic, ground-truth poses | 0 | 143 (0.4 %), all within 3 m over the street | flat |

- **Tracking.** A car seen from 10-30 m is a few pixels, but its tracks
  move against the IMU's prediction, and with 84 of them about the VIO
  ran away at 60 s. visloc-rs's box-free moving-track filter (a track
  whose error against the IMU-predicted pose is over 3 px and 4 times
  the frame's 30th-percentile error for two frames is left out for a
  second; `--moving-tracks`, on over the city) kept it: 1.08 m mean, with
  the loops still closing on each revisit. Traffic still costs accuracy
  (0.38 m without); tighter thresholds (2 px, 3 times) gave 0.80 m
  replaying the same flight, one replay, so the defaults stay.
- **Mapping.** With the poses right, the cars and people left 143 stray
  voxels: where they stood when last seen. Rays to the street behind a
  car's old place clear it; the rest are places not looked at again. The
  4679 of the visloc-rs run are mostly walls doubled by the 1-3 m drift,
  at any height.

###### Several drones

`--drones N` flies N drones from pads 20 m apart (the clear spots nearest
the centre), each with its own rig, visloc-rs server and output folder
(`DIR/droneN`), taking turns one control period each so they keep time.
They build and plan on one voxel map, each at its own estimate. A view's
gain leaves out frontier another drone's view was promised, so two drones
do not fly to see the same unknown; views and landing sites keep 10 m
(`separation_m`) from the other drones and their goals. Each camera sees
the others (a hub, crossed arms and four rotors, `DroneLook`), and the
report gives how close they came. Three drones, the same 240 s, no
traffic, with revisits:

| run | surface seen | estimate error (mean per drone) | closest | stray voxels | collisions |
| --- | --- | --- | --- | --- | --- |
| one drone | 27.0 % | 0.38 m | — | 0 | 0 |
| three drones, unseen by each other | 42.0 % | 0.40 / 0.17 / 0.43 m | 11.8 m | 0 | 0 |
| three drones, seen by each other | 48.5 % | 0.52 / 0.22 / 0.51 m | 8.8 m | 376 (0.5 %) | 0 |

Every revisit but one closed a loop. The drones seen by the others leave a
few stray voxels where they were, and their tracks are among those the
moving-track filter drops. One drone of each three-drone run came down on
a site the map had as flat that is not (a 0.25 m step on a roof edge, the
Dogenzaka slope): the landing site's flatness is the map's, at 1 m
voxels.

```bash
cargo run --release -p aerial_active_slam --example 165_aerial_active_slam -- \
  --city target/plateau/tokyo23_1k --drones 3 --visloc ../visloc-rs/target/release/examples/basalt_vio_stream_server --out $S/swarm
```

[![Three drones over Dogenzaka fused into one TSDF on their visloc-rs poses](media/visual-slam-aerial-swarm-tsdf.png)](media/visual-slam-aerial-swarm-tsdf.mp4)

The video fuses the 4612 RGB-D frames of the run where the drones see each
other into one 0.4 m TSDF, each at the pose its own visloc-rs estimated,
with drone 1's path in orange, drone 2's in green and drone 3's in pink.
Each drone's estimate starts at its pad, so `--also` places the other runs
by where their pads are from the first:

```bash
python3 tools/visual_active_slam_tsdf.py $S/swarm/drone1 docs/media/visual-slam-aerial-swarm-tsdf.mp4 \
  --also $S/swarm/drone2 $S/swarm/drone3 --aerial --rest-height 0.3 --voxel 0.4 --trunc 1.0 \
  --max-depth 35 --cut 60 --height 50 --below 15 --lens 2 --render-every 12
```

With `--meet` the drones correct each other. Each keeps a cam0 frame with
its depth every 4 m or 0.35 rad of turn, with its estimate and how far it
has flown since its last fix (a loop closed or a meeting). With
`--meet`, a revisit flies to the pose of a frame another drone kept, not
to one of its own. There visloc-rs's `M` matches the camera to that frame:
ORB features of the frame with depth, searched near where the two
estimates put them, then P3P RANSAC. Each drone is placed by the other's
estimate and handed to its own server's pose graph as a prior (`A`). The
prior's sigma is 0.15 m combined with the other's drift (0.15 m + 0.4 % of
the metres flown since its fix), and it is dropped beyond 3 sigma or 4 m
from the estimate. The drones explore apart, so before this they never saw
the same place close enough to match: across a street, a view a few metres
off already sees other walls.

In the same three-drone run, drone 3 met drone 1's frame from 14 s twice.
At 123 s it had drifted 1.04 m on visual-inertial odometry. The match put
it 0.07 m from the truth with 30 inliers, and its estimate dropped to
0.45 m at once. At 180 s the match was 0.04 m off the truth with 52
inliers, and the error went from 0.46 m to 0.32 m. That run corrected
only part of the drift: the graph's VIO edges (0.01 m a keyframe, kept tight so false loops are dropped) let
it bend about 0.2 m over 500 keyframes, as far as the prior's own sigma.
Loosening them to 0.03 m let four false loops through at 27 s and threw
drone 3 1.9 m off. So the servers now weigh a meeting's prior as if its
sigma were a quarter of its own (visloc-rs's `--prior-sigma-scale 0.25`),
and still drop it past three of its own sigmas. Weighting it at a quarter
of its sigma and gating it there too dropped drone 1's correct match 1.5 m
from its estimate. A drone also places the other's frame only if it had
drifted less than that frame had.

A meeting now takes back the whole drift. With the gate also at a
quarter, drone 3 met drone 1's frame at 156 s and went from 0.32 m to
0.05 m, staying near 0.2 m to the end. With the gate at the prior's own
sigma, drone 1 met drone 3's frame at 162 s and went from 0.30 m to
0.09 m. That run's means are 0.40 / 0.15 / 0.92 m, with 54.9 % of
the surface seen, against 0.52 / 0.22 / 0.51 m and 48.5 % without
meetings. Drone 3 met no one in that run: its frame from 16 s was placed
by drone 1, which fixed that old frame but not the metre it had drifted
since. Each run has one or two meetings, and the routes differ from run
to run, so a single run's means do not yet show the meetings beating
their absence.

Drones did fly to each other's frames, but turned back before matching.
A revisit ended on any new correction, and a drone's own loops close
every few seconds, so drone 3 gave up its two trips to drone 1's frame
with no match tried. A revisit to another drone's frame now ends only
on a meeting. In the next run drones 1 and 3 met twice, at 160 s and
256 s. Each match was 0.06 to 0.11 m off the truth and moved the
estimate by about 1 m. The means are still 0.59 / 0.15 / 0.68 m, with
47.0 % of the surface seen. Drone 1 dropped to 0.38 m after its
meeting. It then flew 90 m away to explore and drifted back to 1.1 m.
The trips also took time from exploring. A meeting removes the drift
once, but the drift returns within the next 150 m.

Own loops close to frames a few seconds old and do not bound the
drift, so a drone now also goes to meet after it has drifted 0.45 m
by its drift model since its last meeting, about 75 m. It goes only
to another drone's frame within half that, and looks again every
quarter. In that run drones 1 and 3 met five times each between 133 s
and 218 s. Drone 1 fell from 0.80 m to 0.24 m and stayed near 0.2 to
0.35 m. The means are 0.37 / 0.27 / 0.54 m (0.39 m across the three)
with 47.2 % of the surface seen, against 0.42 m across the three
without meetings. Drone 2 never met anyone; its error is its own
route's. The late matches to drone 3's newer frames were 0.33 m off
the truth, because those frames had drifted too.

To see whether that holds beyond one run, the same flight was run in
pairs, without and with `--meet`. The routes were varied through
`--nbv-weight` (10, 12, 15 and 18). Each pair shares a weight.

| `--nbv-weight` | without: drones 1 / 2 / 3, mean | with `--meet` | surface seen without / with |
|---|---|---|---|
| 10 | 0.39 / 0.19 / 0.38, 0.32 | 0.60 / 0.18 / 0.31, 0.36 | 43.1 / 45.5 % |
| 12 | 0.66 / 0.17 / 0.66, 0.50 | 0.41 / 0.24 / 0.50, 0.38 | 50.9 / 54.0 % |
| 15 | 0.52 / 0.22 / 0.51, 0.42 | 0.37 / 0.27 / 0.54, 0.39 | 48.5 / 47.2 % |
| 18 | 0.57 / 0.15 / 0.79, 0.50 | 0.36 / 0.17 / 0.37, 0.30 | 45.6 / 44.8 % |

Over the four pairs the mean error is 0.43 m without meetings and
0.36 m with them, 17 % less. For drones 1 and 3, the two that met, it
is 0.56 m and 0.43 m. Drone 2 met no one in any run; it stays near
0.2 m either way. Meetings won three of the four pairs. In the fourth,
at weight 10, drone 1 met only twice and drifted to 0.6 m between
meetings. The surface seen is 47.0 % without and 47.9 % with, so the
trips cost no coverage. Four pairs, with the paired differences
spread by 0.11 m, are still too few to call the gain certain.

A kept frame holds the estimate the drone had when it took it. Later
loop closures do not move it, so a late match can pass drift on. A
trial moved each kept frame after every correction to where the
drone's pose graph now puts it: the correction of the last keyframe
before the frame, applied to the frame's VIO pose. The same four
weights were flown again with `--meet` and this re-placement. The
drones moved their kept frames by 30 m to 160 m each over a run.

| `--nbv-weight` | with `--meet` | with re-placement: drones 1 / 2 / 3, mean | surface seen |
|---|---|---|---|
| 10 | 0.36 | 0.77 / 0.21 / 0.32, 0.43 | 49.5 % |
| 12 | 0.38 | 0.44 / 0.21 / 0.26, 0.30 | 52.2 % |
| 15 | 0.39 | 0.83 / 0.21 / 0.33, 0.46 | 42.9 % |
| 18 | 0.30 | 0.38 / 0.23 / 0.44, 0.35 | 50.3 % |

The mean is 0.39 m, against 0.36 m without the re-placement; it won
one pair of four. Drone 3 did better in three of the four runs. Drone
1 lost the runs at weights 10 and 15: late in each, its revisits to
drone 3's frame from 14 s ended without a match, and it drifted to
about 1.5 m. That frame is from before any correction, so the
re-placement barely moved it. The difference, 0.03 m, is well inside
the spread between runs, so the re-placement was left out.

[![Drones 1 and 3 correcting each other's estimates over Dogenzaka](media/visual-slam-aerial-meet.png)](media/visual-slam-aerial-meet.mp4)

The video is the weight-12 run with meetings, from above. Each drone's
true path is faint, the pose it steered on is in its colour, and the
error between the two is red. The grey dots are the drones' visloc-rs
landmarks. Around the two meetings that moved an estimate by more than
0.25 m, the view zooms in and slows. At 130.5 s drone 3 matched drone 1's
frame from 14 s and went from 0.62 m to 0.09 m. At 239.2 s drone 1
matched drone 3's frame and went from 0.58 m to 0.12 m. On the right
is each drone's error against time, with each meeting marked. The tool
reads only the run's trajectories, landmarks and log, so the images can
be deleted first. The truth places each drone's frame on the city for
the picture only:

```bash
python3 tools/aerial_meet_video.py $S/mt12 $S/mt12.log docs/media/visual-slam-aerial-meet.mp4
```

[![Drone 3 matching drone 1's frame over Dogenzaka, seen in 3D](media/visual-slam-aerial-meet-3d.png)](media/visual-slam-aerial-meet-3d.mp4)

The same in 3D, from another run at weight 12 with meetings that kept its
images. Example 165 draws the city itself here: `--render-views POSES
DIR` renders the stage and the drones from the cameras a file lists,
colour and depth, instead of flying. The tool moves that camera in a
slow turn over the block and down to each meeting that moved an estimate
by 0.25 m or more. It draws the paths over the picture, dimmed where the
depth puts a building in front. At 159.3 s drone 3 matched drone 1's
frame from 14 s and went from 0.53 m to 0.12 m. The frame is drawn where
drone 1 took it, and the two images matched are on the right. Drone 1's
meeting at 244.0 s took it only from 0.79 m to 0.45 m, so the camera
stays up there:

```bash
python3 tools/aerial_meet_3d.py $S/meet $S/meet.log docs/media/visual-slam-aerial-meet-3d.mp4 \
  --city target/plateau/tokyo23_1k
```

[![Three drones' visual SLAM maps growing over Dogenzaka](media/visual-slam-aerial-map-3d.png)](media/visual-slam-aerial-map-3d.mp4)

With `--map` the same run shows the SLAM itself. Each drone's visloc-rs
landmarks appear as they are first seen, the newest bright, and its
keyframes as small cameras, all in its colour, over a faint city. On the
right is each drone's cam0 at its latest keyframe, with the landmarks it
tracks there. Each map is placed by its gauge, fitted on the first 30 s
of keyframes to the estimate the drone steered on, and not on the truth.
Where a drone has drifted, its points stand off the buildings. By the
end drones 1 and 3 each have about 1000 keyframes and 8000 to 10000
landmarks. Drone 2 landed at 146 s with 632 keyframes and 2500. At a
meeting the matched keyframe is drawn bold and linked to the drone:

```bash
python3 tools/aerial_meet_3d.py $S/meet $S/meet.log docs/media/visual-slam-aerial-map-3d.mp4 \
  --city target/plateau/tokyo23_1k --map
```

```bash
cargo run --release -p aerial_active_slam --example 165_aerial_active_slam -- \
  --city target/plateau/tokyo23_1k --drones 3 --meet --visloc ../visloc-rs/target/release/examples/basalt_vio_stream_server --out $S/meet
```

```bash
python3 scripts/fetch_plateau_tokyo.py --textures --texture-size 1024 --output target/plateau/tokyo23_1k \
  53393585 53393586 53393595 53393596
cargo run --release -p aerial_active_slam --example 165_aerial_active_slam -- \
  --city target/plateau/tokyo23_1k --visloc ../visloc-rs/target/release/examples/basalt_vio_stream_server --out $S/city
```

[![The Dogenzaka run fused into a TSDF on the visloc-rs poses, seen from above](media/visual-slam-aerial-city-tsdf.png)](media/visual-slam-aerial-city-tsdf.mp4)

The video fuses the run's 1729 RGB-D frames at the poses visloc-rs
estimated (no ground truth, no LiDAR) into a 0.4 m TSDF of about
200 x 215 x 50 m, with the flown path in yellow. The tool's city options
set the drone's rest height, the volume's top and how far below the pad
it reaches (the street climbs Dogenzaka), and a longer lens so the tall
buildings lean out less:

```bash
python3 tools/visual_active_slam_tsdf.py $S/city docs/media/visual-slam-aerial-city-tsdf.mp4 --aerial \
  --rest-height 0.3 --voxel 0.4 --trunc 1.0 --max-depth 35 --cut 60 --height 50 --below 15 --lens 2 --render-every 4
```

###### All drones in 6 DoF after the flight

In flight each drone's visloc-rs pose graph is 4 DoF and holds only its
own loops and the meetings it made. The mapper's bundle adjustment at
the end is 6 DoF but knows no meetings and has a free gauge. For a
better map at no cost in flight time, `tools/aerial_joint_graph.py`
solves every drone together after the flight. Its nodes are the
mapper's keyframes and its odometry their relative poses from the
adjustment. Each meeting the example logs to `droneN/meetings.txt` (the
query camera in the peer camera's frame, and whether the drone used it)
joins two drones, with a Cauchy loss. The gauge is the known pads and
the first 30 s of each drone's own estimate. It writes
`droneN/slam/trajectory_joint.tum`; `--check` places depth points at the
estimated and the true poses and compares their distance.

Over three runs (weight 12 and 18 with meetings, 12 without), the mean
map error over the three drones, in metres:

| run | steered on | mapper alone | joint |
| --- | --- | --- | --- |
| weight 12, 4 meetings | 0.35 | 0.37 | 0.27 |
| weight 18, 2 meetings | 0.36 | 0.31 | 0.26 |
| weight 12, no meetings | 0.35 | 0.19 | 0.22 |

With meetings the joint solve is best: they pull a drone whose
adjustment has drifted in yaw back onto the others (drone 3 at weight
12 goes from 0.56 to 0.31 m). Without them it is about the mapper's, a
little worse because 30 s of in-flight estimate holds its gauge where
the mapper alone gets a rigid fit. Adding the 4 DoF pose graph's last
solution (on the whole flight, with its meetings) as a loose prior
helped the runs with meetings a little but made the run without them
worse (one drone's was 0.68 m off), so it is left out. Three runs and a few meetings each are not enough to
say more. The solve takes about 25 s for 2800 keyframes:

```bash
python3 tools/aerial_joint_graph.py $S/meet --check
```

A false match would pull two drones' estimates apart, so a meeting is
now checked before it is used. The drone also matches its frame to the
other's kept frames next to the one matched (within 8 m and 0.6 rad,
the nearest two, until one matches). The two matches must place it
within 0.3 m of each other, or the meeting is dropped. If neither
frame matches, the meeting is used unchecked, as before.

No meeting was dropped in the two flights with the check, so its effect
in flight is not shown. The one at weight 12 tried only the nearest
frame, the one at weight 18 the nearest two:

| `--nbv-weight` | check | meetings, dropped | surface seen | joint map error |
| --- | --- | --- | --- | --- |
| 12 | no | 4, - | 54.5 % | 0.27 m |
| 12 | one frame | 6, 0 | 53.6 % | 0.27 m |
| 18 | no | 2, - | 49.4 % | 0.26 m |
| 18 | two frames | 4, 0 | 52.7 % | 0.32 m |

At weight 18 all four meetings were checked (0.04 to 0.13 m apart), and
each match was within 0.06 m of the true relative pose. Nothing was
dropped, so the check did not cost the map the 0.06 m; these are single
flights. What a check like this cannot see is the drift of the other
drone's frame: two of those four frames were themselves 0.5 m off.

Bad matches are rare: of the 17 recorded in six earlier flights, one
was off by more than 0.13 m (0.46 m). To see the rule work, the
frames of 66 candidate meetings from those flights were rendered again
and matched by the real server, with the search started up to 4 m off.
The rule itself was a copy in a script, not the example's code:

| frames tried | good matches (< 0.1 m off) dropped | middling (0.1 to 0.3 m) | bad (over 0.3 m) |
| --- | --- | --- | --- |
| 1 | 0 of 245 | 5 of 51 | 1 of 18 |
| 2 | 0 of 245 | 5 of 51 | 15 of 18 |
| 4 | 3 of 245 | 15 of 51 | 17 of 18 |

The 18 bad ones come from only four meetings, so 15 of 18 is a rough
figure. Frames from a place more than 15 m away never matched (0 of
1320). The check is insurance against a rare bad match, not a gain in
accuracy.

###### Where each drone's drift grows

The recorded flights (57 drone flights over Shibuya) say the VIO drifts
at a steady rate, about 7 cm per 2 s, nearly the same hovering, moving,
turning or climbing, and 0.5 degrees of yaw per minute. It is a little
worse high up or seeing only far things. The exception is a wall or roof
a few metres away filling the view: one drone lost 13 m in about 10 s
before landing.

Two inputs from example 165 were wrong, and are fixed:

- **The IMU did not add up to the flight.** Each step moved the drone by
  its new velocity but reported the mean acceleration, and gave the force
  in the attitude at the end of the step, where a preintegration applies
  it halfway. The drone now moves by the mean velocity, and a unit test
  integrates the IMU back to the motion.
- **The principal point was half a pixel off.** visloc-rs's pixel (0, 0)
  is a pixel's centre, so a 640x480 image is centred at (319.5, 239.5).
  A fit to two flights' images gave the same. Examples 113 and 164 had
  the same offset.

A third change was tried and left out: a larger VIO window (5 recent
frames and 12 keyframes, for 3 and 7). Replaying seven recorded drone
flights through the VIO alone, it helped:

| replay | mean VIO error | drift over 64 s |
| --- | --- | --- |
| as recorded | 0.53 m | 46.5 cm |
| principal point | 0.57 m | 45.8 cm |
| and larger window | 0.45 m | 38.8 cm |
| and IMU | 0.39 m | 38.5 cm |

In flight, all three together did not make the map better (three drones,
mean; one flight per row):

| `--nbv-weight` | changes | surface seen | joint map error | VIO drift over 64 s |
| --- | --- | --- | --- | --- |
| 12 | none | 54.5 % | 0.27 m | 54 cm |
| 12 | none | 53.6 % | 0.27 m | 44 cm |
| 12 | all three | 52.5 % | 0.27 m | 43 cm |
| 18 | none | 49.4 % | 0.26 m | 41 cm |
| 18 | none | 52.7 % | 0.32 m | 50 cm |
| 18 | all three | 54.6 % | 0.32 m | 62 cm |

The larger window made the VIO about 1.5 times slower for no gain seen in
flight, so it stays at 3 and 7. The other two stay because the old inputs
were wrong, not because the map improved; the two without the window have
not been flown over the city for a full flight. In both flights the
mapper also corrected drone 2 less often (3 and 9 times, for 25 to 54
before); why is not known.

One of these flights dropped a meeting, the first time in flight: its two
matches were 0.36 m apart. Whether that match was wrong was not recorded.

###### Landing and looking where there is something to track

The bursts of drift above come from images with next to nothing on them,
not from being close. In 39 recorded drone flights three drones lost more
than 0.2 m in half a second for seconds on end: two hovering in front of a
near-black wall that filled the view, one landing on a plain roof (13 m).
All three were in flights of the partitioned variant, which is not in the
example. The 559 half seconds with a surface within 5 m over half the
view, drawn again:

| image with texture | half seconds | off by more than 10 cm |
| --- | --- | --- |
| under 5 % | 115 | 46 |
| 5 % and over | 444 | 8 |

So with less than 5 % of the image textured (about one image in fifty):

- a drone hovering at a place it came back to, for a loop to close, leaves
  after 0.5 s;
- the place is not kept as one to come back to, for itself or another.

And a landing site must show 150 of the 1200 rays of a view on textured
surfaces in some heading, or the site with the most is taken. The drone
turns to that heading before it goes down. Over streets every heading had
texture on 17 to 60 % of the image; on roofs 10 m up and more it was 2 to
25 %, depending on the heading.

The roof landing that failed, flown again by script and rendered (level
body, the VIO alone, four IMU noise seeds, all within 0.1 m of each
other):

| heading on the way down | before the descent | at touchdown | 4 s later |
| --- | --- | --- | --- |
| as flown | 1.0 m | 9.0 m | 18.4 m |
| turned by 135 degrees | 2.1 m | 1.7 m | 1.7 m |
| turned by 180 degrees | 1.2 m | 1.1 m | 1.1 m |

Full flights with three drones over Shibuya, to look for side effects:

| flight | weight | surface seen | mean map error, joint |
| --- | --- | --- | --- |
| six earlier flights | 12, 18 | 49.4 to 54.6 % | 0.26 to 0.32 m |
| rules, also leaving blank views while exploring | 18 | 42.4 % | 0.26 m |
| the same | 12 | 46.8 % | 0.32 m |
| rules as above | 18 | 44.7 % | 0.27 m |
| without the rules | 18 | 45.8 % | 0.20 m |

(Two more at weight 12 stopped before the end, for want of disk and of
memory.) Leaving blank views while exploring was dropped: near surfaces,
none of 17 blank spells while exploring had started a drift. The flight
without the rules saw as little as those with them, so they are not what
made the coverage low; one flight each does not settle smaller effects.

What the flights that saw little share is the late views: after 140 s, 15
to 21 of their 28 to 34 views promised fewer than 250 voxels, against 0
to 3 of 24 to 36 in four of the five best (correlation with the coverage
over the ten flights: -0.92). After a revisit, drone 1 picks off leftovers
near the centre instead of flying on to where hundreds of voxels are left.

###### Leftovers later: views by the voxels per second

`voxels - W * path` prefers a leftover next door to a large area farther
on. Two other scores, tried on flights at the true pose (no `--visloc`,
frames at 4 Hz, three drones over Shibuya, about 25 minutes each with three
at once). A flight is repeated by changing `--revisit-after`, which sends
it another way from the first revisit on. First, three flights each (140,
150, 160 m):

| score | surface seen, mean | late views under 250 voxels |
| --- | --- | --- |
| voxels - 18 path (`--nbv-weight 18`) | 44.3 % | 56 % |
| voxels - 12 path | 46.4 % | 44 % |
| voxels / (path + 6 m) | 43.9 % | 24 % |
| **voxels / (path + 12 m)** | 50.6 % | 11 % |
| views of 250 and more first, then 18 path | 49.5 % | 0 % |
| views of 250 and more first, then 12 path | 46.3 % | 3 % |

So the small late views are not the whole story: with 12 path they went
and the coverage did not rise. Then the best of these against what was the
default (15 path) in twelve new pairs, 125 to 178 m:

| | 15 path | voxels / (path + 12 m) | difference |
| --- | --- | --- | --- |
| surface seen, mean of 12 | 45.5 % | 47.6 % | +2.0, standard error 0.8 |
| pairs won | 4 | 8 | |

The gain is small, a third of what the first three flights promised (it
was picked there as the best of several), and p is about 0.03 by flipping
signs; six pairs were added after the first six gave +2.3 with p about
0.1. It is the city's default now (`ViewScore::Rate`); the 12 m are the
4 s of flight that speeding up, braking and turning cost, roughly.
`--nbv-weight W` gives the old score, and the apartment keeps it, not
having been tried.

One side effect: the drones cross each other's way more. Nothing in the
example keeps them apart on the way, only their goals (10 m). In the twelve
pairs they came within 8 m of each other in four flights (2.8, 3.8, 6.1 and
6.7 m), against none with 15 path. Flights with
`--meet` came as close with the old score too (under 5 m in 11 of 17).

A full flight with visloc-rs and `--meet` (150 m between revisits), before
the drones gave way to each other:

| score | surface seen | mean map error, joint | drones closest |
| --- | --- | --- | --- |
| 18 path, main before this work | 45.8 % | 0.20 m | 3.3 m |
| 18 path, texture rules | 44.7 % | 0.27 m | 4.2 m |
| voxels / (path + 12 m), texture rules | 46.4 % | 0.21 m | 1.6 m |

One flight each: the map is as good as before, and the coverage agrees
with the small gain above without proving it.

###### Giving way in flight

Each drone looks 4 s ahead at where it and the others are heading and, if
that brings two within 6 m, flies the velocity nearest to the one it wanted
that does not (`avoid.rs`). They share estimated positions and velocities.
A drone taking off, descending or landed does not give way.

The twelve flights above with voxels / (path + 12 m), again with giving
way (true poses, no visloc-rs):

| revisit after | closest, without | closest, with | seen, without | seen, with | gave way |
| --- | --- | --- | --- | --- | --- |
| 125 m | 12.6 m | 12.6 m | 41.2 % | 41.2 % | 0 s |
| 130 m | 6.1 m | 6.5 m | 41.2 % | 41.1 % | 1.3 s |
| 135 m | 11.4 m | 11.4 m | 47.6 % | 47.6 % | 0 s |
| 138 m | 12.6 m | 12.6 m | 47.9 % | 47.9 % | 0 s |
| 142 m | 11.1 m | 11.1 m | 44.9 % | 44.9 % | 0 s |
| 145 m | 8.8 m | 9.1 m | 45.8 % | 45.4 % | 3.1 s |
| 152 m | 12.5 m | 8.5 m | 53.3 % | 46.3 % | 0.7 s |
| 155 m | 12.5 m | 6.5 m | 53.6 % | 46.5 % | 2.6 s |
| 162 m | 2.8 m | 6.1 m | 48.5 % | 47.9 % | 11.7 s |
| 165 m | 8.1 m | 8.1 m | 47.5 % | 47.5 % | 0 s |
| 170 m | 6.7 m | 7.3 m | 52.6 % | 52.6 % | 1.7 s |
| 178 m | 3.8 m | 8.5 m | 46.8 % | 48.8 % | 0.1 s |
| least / mean | 2.8 m | 6.1 m | 47.6 % | 46.5 % | |

It keeps the 6 m. Whether it costs coverage is open: -1.1 points with a
standard error of 0.8, nearly all of it from 152 and 155 m. Those two are
the same flight up to 138 s, where a moment of giving way shifted a drone
by 0.2 s, the next views went to the other drones, and the rest of the
flight differed. Flights without giving way differ as much from one
revisit distance to the next (45.8 % at 145 m, 53.3 % at 152 m).

Full flights (visloc-rs, `--meet`, 150 m between revisits), one each:

| | not giving way | giving way | and views to go back to kept clear |
| --- | --- | --- | --- |
| drones closest | 1.6 m | 5.8 m | 6.4 m |
| surface seen | 46.4 % | 52.6 % | 50.2 % |
| map error, joint, drones 1 / 2 / 3 | 0.15 / 0.17 / 0.31 m | 0.38 / 0.17 / 0.32 m | 0.22 / 0.18 / 0.33 m |
| the same, mean | 0.21 m | 0.29 m | 0.24 m |
| meetings | 4 | 1 | 3 |
| gave way, all drones | | 19 s | 5 s |

The gap holds on estimates 0.3 to 0.7 m off on average. In the second
flight the map got worse with fewer meetings, and one of them was lost to
giving way: at 205 s two drones set out within 0.3 s for the same place,
one to another drone's view and one to its own, and the first had to stay
6 m off the second and never arrived. Views and landing sites kept clear of
where the others go, the views to go back to did not. Now they do
(`taken`): a drone passes over one where another is or is going. In the
third flight that sent drone 3 to another view at 89 s, every later revisit
met another drone, and the drones gave way less. With one flight each, the
0.03 m left to the first are not a difference to rely on.

###### Touching down

About one landing in six was reported on a step of 25 cm. The steps were
cells of the collision grid on ground that slopes by a degree or so; the
report now looks at the triangles under the legs. Of 238 recorded landings,
38 had been called uneven; two were, both across the seam between
neighbouring roofs (an 18 cm step, a 20 cm gap 10 m deep, which had passed
as flat). The 1 m map shows neither, and nothing avoids them yet.

One landing in the full flights above was wrong in another way: the
estimated height had sunk by about 1.6 m, the descent aimed 1.5 m under
where the ground should be on that estimate, and the drone stopped 20 cm
up and counted as landed. Now it goes on down until the legs touch. Short
flights with the estimate made to sink after the site was chosen, with the
body's height over the ground at the end (0.1 to 0.35 m
when it stands):

| estimate sinks by | before | now |
| --- | --- | --- |
| 1.6 m | 0.63 m | 0.13 m |
| 3 m | 1.35 m | 0.13 m |

###### Another way back

In 35 full flights 13 of 252 revisits ended with 5 m or more still to go:
the drones gave up as soon as any voxel of the planned path turned
occupied. In the flight after the landing change one drone lost two
meetings in a row that way, and its map error came out at 0.42 m
(0.22 m the time before; one flight each, so not shown to be the cause).
Replaying that flight's depth images reproduced one of the two: a building
about 15 m ahead, in voxels the map had wrongly held free.

Now a drone looks only at the part of the path still ahead and plans
another way to the same view; it gives up when there is none. Short flights
on the true pose, with a 7 x 7 x 3 m wall put in the map across the path 2 s
into each revisit (rays through it clear it again, sometimes before the
drone looks):

| revisit after | before: given up | now: given up |
| --- | --- | --- |
| 110 m | 2 of 5 | 0 of 5 |
| 140 m | 2 of 2 | 0 of 2 |

Every revisit flown out reached its view, with no collisions. Four pairs of
flights with an estimate up to a metre off never had the way blocked, and
flew the same before and after. In the replay the way around was itself
gone 0.75 s later, so some revisits will still end early.

One full flight with visloc-rs, next to the one before the change (one each,
not reproducible, so the differences prove nothing):

| | before | now |
| --- | --- | --- |
| revisits given up on a blocked way | 2 of 8 | 0 of 8 |
| surface seen at the end of exploring | 53.6 % | 54.5 % |
| all landed at | 263 s | 262 s |
| meetings used by the joint graph | 3 | 2 |
| joint map error, drones 1 / 2 / 3 | 0.42 / 0.18 / 0.34 m | 0.39 / 0.33 / 0.32 m |
| closest approach | 7.6 m | 5.8 m |

All three landed flat with no collisions. The flight does not log a new way
being planned, so it does not show whether the change came into play.

###### Arrived, and no match

In each of the last three full flights one revisit reached another drone's
view, hovered there for about 7 s and left without a correction. Each time
it was drone 1, at a view of drone 3's with 171 corners that have depth.
The saved images of the last flight give two reasons:

- A frame was tried once, where it came into range (3 m, 17 deg), and never
  again. That try was too far off; the hover tried nothing.
- At the view itself 20 to 25 points agreed, and a match needed 30. A guess
  at the true pose, or none at all, did not change that: the image is of a
  plain facade. The poses from those points were 0.01 to 0.18 m off.

How right matches are by the points that agree, from pairs of that flight's
images taken near each other (374, many from the same hover):

| points | pairs | error, median | worst |
| --- | --- | --- | --- |
| 10 to 15 | 58 | 0.15 m | 1.44 m |
| 15 to 20 | 80 | 0.12 m | 0.53 m |
| 20 to 30 | 40 | 0.10 m | 0.29 m |
| 30 and more | 78 | 0.06 m | 0.38 m |

Of 1200 pairs from different places none agreed on 10.

Now a frame is tried up to 5 times, untried ones first, and 20 points are
enough (visloc-rs's `--match-inliers`). The frame a match is checked against
still needs 30: with 20, the check dropped 2 of 30 good matches, with 30
none of 20.

Both rules run over the recorded flight, on its fixed path:

| | before | now |
| --- | --- | --- |
| drone 1, revisit 3 | no match in 7 s | matched, 0.05 to 0.26 m off |
| drone 3, revisit 2 | matched at 145.6 s | at 141.6 s, 0.08 m off |
| drone 3, revisit 3 | matched at 245.4 s | the same |

A full flight with both rules (one flight, so differences prove little):

| | before | now |
| --- | --- | --- |
| drone 1, revisit 3 | left after 18 s, no match | matched after 14 s, 20 points |
| revisits left without a correction | 1 of 8 | 0 of 8 |
| meetings | 2 | 9 |
| 3D surface seen | 54.5% | 48.1% |
| all landed | 262 s | 251 s |
| joint map error, drones 1, 2, 3 | 0.39, 0.33, 0.32 m | 0.47, 0.17, 0.37 m |

- The match with 20 points was 1.18 m from drone 1's estimate and 0.25 m
  off the truth, the other drone's own error included. Two of the nine had
  fewer than 30 points; the other was 0.30 m off. Five of the nine came
  within 8 s, when drone 1 flew where drone 3 had been.
- Drone 1's larger map error is not from the matches: its odometry was
  already worse before the first of them (0.7 to 1.2 m at 80 to 130 s,
  against 0.5 to 0.9 m), its joint map error was 0.2 m from 170 to 200 s,
  where it met drone 3, and 0.5 to 0.8 m after the last match.
- Less was seen than in the three flights before (50.2 to 54.5%). Up to
  180 s it was the same (38.6% against 38.1%). The next section has why.

###### Called back from the south-west street

Six full flights fall in two groups by one thing, whether the street in the
south-west (x < 5, z < -45) was looked at:

| flights | views there | by | 3D surface seen |
| --- | --- | --- | --- |
| four | 10 to 12 | drone 3 | 50.2 to 54.5% |
| two | 1 | drone 1 | 46.4 and 48.1% |

One of the two is older than the retry and the 20 points, and in the other
drone 1 had turned to the south-west at 132 s, before the first match at
145 s. So the new rules are not the reason. What happens is this:

- At 145 s drone 3 matches a frame of drone 1's from 14 s. That fixes drone 3
  only, so drone 1 still counts as long without a meeting.
- The drone nearer the south-west goes there. If it is drone 3 it stays for
  about 45 s. If it is drone 1 it is called back to a meeting after one view,
  10 to 14 s later.
- After the meeting it does not return. A view is scored by its own new
  voxels per metre, so the score does not show that a whole street is unseen
  there. In the last flight's map, rebuilt from its depth images, the best
  view in the south-west scored 5.1 against 8.3 at 173 s and 4.8 against 6.2
  at 185 s. At 185 s drone 1 flew 70 m to the north-east instead, where drone
  3 already was, with 240 views to choose from in the south-west, 43 m away.

Now a meeting that is due waits while the next view scores at least 14, until
the routine revisit is due 150 m after the last one. The 14 comes from three
recalls of one flight: the best view scored 13.7 at a harmless one, 15.0 at
one that is not put off (150 m already flown) and 17.3 at the one that emptied
the south-west. One flight with it, next to
the two before:

| | retry, before | retry and 20 points | and meetings wait |
| --- | --- | --- | --- |
| views in the south-west | 11 | 1 | 19 |
| 3D surface seen at 200 s | 45.7% | 43.2% | 51.4% |
| 3D surface seen when explored | 54.5% | 48.1% | 55.7% |
| all landed | 262 s | 251 s | 271 s |
| meetings | 2 | 9 | 5 |
| map error, joint (drones 1, 2, 3) | 0.39, 0.33, 0.32 m | 0.47, 0.17, 0.37 m | 0.54, 0.17, 0.63 m |
| closest two drones | 5.8 m | 12.0 m | 5.5 m |

- Drone 1 stayed in the south-west from 145 s and put its meeting off from
  172 to 203 s. More was seen than in any flight before.
- The map is less accurate. The drones had no meeting between 149 and 237 s.
  The steering estimates of drones 1 and 3 were already 1.2 and 1.4 m off when
  they first waited (172 and 187 s), and 2.1 m off at 200 s. So waiting is not
  the whole reason, but it may have let the error grow. Whether a meeting at
  172 s would have matched is not known.

The same program flown a second time:

| | first | second |
| --- | --- | --- |
| views in the south-west | 19 | 1 |
| 3D surface seen at 200 s | 51.4% | 43.1% |
| 3D surface seen when explored | 55.7% | 51.2% |
| all landed | 271 s | 275 s |
| meetings | 5 | 5 |
| map error, joint (drones 1, 2, 3) | 0.54, 0.17, 0.63 m | 0.35, 0.22, 0.41 m |
| closest two drones | 5.5 m | 5.9 m |

- The loss of accuracy did not come back, although drone 1 put its meeting off
  for longer (172 to 229 s). Its steering estimate stayed 0.5 to 0.7 m off.
- Nor did the gain in what is seen. This time no drone went to the south-west
  before 238 s. The rule keeps a drone there that has gone, but sends none.
- Two flights do not show a gain over the flights before the rule (46.4 to
  54.5%), and both landed later than the last two before it (251 and 262 s).

What is left is the score, which does not count what else is unseen around a
view.

###### What is unseen around a view, and a drone in a yard

Tried on flights at the true pose. They are faster now: depth is cast
through the 25 cm collision grid instead of rendered (95% of the rays end
within 0.6 m of the rendered depth) and texture is taken per voxel from the
images of three full flights. Four at once take 5 minutes, where three took
25. There are no meetings and no drift in them. This is not in the example.

First, how to measure what is unseen around a place, against the truth:

| measure, in squares of 40 to 60 m | correlation with the unseen surface |
| --- | --- |
| frontier voxels | -0.5 to -0.6 |
| columns with nothing occupied yet | 0.76 to 0.82 |

An unseen column holds about three surface voxels, all through the flight.
Then a score with the columns within 15, 25 or 35 m added, over the time
to look at them too. None of eight settings saw more than the score as it
is, over four sets of pads (0.0 to -3.6 points at the end), so it is not in
the example.

The reason for much of what is not seen was elsewhere. In the last six full
flights drone 2 stopped exploring after 94 to 134 s, the others after 241 s
or more. Its pad was in a yard with walls on all sides up to the top of the
map: no way out keeps the planner's 3 m from them. The pads were the clear
spots nearest the centre, and nothing asked for a way out. Now a drone over
its pad must be in the largest connected part of the flying space.

Eight flights at the true pose from different pads, before and after (the
first and the fifth have the same pads):

| | before | after |
| --- | --- | --- |
| 3D surface seen at 200 s, mean | 33.3% | 48.5% |
| 3D surface seen when explored, mean | 40.7% | 58.7% |
| the same, from the default pads (two flights) | 51.7, 53.4% | 57.2, 57.2% |
| 45% seen, from the default pads | 213 s | 166 s |
| drones that stopped before 150 s | 12 of 24 | 0 of 24 |
| collisions | 0 | 0 |

The mean gain is larger than from the default pads because other starts had
two drones in yards. The score with the columns, flown again from the new
pads in two settings, gave 58.7 and 56.5%: still no gain.

One full flight with visloc-rs from the new pads, against the six before it
from the old ones (the last two of the six also had the meetings that wait):

| | six flights before | new pads |
| --- | --- | --- |
| 3D surface seen at 200 s | 43.1 to 51.4% | 59.6% |
| 3D surface seen when explored | 48.1 to 55.7% | 68.6% |
| 45% seen | 182 to 214 s | 138 s |
| drone 2 landed or stopped | 107 to 147 s | 254 s |
| last drone landed | 251 to 275 s | 271 s |
| joint map error, mean of the drones | 0.24 to 0.45 m | 0.33 m |
| closest two drones came | 5.5 to 12.0 m | 5.3 m |
| collisions | 0 | 0 |

All three drones explored to the end and landed flat, with six meetings. The
coverage is outside the range of the earlier flights; the map error is inside
it, so the flight shows more seen in the same time, not a better map. Steered
on, before the joint solve, drone 3 was 0.81 m off on average, and the closest
approach is the smallest of the seven. It is one flight, and flights do not
repeat exactly.

#### Why the third drone was 0.8 m off on average

Of the seven full flights, the last (from the new pads) had the largest error
of one drone's estimate on the way: 0.76 m on average for drone 3. From the
poses it steered on (`slam/trajectory_causal.tum`):

- Its first match, at 127 s, took the error from 1.45 to 0.12 m. Matches do
  correct a drone in flight.
- **Before that match** it had drifted for 127 s without one. The worst
  stretch was 78 to 81 s, 0.25 m over 8 m, facing a dark, plain facade.
- **After it**, the error grew back to about 1 m by 200 s, with no further
  correction until 254 s. The heading had drifted by 0.8 degrees, which
  accounts for most of the growth.
- The match at 254 s was 0.96 m off the truth: it was to a frame of drone 2,
  itself about 0.9 m off. Drone 2 got no correction from another drone in the
  whole flight.

Two faults in the example keep drones from getting corrections:

1. A match places the other drone too only if this one has drifted less.
   `meet` counts a meeting for both all the same, so the other one's revisit
   ends as done, up to 21 m short of its view, with nothing corrected. That
   was 14 of the 55 revisits of the seven flights, at least one in each (six
   of them went to the drone's own view and could have closed a loop at the
   same moment). Drone 1 then went on to errors of about 1 m in the second and
   third of them.
2. A view where a revisit failed is offered again. Drone 2 left the same view
   with nothing to track there at 129 and at 246 s, and flew 40 s to it the
   second time.

Both are fixed: only a meeting that corrects a drone ends its revisit, and the
views within 3 m and 0.6 rad of one where its revisit found nothing are not
offered to it again.

One full flight with the fixes, from the same pads (one each, so differences
prove little):

| | before the fixes | with the fixes |
| --- | --- | --- |
| error steered on, mean of drones 1, 2, 3 | 0.38, 0.55, 0.76 m | 0.49, 0.38, 0.55 m |
| joint map error, mean of the drones | 0.33 m | 0.35 m |
| 45% seen | 138 s | 162 s |
| 3D surface seen at 200 s | 59.6% | 57.3% |
| 3D surface seen when explored | 68.6% | 64.9% |
| last drone landed | 271 s | 266 s |
| closest two drones came | 5.3 m | 5.1 m |
| collisions | 0 | 0 |

- All seven revisits that ended as met had corrected the drone itself. At 134 s
  drones 1 and 3 matched frames of drone 2, which was on a revisit and got
  nothing from it. The old rule would have ended that revisit; it went on, and
  1.2 s later drone 2's error went from 0.43 to 0.06 m.
- Drone 2 found nothing to track at one view at 131 s and was sent to one
  1.3 m away that faced some 40 degrees elsewhere, which matched after 4 s. No
  view where a revisit failed was flown to again.
- The mean over the three drones went from 0.56 to 0.47 m, but drone 1 got
  worse. Its last two revisits, from 214 to 255 s, reached their views and
  matched nothing, and it was about 1.1 m off when it went to land. The
  next section has why.
- The map after the joint solve is no better, and less was seen. Drone 1
  looked at 7 views after 130 s, against 20 in the flight before.

#### At the right place, and too few points

Drone 1's last two revisits of that flight hovered at their views for 7 s and
matched nothing in ten tries. To see why, the camera images were rendered
again at the recorded true poses and matched with visloc-rs offline.

- **It was in the right place.** At the first view it was 0.2 to 0.4 m from
  where drone 3 had taken the picture, at the second 1.2 m, facing within 2
  and 7 degrees.
- **The drift was not the cause.** A guess at the true pose matched no better
  than the one from the estimates.
- **The pictures show mostly dark paving.** Typically 8 to 19 points agreed,
  where a match needs 20. Those poses were mostly 0.05 to 0.25 m off, so the
  matches were right but too thin.

Two limits throw most points away. The corner detector keeps only corners
above 1% of the strongest in the image, and a roof edge against the sky is
much stronger than the paving. And points of the other drone's picture more
than 40 m away are not used, though its depth reaches 65 m.

Share of the hover frames (two a second) with 20 points or more, and of all
151 pairs near each other in the images rendered:

| corners kept above | points up to | first view | second view | all near pairs | worst error at 20 to 30 points |
| --- | --- | --- | --- | --- | --- |
| 1% (now) | 40 m (now) | 1 of 16 | 0 of 14 | 18% | 0.48 m |
| 1% | 64 m | 9 of 16 | 0 of 14 | 32% | 0.30 m |
| 0.3% | 40 m | 16 of 16 | 6 of 14 | 46% | 1.06 m |
| 0.3% | 64 m | 16 of 16 | 12 of 14 | 62% | 0.44 m |
| 0.1% | 64 m | 16 of 16 | 13 of 14 | 72% | 0.46 m |

Of 955 pairs of images of different places, none agreed on more than 7
points in any row. So 0.3% with 64 m finds both matches without letting wrong
ones in. These images are of one flight.

So visloc-rs got an option for the corner limit (`--match-quality`), and
`--meet` now asks for 0.3% and 64 m. One full flight with it, against the two
before:

| | before the revisit fixes | with them | and 0.3%, 64 m |
| --- | --- | --- | --- |
| meetings | 6 | 7 | 11 |
| revisits to a view, ended without a match | 0 | 2 | 0 |
| matches checked against a second frame | 1 of 6 | 0 of 7 | 9 of 11 |
| worst match, against the truth | 0.96 m | 0.47 m | 0.47 m |
| error steered on, mean of the three | 0.56 m | 0.47 m | 0.36 m |
| joint map error, mean of the three | 0.33 m | 0.35 m | 0.26 m |
| 45% seen at | 138 s | 162 s | 138 s |
| seen at 200 s | 59.6% | 57.3% | 60.7% |
| seen when explored | 68.6% | 64.9% | 67.9% |
| last one landed at | 271 s | 266 s | 267 s |

Revisits that were left because nothing could be tracked there are not
counted as ended without a match: two, one and one.

The second frame matters: a match is compared with one to the frame next to
it, and before there was almost never a second match to compare with.

It is one flight, and flights differ, so the errors and the share seen are not
proof by themselves; the matches and their checks are what the change acts
on. The drones came no closer than 4.7 m, with no collision.

One thing stood out that this does not touch. At 121 s a correction moved
drone 1's estimate from 0.6 to 1.5 m off, nearly all of it in height, with no
meeting at the time. The next meeting put it right 10 s later. The next
section looks into why.

#### A drone's own loops can make it worse

The same flight was flown again with every loop, meeting and solved pose of
the pose graph logged, and each of the 70 loops compared with the truth. The
jump at 121 s did not come back, but one like it did: at 238 s drone 1 went
from 0.3 to 0.75 m off, back to 0.3 and to 0.6 m within half a second, with no
meeting.

- **The places were right, the measured poses were not.** No loop joined two
  different places. The median loop was 0.28 m off, the worst tenth more than
  2 m. The loops at 238 s were 0.9 to 1.7 m off.
- **A small turn becomes a large shift.** Over all loops the position error
  follows the rotation error (correlation 0.97 on log scales), at 0.9 m per
  degree: what is matched is about 50 m away, so a pose fitted to it can turn
  by a degree and shift by a metre and still fit. The graph gives every loop
  the same 0.2 m and 1 degree.
- **Agreement does not show it.** Four of the five loops of one frame at
  238 s were 1.3 to 1.7 m off in the same direction.
- **The solver stops early.** Its conjugate gradients end before they have
  converged on graphs of 500 keyframes and more, up to 0.8 m from the
  solution for some keyframes. Redone offline with the same stopping rule the
  logged poses come out to 2 micrometres; with a tighter one they match a
  direct solve. The first step at 238 s, 0.30 to 0.74 m, is this alone: solved
  fully it is 0.31 m.

The jump of the flight before is probably the first of these: that flight's
log is gone, but this time too seven of the ten loops back to the take-off at
116 to 121 s were 1.2 to 2.0 m off in height. The graph dropped those seven.

The logged loops and meetings solved again in other ways, with the error of
the pose steered on (the flight itself does not change, so what the drones
would have done differently is not in it):

| | mean of the three | worst, drone 1 | solves that made it over 0.1 m worse |
| --- | --- | --- | --- |
| as flown | 0.454 m | 1.31 m | 2 |
| solved fully | 0.453 m | 1.31 m | 1 |
| solved fully, loops at twice the noise, same gate | 0.438 m | 1.27 m | 0 |
| solved fully, loops at four times the noise, same gate | 0.425 m | 1.26 m | 0 |
| solved fully, no loops of its own | 0.422 m | 1.48 m | 0 |

So the jumps can go, but the mean hardly moves: most of the error is drift
before the first meeting, which came at 114 to 130 s. Drone 3 was 2.0 m off
by then.

The flight had 17 meetings, the worst match 0.45 m off, no revisit that
ended without a match except one left because nothing could be tracked, and
no collision (5.6 m at the closest). The joint map error was 0.23, 0.25 and
0.37 m. It saw less than the flight before: 51.9% at 200 s and 54.2% when
explored, against 60.7% and 67.9%, in the same scene with the same pads. Why
is not known.

**Flown with the fix** (solved fully, loops at twice the noise):

- The server's 49 solves match a direct solve of the same graph to
  2 micrometres.
- None of the 35 corrections without a meeting made the pose steered on worse
  by more than 0.02 m. One of the 14 with a meeting did, by 0.19 m: drone 3 at
  145.5 s, when it met drone 1.
- The mean error steered on was 0.33, 0.43 and 0.38 m, the worst 1.06 m
  (before: 0.36, 0.35 and 0.65 m, worst 2.05 m). Two flights differ by more
  than the fix, so this is not its gain. Replayed on this flight's log the old
  solver gives 0.398 m, solving fully 0.418 m, and the fix 0.380 m, so the
  mean hardly moves here either. The old solver makes one solve 0.15 m worse,
  at 174 s; solving fully is enough to avoid it, so this flight does not show
  that the doubled noise is needed.
- Joint map error 0.21, 0.47 and 0.23 m (before: 0.23, 0.25 and 0.37 m), so
  drone 2's map was worse. Why is not known.
- 56.5% seen at 200 s and 63.3% when explored at 250 s. 11 meetings, one match
  0.95 m off its neighbour frame dropped by the check, no collision, 6.8 m at
  the closest.
- The first meetings came at 117.5 to 135.1 s, with the drones 0.6 to 1.0 m
  off by then.

**Meeting sooner did not pay** (2026-12-25). Other rules for when to meet
were tried in simulated flights: the same planner, map and city, with VIO
drift recorded in real flights and simulated matches in place of visloc-rs.
The means of three drones over the same eight start conditions, as the
difference from the present rule (with its standard error):

| rule | seen when explored | seen at 200 s | first meeting | error steered on |
| --- | --- | --- | --- | --- |
| present rule | 55.9% | 50.8% | 150 s | 0.57 m |
| first revisit after 110 m, not 150 m | -1.5 (0.5) | -2.3 (0.9) | -6 s (4) | -0.06 m (0.07) |
| home by the views on the way that score at least 20 | -6.7 (0.8) | -7.4 (0.9) | -40 s (12) | -0.07 m (0.05) |
| the same, at least 14 | +3.5 (1.7) | -1.3 (1.2) | -13 s (12) | -0.06 m (0.04) |
| the same, at least 10 | +5.3 (1.3) | +1.9 (1.3) | +25 s (10) | +0.03 m (0.06) |

The rule at 14 looked best, being the only one with more seen and an earlier
meeting, so it was flown again under eight new conditions. The gain was gone:
-1.7 points (2.3) seen, -1 s (8) to the first meeting, +0.01 m (0.08). It was
the best of several by chance, and the present rule stays. The rule at 10 was
not flown again: it meets later. These flights leave out what a real one adds
(the joint map error above all), and none of these rules was flown for real.

**Where the drift before the first meeting came from** (2026-12-25). The
recorded images and IMU agree with the true poses, and the gyroscope alone,
integrated, is only 0.03 degrees off after 240 s. The VIO threw that away:

- Example 165 gave the noise of one IMU sample where visloc-rs reads a density,
  so the IMU passed for 14 times worse than it is.
- Told the truth, the solver stopped far from the solution (6.25 m). It needs
  a lighter damping and double precision.
- The first pose was levelled with one accelerometer sample, 0.3 degrees off.

With these three fixed, replaying the first 130 s of the last flight gave
0.21 m instead of 0.31 m. A new flight with them was a mixed result:

| | before | with the three fixes |
| --- | --- | --- |
| error steered on, drones 1, 2, 3 | 0.33, 0.43, 0.38 m | 0.21, 0.20, 0.50 m |
| joint map error | 0.21, 0.47, 0.23 m | 0.21, 0.13, 0.32 m |
| off just before the first meeting | 0.6 to 1.0 m | 0.4 to 0.6 m |
| seen at 200 s | 56.5% | 56.2% |
| seen when explored | 63.3% at 250 s | 62.0% at 246 s |

No collision, 6.1 m at the closest, 10 meetings. Drone 3 got worse although
its VIO alone was only 0.21 m off. In its first half second the VIO was up to
0.5 m and 13 degrees off: the first window's velocity is free, and the plain
ground close to the camera misled it. It came back, but at 14.6 s a loop to a
keyframe from that moment turned the whole trajectory by 0.66 degrees.

So the server now holds the VIO still until the IMU moves, the biases start at
their mean at rest and are held to its precision, and the bias walks told are
smaller. Replaying this flight, 250 s with each drone's own loops and without
meetings, mean error:

| drone | as flown | with the start fixed |
| --- | --- | --- |
| 1 | 0.49 m | 0.40 m |
| 2 | 0.30 m | 0.23 m |
| 3 | 0.54 m | 0.22 m |

Drone 1 alone is 0.23 m off, so its own loops made it worse. Of its 27 loops
one did it, at 122 s: 0.37 degrees off in heading and 0.42 m in position, and
kept, for the pose graph takes the VIO's heading to drift by 0.2 degrees per
keyframe. After 115 s the VIO was off by 0.12 degrees. Most of the drones'
own loops are off by more than the VIO they correct.

A loop's roll and pitch show it. Gravity holds the VIO's within 0.05 degrees,
so the difference is the loop's error. The server now leaves out loops more
than 0.2 degrees off (`--loop-tilt`). Mean error replayed on three recorded
flights:

| flight | all loops | tilt within 0.2 degrees | no own loops |
| --- | --- | --- | --- |
| this one, start fixed, no meetings | 0.28 m | 0.23 m | 0.25 m |
| the one before | 0.38 m | 0.33 m | 0.33 m |
| the one before that | 0.44 m | 0.42 m | 0.42 m |

The limit was chosen on the first two; the third was replayed after. 0.1
degrees does the same, 0.3 lets drone 1's bad loop back in. Trusting the VIO's
heading more in the graph instead (0.02 degrees per keyframe) helped less and
weakened the meetings. What is left of the loops' gain is small: the meetings
do the correcting.

A full flight with the fixed start and this limit (one flight each, so
differences prove little):

| drones 1, 2, 3 | two flights before | the flight before | this flight |
| --- | --- | --- | --- |
| error steered on | 0.33, 0.43, 0.38 m | 0.21, 0.20, 0.50 m | 0.23, 0.31, 0.14 m |
| its mean | 0.38 m | 0.30 m | 0.23 m |
| joint map error | 0.21, 0.47, 0.23 m | 0.21, 0.13, 0.32 m | 0.24, 0.36, 0.11 m |
| its mean | 0.30 m | 0.22 m | 0.24 m |
| seen when explored | 63.3% at 250 s | 62.0% at 246 s | 65.2% at 253 s |

No collision, 8.9 m at the closest, 9 meetings. In the first second the VIO is
now at most 0.016 m off (0.51 m before). Replayed without meetings, this
flight's mean error is 0.39 m with the tilt limit, 0.42 m without it and 0.41 m
with the VIO alone; drone 1 gains (0.47 to 0.37 m), drone 3 loses a little
(0.42 to 0.44 m).

Two things are left:

- Drone 2 never matched another drone's frame itself. All its corrections came
  from drones 1 and 3 matching frames it had kept long before. Such a match
  places the old frame, not where the drone is now, and loosely: the one at
  155.7 s put drone 2's frame from 94 s at 0.50 m, where drone 2 had been 0.12 m
  off. It still ended drone 2's revisit, 0.3 s after it began, and reset its
  distance since a meeting. Drone 2 then drifted to 0.6 m. Now such a match
  ends the revisit only if the drone has flown less than 37.5 m since the
  frame (what it is taken to drift in that is a match's own 0.15 m), and the
  distance since a meeting counts from the frame. Flown below.
- The VIO alone still turns by up to 1 degree in 240 s (drone 3), and is 0.9 to
  1.4 m off by 200 s on two of the drones. The simulated gyro is far better
  than that, so it comes from the images. The cause is not known.

The next flight changed only when a revisit ends:

| | the flight above | revisits not ended by old frames |
| --- | --- | --- |
| error steered on, drones 1, 2, 3 | 0.23, 0.31, 0.14 m | 0.25, 0.15, 0.18 m |
| its mean | 0.23 m | 0.20 m |
| joint map error, drones 1, 2, 3 | 0.24, 0.36, 0.11 m | 0.41, 0.22, 0.17 m |
| its mean | 0.24 m | 0.27 m |
| 45% seen | 133 s | 126 s |
| seen at 200 s | 60% | 55% |
| seen when explored | 65.2% at 253 s | 65.0% at 272 s |
| last drone landed | 267 s | 280 s |

No collision, 6.1 m at the closest, 12 meetings. All nine revisits ended with a
match of the drone's own. At 169.7 s drone 3 matched a frame drone 2 had kept
155 s before; drone 2 stayed on its revisit and matched one itself 0.8 s later.
Its error stayed at 0.1 to 0.3 m for the whole flight. That costs some 20 s.

The joint solve made the map worse here than the poses the drones steered on
(0.41 against 0.27 m for drone 1, 0.22 against 0.16 m for drone 2). Three
causes, all in `tools/aerial_joint_graph.py`:

- **It stopped before the bottom.** An error that grows over a whole flight
  costs almost nothing. The solver quit within 0.01 of the least cost, and the
  map was still up to 0.2 m off what that gives. Gauss-Newton with exact
  derivatives gets there, in 1 s instead of 20 to 44 s.
- **Gravity was not in it.** The mapper's adjustment has no gravity and leans
  over a flight. Every keyframe is now held to the VIO's roll and pitch
  (0.1 degrees; 0.03 to 0.5 give the same).
- **The mapper's steps were taken for too good in position and too poor in
  heading.** Against the truth 50 steps are 0.05 to 0.11 m and 0.02 to 0.15
  degrees off. Now 0.04 m and 0.1 degrees a step, from 0.02 and 0.2. Values
  from 0.03 to 0.08 m and 0.1 to 0.4 degrees are within 0.01 m of each other on
  average, so this is not finely tuned, but it was chosen on these flights.

The five last flights solved again, mean error of points 8 to 30 m from the
camera (m; the first four have no depth images left):

| flight | steered on | solved as before | to the bottom | with gravity | and the steps' noise |
| --- | --- | --- | --- | --- | --- |
| 1 | 0.49 | 0.28 | 0.27 | 0.23 | 0.23 |
| 2 | 0.43 | 0.31 | 0.28 | 0.27 | 0.25 |
| 3 | 0.34 | 0.22 | 0.20 | 0.18 | 0.18 |
| 4 | 0.24 | 0.23 | 0.14 | 0.13 | 0.15 |
| 5 | 0.20 | 0.26 | 0.25 | 0.21 | 0.14 |
| mean | 0.34 | 0.26 | 0.23 | 0.20 | 0.19 |

With the depth images of the last flight the map error is 0.21, 0.12 and
0.10 m, against 0.41, 0.22 and 0.17 m. The VIO's steps in place of the
mapper's, or both together, were no better over the five flights. Two false
meetings of 1 to 8 m planted in flights 2, 4 and 5 (24 draws each) changed the
error by at most 0.002 m.

**Why the VIO's heading turns.** Adding up the gyro alone, with its true bias
of zero, turns by at most 0.14 degrees in 240 s on the last two flights; the VIO
turned by up to 1.03. So the VIO makes the heading worse than its gyro. It has the
bias wrong: the mean of 0.5 s at rest is good to 3e-5 rad/s, which is 0.4
degrees in 240 s, and the weight that goes with it lets the images pull the bias
about by as much again. Drone 3's mean at rest was right in heading, and its
VIO still turned the most.

The last flight's images and IMU replayed, VIO alone, 250 s (the longer rests
are made up from the same noise, one draw per drone):

| gyro bias | heading off at 240 s, drones 1, 2, 3 | mean position error |
| --- | --- | --- |
| as flown: 0.5 s at rest | -0.48, -0.20, 0.05 deg (most: 0.48) | 0.47 m |
| 0.5 s, held there | 0.46, -0.86, 0.02 deg | 0.38 m |
| 5 s at rest, weighted to match | -0.38, 0.04, -0.11 deg | 0.41 m |
| 10 s at rest, held | -0.10, -0.17, 0.09 deg | 0.38 m |
| the true bias, held | 0.03, -0.03, 0.05 deg | 0.35 m |

10 s on the pads costs no flying. A bias that wanders as a real IMU's does would
need it looser. What is left with a perfect heading, 0.35 m, is no bias of
scale (within 0.11%): about 2.5 cm a second at random, some 40% of it (squared)
from the worst 5% of the seconds. The example now rests 10.1 s, and
visloc-rs's `accurate_imu` configuration averages 10 s and holds the bias to
it.

Flown once, against the flight before it (times count from the end of the rest,
less the 0.6 s earlier flights rested):

| | 0.5 s at rest | 10 s at rest, held |
| --- | --- | --- |
| VIO heading off, most at any 75 m mark, drones 1, 2, 3 | 0.59, 0.36, 0.29 deg | 0.18, 0.10, 0.36 deg |
| VIO alone, mean position error | 0.50 m | 0.28 m |
| steered on | 0.20 m | 0.18 m |
| joint map | 0.14 m | 0.10 m (0.11, 0.09, 0.09) |
| seen when explored | 65.0% at 272 s | 60.0% at 254 s |
| 45% seen at | 125 s | 154 s |

No collisions; the drones came no closer than 5.9 m; the last landed at 271 s.
Drone 3's heading still turned 0.36 degrees. Its gyro's mean over the rest was
off by 1e-5 rad/s, which is 0.14 degrees in 240 s; the rest is not explained.

Less was seen, though the revisits took as long in all (240 s against 242 s,
the three drones added up). The three first ones began together at 83 to 86 s
and all led back to the pads, 43 to 53 s each; the flight before, one of them
was 22 s. 78 views were flown to by 200 s, against 96. An earlier flight
with the same first revisits (50, 43, 45 s) saw 45% at 148 s, so this is the
revisits' luck and not the rest.

Leaving meetings out of the joint solve afterwards (error over the time flown,
not the measure above) says which are worth their flying:

| meetings kept | flight before | this flight |
| --- | --- | --- |
| all | 0.16 m | 0.15 m |
| none before 130 s (no first revisit) | 0.19 m | 0.15 m |
| none before 180 s | 0.23 m | 0.19 m |
| none after 135 s | 0.24 m | 0.22 m |
| none | 0.53 m | 0.30 m |

With the heading held, the map did not need the first revisit, which cost 141 s
of the three drones' flying. That does not show how the drones would steer
without it.

Flown with 300 m between revisits instead of 150 (`--revisit-after 300`, going
no farther back than before, one flight each):

| | 150 m | 300 m |
| --- | --- | --- |
| 45% / 60% seen at | 154 s / 254 s | 115 s / 156 s |
| seen when explored | 60.0% at 254 s | 73.9% at 244 s |
| revisits | 9, 240 s of flying | 3, 169 s |
| VIO alone | 0.28 m | 0.36 m |
| steered on | 0.18 m | 0.35 m (0.46, 0.21, 0.38) |
| joint map | 0.10 m | 0.27 m (0.36, 0.13, 0.32) |

No collisions; 12.7 m apart at the closest; the last landed at 255 s. No earlier
flight saw more than 65.2%. But one meeting a drone, 209 to 238 s in, comes too
late: drones 1 and 3 are 0.6 m off around the middle of the flight even after the
joint solve, which a fix at the end does not reach. Their headings turned by no
more than 0.12 degrees, so this is the VIO's position wandering.

Then with 200 m, one flight again:

| | 150 m | 200 m | 300 m |
| --- | --- | --- | --- |
| 45% / 60% seen at | 154 s / 254 s | 107 s / 198 s | 115 s / 156 s |
| seen when explored | 60.0% at 254 s | 68.1% at 251 s | 73.9% at 244 s |
| revisits | 9, 240 s | 6, 221 s | 3, 169 s |
| VIO alone | 0.28 m | 0.38 m | 0.36 m |
| steered on | 0.18 m | 0.23 m (0.21, 0.16, 0.33) | 0.35 m |
| joint map | 0.10 m | 0.15 m (0.14, 0.09, 0.21) | 0.27 m |

No collisions; 5.7 m apart at the closest. The VIO alone was as far off as with
300 m, and the joint map came out at about half the error. Against the flight
with 150 m and 0.5 s at rest (65.0%, 0.14 m) it saw a little more, no better
mapped. Drone 3 is the worst; its first revisit failed. The view was within
105 m in a straight line, but the way there around the buildings was longer
than the 60 s a revisit may take covers (180 m at 3 m/s). It met another drone
10 s later, 70 s after it had set out.

So the drones now choose by the way there: the oldest view within 105 m of
flying, else the one with the shortest way. 200 m is the default. Flown once:

| | straight line | way there |
| --- | --- | --- |
| 60% seen at | 198 s | 196 s |
| seen when explored | 68.1% at 251 s | 70.2% at 248 s |
| revisits | 6, 221 s, 1 failed | 6, 210 s, none failed |
| VIO alone | 0.38 m | 0.33 m |
| steered on | 0.23 m | 0.24 m (0.31, 0.12, 0.28) |
| joint map | 0.15 m | 0.18 m (0.18, 0.13, 0.23) |

No collisions; 6.2 m apart at the closest; the last landed at 255 s. Two of the
first three revisits still had 154 and 165 m to go, with nothing nearer, and
the first meetings came at 157 and 176 s. Drone 3 went back to a view of its
own, which left it 0.26 m off. The joint map is worst, 0.3 to 0.5 m, from 60 to
150 s, between the pads and that first fix.

Against 150 m between revisits and 0.5 s at rest (65.0%, 0.14 m), the two
flights with 200 m saw 3 to 5 points more, with a map as good or 0.04 m worse:
more is seen in the time, and the map is not better. What sets both is the VIO's
position, which on the same first 150 m is off by 0.36 to 0.39 m for drone 3 on
all five flights.

The gains rest on the simulated IMU, which has no bias and only white noise.

**Where the VIO's position wanders** (2026-12-27). Not from one place: on all
five flights drone 3 was equally far off after 150 m because the paths and the
simulated noise are the same for the first 65 s, not because of what is there.
Replays of the last flight, VIO alone:

- Tracked points are off by 0.2 px (median) from the true poses, with no common
  direction, no lag along the image motion, and independent between points.
- Solving the first 65 s's tracks and IMU all at once, up to each time and with
  the true attitudes, is 0.12 and 0.05 m off (drones 1 and 3, mean over six
  times) where the VIO is 0.16 and 0.09. Without the IMU's accelerations, but
  with later frames too, it is no better than the VIO.
- More points, a detection grid of 20 to 55 px (50 now), three drones for
  250 s:

  | grid | mean error | drift in 5 s, places with points | time for three |
  | --- | --- | --- | --- |
  | 55 px | 0.34 m | 7.3 cm | 284 s |
  | 50 px | 0.32 m | 6.9 cm | 338 s |
  | 45 px | 0.27 m | 6.0 cm | 398 s |
  | 30 px | 0.36 m | 6.0 cm | 604 s |
  | 25 px | 0.35 m | 5.4 cm | 732 s |
  | 22 px | 0.30 m | 5.0 cm | 852 s |
  | 20 px | 0.23 m | 5.2 cm | 937 s |

  The drift falls steadily, by a quarter. The mean error does not follow it: on
  one flight it is mostly chance. The grid stays at 50.
- The tenth of the seconds with the fewest points (over a plain dark roof, for
  one) drift about twice as fast. Taking their drift out leaves the mean error
  at 0.28 m from 0.31 over the seven grids, and no lower at 50 px, so flying
  around such places is not worth much by itself.

**What the VIO loses** (2026-12-27). Not the IMU: integrated the VIO's way it
agrees with the true path to its noise (1.1 mm/s over 1 s), and the VIO's speed
changes from frame to frame about as much as that noise. With tilt, heading and
biases unknown too, the solve of everything at once is still at 0.12 and 0.04 m
where the VIO is at 0.16 and 0.09 (drones 1 and 3). Found:

- Points that are a little off count too much. The Huber limit is 1 px, tracks
  are good to 0.2 px, and removing outliers was off (`vio_outlier_threshold`
  does nothing without `vio_filter_outliers`). This is most of it.
- The biases measured at rest are doubled at the first solve: the first
  frame's prior takes the starting value off twice. The gyro's then stays wrong.
- The tilt and the zero speed known from the rest are not in that prior. The
  first frames after the start tilted by up to 3.5 degrees; with both in, 0.02.
- Leaving out the frames between keyframes and ending a point with its first
  keyframe, as the VIO does, costs the full solve 0.01 m. Left as it is.

Replays of the same flight, VIO alone, three drones for 250 s:

| | mean error | drift in 5 s | drift in 20 s |
| --- | --- | --- | --- |
| as flown | 0.32 m | 7.6 cm | 16.3 cm |
| prior put right, accelerometer bias held harder | 0.31 m | 6.9 cm | 14.8 cm |
| and Huber limit 0.3 px | 0.19 m | 4.6 cm | 9.9 cm |
| and Huber limit 0.15 px | 0.17 m | 3.9 cm | 9.0 cm |
| and points over 1.5 px removed | 0.15 m | 3.7 cm | 8.4 cm |

It takes no longer. In the first 65 s the drift falls at each step from 1 to
0.5, 0.3 and 0.15 px. The limits were chosen on this one flight and on drawn
images; real cameras track worse and may need wider ones.

**Flown with it** (2026-12-27; visloc-rs has it on a branch). One flight each,
200 m between revisits, three-drone means:

| | before | with it |
| --- | --- | --- |
| VIO alone | 0.33 m | 0.20 m |
| map, by the estimate steered on | 0.24 m | 0.17 m |
| map, by the joint solve | 0.18 m | 0.14 m |
| time in revisits | 210 s | 151 s |
| seen after 200 s | 61.2% | 57.6% |
| seen when explored | 70.2% at 248 s | 64.9% at 258 s |

No collisions. The error fell on all three measures; less was seen, and one
flight cannot say whether that is chance. The paths differ from the start.

The joint solve lagged: from 80 to 105 s drone 1's mapper slipped 0.3 m and the
solve followed it, to 0.6 m where the VIO was at 0.2. The 4 DoF pose graph of
the flight itself, its last answer applied to the whole path, did better over
the six stored flights: 0.143 m against 0.161.

**What the joint solve trusts** (2026-12-27). Headings, far too little.
Measured against the truth over six flights, three drones each:

| | assumed | measured |
| --- | --- | --- |
| a meeting's heading (56 meetings) | 1.5 deg | 0.08 deg rms |
| a meeting's position | 0.15 m | 0.07 m rms |
| the mapper's change of heading in 20 s | 1 deg | 0.01 to 0.04 deg |

With 0.1 degrees and 0.07 m for a meeting and 0.01 degrees a keyframe step
(tighter gains nothing), the mean path error falls in every flight:

| | i6 | i7 | i8 | i9 | j1 | k1 | mean |
| --- | --- | --- | --- | --- | --- | --- | --- |
| before | 0.135 | 0.104 | 0.264 | 0.141 | 0.184 | 0.140 | 0.161 m |
| now | 0.108 | 0.101 | 0.188 | 0.128 | 0.161 | 0.103 | 0.132 m |

The map of the last flight (k1) goes from 0.14 to 0.10 m. One meeting spoilt on
purpose (1 m and 3 degrees, or 0.4 m and 1 degree) raises the mean of five
flights from 0.120 to at most 0.134; with the old weights it went from 0.141 to
as much as 0.193. The VIO's change of heading as an extra term is not needed:
the mapper's is as good. The weights are for drawn images and an ideal camera
model; `--odo-deg`, `--meet-sigma` and `--meet-deg` loosen them.

Each drone's own loops, which the joint solve does not have, are not worth
adding. Taken from replays of two flights they change the mean path error from
0.161 to 0.162 m (j1) and from 0.103 to 0.100 (k1). Nearly all of them join the
first seconds after take-off, where the VIO is off by 0.02 to 0.05 m and the
loop by 0.1 or more. One set does better than the VIO (j1's drone 3, 92 s
apart: 0.04 m against 0.38), but it ties two moments that are both off by
0.3 m, so it brings neither nearer the truth. Only the meetings do that:
without them the error is 0.33 and 0.24 m.

**Less seen in the last flight: within chance** (2026-12-27). Three full flights
with the same score and 200 m between revisits (other details changed) saw
68.1, 70.2 and 64.9%. Flights without pictures (views
cast from the true pose, the VIO's drift and the meetings drawn from what the
flights recorded) spread as much, with a standard deviation of 2.5 points.

**Views by the surface they should find: tried, not kept.** What a view
promises now, the unknown voxels next to free ones that its rays hit first,
says little about the new surface it then finds: empty air counts as much as a
wall. The trial let a ray go on through unknown voxels and counted each by how
often the known ones at its height hold surface, until the ray had most likely
met something.

- The first simulated flights, 16 seeds each, gave +8.0 points at 150 s and
  +3.6 at the end. The seeds changed only the VIO's drift, and all flights took
  nearly the same way for the first 100 s (two were the same throughout), so
  they were far from 16 independent ones and the standard errors meant little.
- One full flight with it, against the three before (times since take-off):

  | | frontier (3 flights) | surface (1 flight) |
  | --- | --- | --- |
  | seen at 100 s | 42.2 to 42.7% | 33.1% |
  | seen at 150 s | 51.5 to 53.1% | 40.9% |
  | seen when explored | 64.9 to 70.2% | 61.8% |
  | 45% seen after | 107 to 108 s | 166 s |
  | map error, joint, last flight before and this one | 0.10 m | 0.12 m |

- Simulated again with each view's worth varied by 15% at random, so that the
  flights part from the first view on, 16 pairs: -0.5 +- 1.3 points at 150 s,
  +3.1 +- 1.2 at 200 s, +3.7 +- 1.3 when explored (11 of 16 won), no change in
  the error.

The expected surface does agree better with what a view finds (correlation
0.56 against 0.44 over the full flight's 71 views), but the views lie farther
apart (17 m against 7), and the early lead was one lucky way.

**The simulated flights saw too little** (2026-12-28). Led along the true paths
of full flights, their camera saw 3 to 4 points less than the real one, and
more so on the frontier score's paths. It cast rays at the 0.25 m collision
grid, whose cells stop a slanting ray early, at every 8th pixel, and mapped one
frame in four. Cast at the triangles, at every 4th pixel and with every frame,
it follows a full flight's share seen within 0.1 points all the way (one
flight; with one frame in four 1 point too little, three flights). Depth
agrees with the drawn images; which surfaces have texture only roughly
(textured rays correlate 0.75 to 0.9).

With that (every second frame, a view's worth varied by 5%), 12 pairs, times
since take-off:

| | 3 full flights, frontier | simulated, frontier | simulated, surface |
| --- | --- | --- | --- |
| seen at 100 s | 42.4% | 41.0% | 41.7% |
| seen at 150 s | 52.2% | 50.7% | 46.7% |
| seen at 200 s | 59.7% | 59.9% | 57.3% |
| seen when explored | 67.7% | 67.8%, sd 3.7 | 67.7%, sd 5.9 |

The simulated flights now match the full ones, and the late gain is gone:
-0.1 +- 2.1 points when explored, -4.0 +- 1.9 at 150 s, and flights spread
more. The full flight with the surface score (61.8%) is one of the poorer
draws. The frontier score stays.

**Where the drones fly back to hardly matters, how often does** (2026-12-28).
The simulated flights above also threw good matches away: they took an angle
of 5 degrees for one of 355, and 4 revisits in 10 met another drone, against
45 of 46 meeting or closing a loop in full flights. Both scores suffered it
alike; the table was not flown again. Corrected, 9 in 10 meet, and the
revisits take as long as in full flights: the first 44 s (42 s), the second
22 s (24 s).

12 pairs, one frame in four mapped, against the present choice (the oldest
view of another drone within 105 m):

| | seen when explored | error after the joint solve |
| --- | --- | --- |
| present | 66.2% | 0.13 m |
| the nearest view | +1.9 +- 1.2 | 0.14 m |
| near and old weighed | +1.9 +- 1.3 | 0.14 m |
| first revisit at 140, 200, 260 m | +0.9 +- 1.1 | 0.13 m |
| no revisits | +13.3 +- 1.2 | 0.21 m |

The way is what costs: at the first revisit the nearest view of another drone
is still 114 m away, against 126 m to the one chosen. None of the first three
is worth a change.

**Faster, and back less often** (2026-12-28). In full flights half the time
is flown at the 3 m/s limit. 12 simulated pairs against 3 m/s and 200 m
between revisits, on other flights than the table above:

| | seen at 150 s | at 200 s | when explored | error after the joint solve |
| --- | --- | --- | --- | --- |
| 3 m/s, 200 m | 49.5% | 59.6% | 66.7% | 0.13 m |
| 3 m/s, 250 m | 52.9% | 59.3% | +3.4 +- 1.4 | 0.14 m |
| 4 m/s, 200 m | 51.0% | 60.4% | +2.6 +- 1.1 | 0.13 m |
| 4 m/s, 270 m | 57.5% | 65.1% | +7.5 +- 1.1 | 0.13 m |
| 4 m/s, 270 m, 3.4 for 2.5 m/s^2 | 57.0% | 64.8% | +7.9 +- 1.4 | 0.14 m |

What the three drones saw in 250 s they see in 200 s at 4 m/s and 270 m. At
5 m/s 8 collisions in 12 flights, no more seen than at 4. Without the harder
acceleration, which gains nothing, the city now flies 4 m/s with a carrot
3.4 m ahead, 270 m between revisits. Most collisions (one at 3 m/s too) were
with the end of the map, a view 0.5 m inside it and an estimate off by as
much: views now keep 2 m inside, and none of these 72 flights collided.

The simulated VIO drifts by the metre as at 3 m/s; the full flight below shows
the real one does too.

**Full flights at 4 m/s: more seen, as true** (2026-12-28). Two flights with
270 m between revisits; the second with a view's worth varied by 5%, to fly
other ways:

| | 3 full flights, 3 m/s, 200 m | first | second | mean of the two | 12 simulated |
| --- | --- | --- | --- | --- | --- |
| seen at 100 s | 42.4% | 44.5% | 40.9% | 42.7% | 42.1% |
| seen at 150 s | 52.2% | 55.6% | 57.7% | 56.7% | 57.5% |
| seen at 200 s | 59.7% | 59.5% | 68.9% | 64.2% | 65.1% |
| seen when explored | 67.7% | 68.6% | 77.0% | 72.8% | 74.2%, sd 3.0 |
| map after the joint solve | 0.14 m (the last) | 0.12 m | 0.09 m | 0.10 m | 0.13 m |

The flights fall where the simulated ones do: about 5 points more when
explored, against 7.5 expected, and two flights leave that loose by 2 to 3
points. The VIO alone was off 0.17 and 0.13 m on average (0.20 and 0.14 m in
the last two flights at 3 m/s): the faster flight costs it nothing. No
collision, and all 10 revisits met another drone. Led along the first
flight's paths, the simulated camera sees the same within 0.1 points.

**Looking around on the way to a revisit: no** (2026-12-28). A drone due for
a revisit flies straight to the other drone's view. Letting it first take a
good unseen view, if the way through it to the revisit is little longer, 12
simulated pairs each against the city's settings (seen 74.2%, 0.13 m):

| a view on the way | seen at 200 s | when explored | error after the joint solve |
| --- | --- | --- | --- |
| once due, up to 60 m late | +2.0 +- 0.6 | +1.4 +- 1.0 | 0.14 m, worse in 9 of 12 |
| the same, only the best views | +0.1 +- 0.3 | +0.3 +- 0.5 | 0.13 m |
| from 80 m before due, up to 40 m late | +0.5 +- 0.7 | +1.2 +- 1.1 | 0.14 m, worse in 9 of 12 |
| from 80 m before due, never late | +0.8 +- 0.9 | -0.3 +- 1.3 | 0.13 m |

What the first gains it takes from the map: it is the later revisit again.
The best of four with a gain this small may be chance too, and full flights
differ by more than that. Nothing is changed.

**The simulated flights are part of the example** (2026-12-28). They needed
tables from recorded flights and code outside the repository. Now
`--simulate SEED` flies them from the city alone: the CPU ray tracer is the
camera, at half the size on every fourth frame (over 40 views its depth is the
renderer's, and 95% of its pixels agree on what is textured), and the drift is
a random walk with a trend, fitted to one full flight's three drones. The same
12 seeds at the city's settings:

| | the simulator before | in the example | the 2 full flights |
| --- | --- | --- | --- |
| seen at 150 s | 57.6% | 58.4% | 56.7% |
| seen at 200 s | 65.3% | 65.1% | 64.2% |
| seen when explored | 74.2% | 75.0% +- 0.7 | 72.8% |
| estimate alone off | 0.17 m | 0.17 m | 0.15 m |
| after a joint solve | 0.13 m | 0.13 m | 0.10 m |
| meetings a flight | 6.8 | 6.6 | 7 |

The 12 flights took an hour on 4 cores, four at a time; one full flight takes
1.5 to 2. `tools/aerial_simulate.py` flies several planners on the same seeds and
gives the differences with their errors. What it cannot tell: anything about
visloc-rs itself, whose drift and matches it takes as they were at the
settings of that flight.

**What is left unseen is mostly a matter of time** (2026-12-29). A quarter of
the surface that can be seen is not when the drones are done. In 8 simulated
flights at the city's settings (75.3% seen), every such voxel was put down to
one cause, by casting rays from all views of the candidate grid at the end:

| why it was not seen | of the observable surface | seen in 600 s flights |
| --- | --- | --- |
| a view worth flying to sees it, and time ran out | 10.2 +- 0.4% | 86% of it |
| only views the map does not reach yet see it | 8.9 +- 0.6% | 71% |
| no view of the candidate grid sees it | 4.6 +- 0.1% | 31%, on the way |
| the views that see it have under 30 frontier voxels | 0.7 +- 0.1% | 16% |
| the map has it as known, or its view was flown to | 0.2% | |

The last column is 4 flights of the same seeds with `--time 600`: they see
92.5% (78.6% at 300 s, 82.8% at 350 s, 87.0% at 400 s). A finer candidate grid
or a lower threshold can thus win about 5 points at the most; time, 19.

Where a drone's time goes, on average over the 24:

| | |
| --- | --- |
| rest, take-off and the first look around | 24 s |
| from view to view | 193 s |
| revisits | 44 s |

From view to view is 48 hops, over half of them about 6 m. A drone stops at
each view for 0.5 s, so such a hop takes 2.8 s, 2.1 m/s on average; the same
way at 4 m/s without a stop would take 109 s, not 193. That is a bound, not an
estimate: turning takes time too. Not stopping at a view is the next thing to
try.

**Flying past the views: a little more seen** (2026-12-29). About 4 m before a
view it faces, a drone now chooses the next one from there and flies past
looking at the first, unless a revisit, a meeting or the landing is due. It
also turns to a view early enough to face it on arrival; before, it looked
ahead until 5 m from the view and often waited there for the turn. Simulated
flights against the city's settings, the second 12 flown to confirm the first:

| | stopping | flying past, seeds 72-83 | seeds 84-95 | all 24 |
| --- | --- | --- | --- | --- |
| seen at 150 s | 57.5% | +0.3 +- 2.0 | -0.9 +- 2.2 | -0.3 +- 1.5 |
| seen at 200 s | 65.3% | +4.1 +- 1.5 | +1.0 +- 1.5 | +2.5 +- 1.1 |
| seen when explored | 75.1% | +2.7 +- 0.9 | +2.6 +- 1.3 | +2.6 +- 0.8 |
| error after a joint solve | 0.14 m | +0.01 +- 0.01 | -0.01 +- 0.01 | 0.00 +- 0.01 |

No collision in the 24. That is far less than the 84 s a drone loses between
views: it gets to 65 views instead of 48 but flies hardly farther (460 m
between them, 443 m before), as the views lie closer together, and it still
turns for 120 s. In the first version a path that led back the way it came
held a drone for 60 s in 6 of 12 flights, and nothing was gained; a drone now
forgets the way to a view once past it.

Counting the turn in a view's cost as well (the longer of the way there and
the way flown while turning) gives more at 200 s (+5.9 +- 1.3) and less when
explored (+1.7 +- 1.1), and maps 0.03 +- 0.01 m worse, in 10 flights of 12.
Not adopted.

One full flight, times since take-off:

| | stopping, 2 full flights | flying past, 1 full flight |
| --- | --- | --- |
| seen at 100 s | 44.3 and 41.5% | 46.9% |
| seen at 150 s | 55.0 and 55.9% | 62.4% |
| seen at 200 s | 59.5 and 68.7% | 75.4% |
| seen when explored | 68.6 and 77.0% | 77.9% |
| views | 137 and 131 | 201 |
| VIO alone off | 0.17 and 0.13 m | 0.14 m |
| estimate steered on off | 0.13 and 0.12 m | 0.18 m |
| map after the joint solve | 0.12 and 0.09 m | 0.11 m |

The real VIO copes with the faster passes. No collision, 8.2 m apart at the
closest, and all 7 revisits met another drone. The estimate the drones steer
on was farther off than in the last two flights; over the 24 simulated pairs
it is not (0.185 against 0.181 m, +0.005 +- 0.009), so one flight does not
tell whether that is chance. Nor does it tell how much more is seen: the
simulated pairs do.

**Turning sooner and faster** (2026-12-29). Flying past the views, a drone
still turned for 108 s, 28 of them at under 1 m/s, waiting to face the next
view. Now it turns to the next view as soon as it has chosen it, about 4 m
before the one it faces, and at 1.2 rad/s instead of 0.8. Simulated pairs
against the settings before, times since take-off:

| | before | turning sooner, seeds 72-83 | faster, 84-95 | both, 72-83 | both, 84-95 | both, all 24 |
| --- | --- | --- | --- | --- | --- | --- |
| seen at 150 s | 58.3% | -0.4 +- 1.3 | +0.1 +- 1.2 | -0.8 +- 1.0 | +1.0 +- 1.1 | +0.1 +- 0.7 |
| seen at 200 s | 68.0% | +1.4 +- 1.5 | +1.9 +- 1.1 | +4.1 +- 1.1 | +7.2 +- 1.1 | +5.6 +- 0.8 |
| seen when explored | 77.7% | +0.1 +- 1.0 | +0.1 +- 0.7 | +2.6 +- 1.2 | +3.0 +- 1.0 | +2.8 +- 0.8 |
| error after a joint solve | 0.14 m | +0.01 +- 0.01 | +0.02 +- 0.01 | -0.02 +- 0.01 | +0.02 +- 0.01 | 0.00 +- 0.01 |

Neither alone sees more when explored; together they do, in 20 of 24 pairs.
The slow turning falls to 10 s and a drone gets to 70 views instead of 65.
No collision. The simulated estimate does not know how fast the camera turns
(3.4 degrees a frame at 1.2 rad/s), so one full flight, times since take-off:

| | stopping, 2 full flights | flying past, 1 | turning sooner and faster, 1 |
| --- | --- | --- | --- |
| seen at 150 s | 55.0 and 55.9% | 62.4% | 64.5% |
| seen at 200 s | 59.5 and 68.7% | 75.4% | 74.2% |
| seen when explored | 68.6 and 77.0% | 77.9% | 80.6% |
| flown by a drone | 583 and 580 m | 642 m | 711 m |
| VIO alone off | 0.17 and 0.13 m | 0.14 m | 0.24 m |
| estimate steered on off | 0.13 and 0.12 m | 0.18 m | 0.16 m |
| map after the joint solve | 0.12 and 0.09 m | 0.11 m | 0.09 m |

No collision, 7.4 m apart at the closest; 6 of 7 revisits met another drone.
The VIO alone was farther off than in any flight at 4 m/s, for each of the
three drones. The fast turns themselves do not show it: in the 90 s spent
turning at over 50 degrees/s it slipped 14 mm a second, against 16 to 17 mm in
the rest of the flight and 15 mm in the flights before. Its heading was as
true (0.03 degrees). Drift adds up over the longer way and partly by chance;
one flight does not tell how much is which. The meetings (12) and the joint
solve take it out of the map.

**330 m between revisits** (2026-12-30). A drone that turns sooner flies
270 m sooner too, so its first revisit starts 14 s earlier and what is seen
at 150 s falls behind the slower drone's. Simulated pairs, 270 m against
330 m, times since take-off (seeds 96-101 chose it, 102-107 confirm it):

| | 270 m | 330 m, seeds 96-101 | 102-107 | all 12 |
| --- | --- | --- | --- | --- |
| seen at 150 s | 58.2% | +3.9 +- 1.7 | +4.8 +- 2.3 | +4.4 +- 1.4 |
| seen at 200 s | 72.6% | +1.0 +- 1.3 | +1.5 +- 3.0 | +1.3 +- 1.5 |
| seen when explored | 79.0% | +5.2 +- 0.8 | +3.0 +- 1.7 | +4.1 +- 0.9 |
| error after a joint solve | 0.14 m | +0.03 +- 0.02 | +0.02 +- 0.02 | +0.02 +- 0.01 |

More is seen for a map that is probably about 2 cm less true; the worst drone
of the 36 is 0.35 m off instead of 0.25. No collision. One more revisit just
before landing does not win the 2 cm back (tried on seeds 96-101): the error
comes mostly from how true the frame a drone matches was, and late frames are
farther off.

Going back to frames kept in the first 70 s only does not win them back
either. The extra revisits (75 m after a meeting) were held to those frames,
looked for within 75 m instead of 37; with a second change the routine revisit
takes one within 150 m before a later one within 105. Seeds 102-107 against
330 m as it is: the frames matched were truer (0.15 and 0.14 m off against
0.17), the map was not (+0.01 +- 0.01 and 0.00 +- 0.01 m after a joint solve),
and less was seen when explored (-2.1 and -2.0 +- 1.3). Not adopted.

Full flights at 330 m, the second with the limit on unchecked matches below:

| | 270 m, 1 full flight | 330 m, first | 330 m, second |
| --- | --- | --- | --- |
| seen at 150 s | 64.5% | 59.6% | 60.1% |
| seen at 200 s | 74.2% | 76.9% | 75.1% |
| seen when explored | 80.6% | 88.0% | 85.5% |
| flown by a drone | 711 m | 718 m | 732 m |
| VIO alone off | 0.24 m | 0.23 m | 0.18 m |
| estimate steered on off | 0.16 m | 0.26 m | 0.13 m |
| map after the joint solve | 0.09 m | 0.11 m | 0.09 m |

No collision, 5.9 and 5.8 m apart at the closest. At 150 s both saw less than
the one flight at 270 m, against what the simulated pairs say; that flight was
above all 12 simulated ones there (57 to 60%), so it may be the odd one.

**A match nothing could check.** The estimate steered on was worse because of
one drone: at 279 s, just before it landed, it took a match of 28 inliers
3.8 m from its estimate, inside the 4 m allowed, and was carried 3.7 m off. No
frame next to it had enough inliers to check it. The joint solve gave it next
to no weight. In the full flights kept so far 97 matches were checked, none
bad, and 56 were not, only this one bad; the other 55 lay within 0.93 m of the
estimate. So an unchecked match is now believed only within 1.5 m, a checked
one within 4 m as before. In the next full flight all 10 matches were true
(0.02 to 0.23 m off) and none was dropped, the 4 unchecked ones within 0.24 m
of the estimate: the limit cost nothing there, but had no bad match to stop.

**The end of the flight** (2026-12-30). In both full flights at 330 m one
drone set off on a revisit 2 and 6 s before the exploring ended, over 100 m
away, and kept the others waiting until 262 and 269 s. Solving the last three full
flights (two at 330 m, one at 270) again without the matches after 228 s moves
the map by 0.01 m on average at most (the worst drone 0.09 to 0.13 m). So a drone
no longer starts a revisit it could not reach before the exploring ends.
12 simulated pairs (seeds 96-107), times since take-off:

| | before | now |
| --- | --- | --- |
| seen when explored | 83.1% | +0.1 +- 0.1 |
| all explored after | 254 s | -5 +- 3 s |
| all landed after | 267 s | -2 +- 2 s |
| error after a joint solve | 0.16 m | 0.00 +- 0.00 m |

A small gain: 7 of the 12 pairs change, and another drone's landing is mostly
what then ends the flight. Three pairs explored 12 to 30 s sooner.

One full flight with it, against the two before:

| | 330 m, 2 full flights | no revisit past the end, 1 |
| --- | --- | --- |
| seen at 150 s | 59.6 and 60.1% | 59.6% |
| seen at 200 s | 76.9 and 75.1% | 80.1% |
| seen when explored | 88.0 and 85.5% | 88.3% |
| all explored after | 269 and 262 s | 246 s |
| all landed after | 281 and 271 s | 263 s |
| flown by a drone | 718 and 732 m | 694 m |
| meetings | 5 and 10 | 4 |
| estimate steered on off | 0.26 and 0.13 m | 0.20 m |
| map after the joint solve | 0.11 and 0.09 m | 0.13 m |

No collision, 10.1 m apart at the closest. The change is not all of the
difference: only one drone had flown 330 m since its last routine revisit
before the exploring ended, so at most one such revisit was not begun. The
map is the least true of the three. The drones met only 4 times, 3 of them at
the first revisits; none made an extra one between 170 and 250 s, mostly for
want of another drone's old frame within 37 m.

**A true match dropped.** In that flight a match of 83 points was dropped
because the frame next to it put the drone 0.48 m away. Matched again from the
images, the 83 were 0.05 m off the truth and one of the frames next to it
0.4 m; the neighbour had matched only 39 points. Of 40 matches made from the
13 s of images around it all were true (0.27 m off at most), yet the check
dropped 3. So a neighbour's match of fewer points no longer refutes one: that
match counts as unchecked, believed within 1.5 m. It would have kept 2 of the
3. In the full flights kept so far the check dropped 7 matches, of 50 to 111
points each; the others' images are gone, so whether they were true is not
known. Neither is what the change does with bad matches: there were none among
the 40.

A full flight with the change (2026-12-30) did not put it to the test: its 8
matches were all taken, 3 agreeing with the frame next to them and 5 with none
that matched. It saw 59.8% at 150 s, 71.7% at 200 s and 85.9% when explored,
at 252 s, and all had landed after 263 s. The estimate steered on was 0.14 m
off and the map after the joint solve 0.11 m (0.13 m the flight before). No
collision, 6.0 m apart at the closest.

**A mapper that slid away.** In that flight drone 1's own map from visloc-rs
(`slam/trajectory_online.tum`) ended 254 m from where it started, whole: moved
back rigidly it is 0.18 m off on average. The estimate steered on does not
come from it, and the joint solve holds each drone by its start, so neither
suffered. But the map visloc-rs saves lies 254 m off. Two earlier flights had
the same at 7 to 8 m on average.

The cause was in visloc-rs, and is fixed there (visloc-rs#793). Replaying drone
1's images with other random numbers, the map slid 10 to 32 m in 4 of 5 runs,
always in the optimization of the 240th keyframe: one nearly degenerate point
cost the equations their precision, and as bundle adjustment leaves the map's
position and yaw free, a step that moved all of it was as good as none. The
online mapper now puts the map back at its first keyframe after every
optimization. The first 76 s then slid in none of 8 runs (0.05 to 0.06 m off),
and drone 1's whole flight ended 0.23 m off instead of 6.55 m with the same
random numbers, its shape unchanged (0.18 m).

A full flight with that fix (2026-12-31): the maps visloc-rs saved of the three
drones ended 0.16, 0.19 and 0.28 m off on average, none slid. Whether one would
have without the fix is not known. It saw 60.1% at 150 s, 74.9% at 200 s and
87.5% when explored, at 242 s, and all had landed after 260 s, the soonest of
the five flights at 330 m. The estimate steered on was 0.13 m off and the map
after the joint solve 0.11 m. All 7 matches were true to 0.13 m; 5 were checked
and agreed, 2 had no neighbour that matched, so the weak-check fix again had
nothing to do. No collision, 7.1 m apart at the closest.

Stopping the exploring at 200 s instead costs much more: 77 and 75% seen
instead of 87 and 85% in the full flights, 73% instead of 82% in the simulated
ones, for a map as true (0.10 and 0.09 m) and about 40 s less.

###### The dip at 150 s

The five full flights at 330 m see 59.6 to 60.1% at 150 s, on nearly the same
way: 5 to 11% more every 10 s until 80 s, 1 to 3% from 80 to 130 s, on small
leftovers a long hop apart, and 0 to 4% on the first way back, before the south
side. Two changes were tried in simulated flights and not kept (seeds 108 to
119, differences from the same seeds without them):

| Change | Seeds | At 150 s | At 200 s | Explored |
| --- | --- | --- | --- | --- |
| Go back early when the best view scores under 8 | 4 | -0.7 ± 0.9 | +1.1 ± 1.7 | -1.5 ± 1.9 |
| The same, under 12 | 4 | -1.1 ± 1.0 | +0.1 ± 1.1 | -3.0 ± 1.2 |
| Under 8, to views up to 150 m away | 4 | -0.7 ± 0.6 | +1.6 ± 1.6 | +0.2 ± 1.1 |
| Look past 70 m when the best view scores under 8 | 12 | +1.9 ± 2.2 | +1.0 ± 1.1 | +0.6 ± 1.2 |

Looking further gained 4.5 ± 2.2 at 150 s on the last eight seeds but lost
3.1 ± 4.2 on the first four, and nothing on those eight once explored
(-0.2 ± 1.3). The map after the joint solve was as true with every change, and
nothing collided.

The dip is not only the full flights' way: 5 of the 12 simulated flights
without a change were at 57 to 59% at 150 s, the others at 63 to 72%. Nor did
it cost anything in the end: those 5 saw 84.1% when explored, the other 7
82.7%. What is seen at 150 s says little about the whole flight.

###### After the time is up

The exploring is to end after 240 s, but the last drone lands 28 s later on
average in the five full flights at 330 m and 25 s later in simulated ones, for
0.5 points more seen. Two things take that time. A drone sets off to its next
view however far it is, up to 29 s past the end, while a revisit is only begun
if it gets there in time. And it comes down at 1.5 m/s, nearly 20 s from 28 m to
the street, most of it still on the way to the point over the site.

Tried in simulated flights (seeds 108 to 115, against the same seeds without):
only views the drone reaches in time, and 3 m/s down to 6 m over the site.

| | Now | With both | Difference |
| --- | --- | --- | --- |
| Last drone landed (s) | 264.7 | 253.5 | -11.2 ± 1.2 |
| Seen in the end (%) | 83.2 | 82.7 | -0.5 ± 0.2 |
| Map error after the joint solve (m) | 0.16 | 0.16 | 0.00 ± 0.01 |

Of the 11 s, 5.3 ± 1.0 are the faster descent. The last drone landed sooner in
all eight, nothing collided, and all touched down at 1.5 m/s as before. The
simulated flights do not run the visual-inertial odometry, so how it takes the
faster descent is for a full flight to show.

A full flight with both (2026-12-31), without air: the last drone landed 254 s
after take-off, against 268 s on average in the five before it (260 s in the
last). It saw 84.4%, nothing collided, and the drones came no closer than 7.5 m.
They sank at up to 3.0 m/s, and the odometry drifted 0.02 to 0.07 m over the last
12 s (0.02 to 0.10 m in the flight before, at 1.5 m/s), so the faster descent did
not disturb it. The joint solve left 0.08, 0.09 and 0.10 m.

Drone 3 was up to 1.7 m off on the pose it steered on, long before the descent.
At 112 s its own loops turned that pose by 0.6 degrees, and the error grew with
the way flown from there until corrections at 173 and 175 s. Its odometry was
0.05 degrees and 0.35 m off at the time. Over 18 drones in six full flights the
odometry's heading was never more than 0.16 degrees off, the steered pose's up to
0.57, and 4.6 once after a wrong match.

The flight's images were drawn again and replayed with every loop logged. Of the
22 loops at 112 and 113 s, 20 were 0.5 to 1.7 degrees off in heading, while the
odometry was 0.02 degrees off between the same frames. The tilt limit kept 6 of
those 20. Two rules follow: leave out a loop more than 0.3 degrees off the odometry
in heading (`--loop-yaw`), and let the graph turn the odometry by 0.02 degrees
per keyframe instead of 0.2 (`--odometry-yaw-sigma`). The error of the pose
steered on, mean and largest (m), worked out from the logged loops and the
flights' meetings on the paths as flown:

| Drone | As now | Loops within 0.3 degrees | Heading at 0.02 | Both | No own loops |
| --- | --- | --- | --- | --- | --- |
| last flight, 1 | 0.14, 0.40 | 0.14, 0.40 | 0.14, 0.41 | 0.14, 0.41 | 0.14, 0.40 |
| last flight, 2 | 0.08, 0.25 | 0.08, 0.25 | 0.08, 0.25 | 0.07, 0.25 | 0.07, 0.25 |
| last flight, 3 | 0.43, 1.71 | 0.26, 0.61 | 0.24, 0.51 | 0.21, 0.38 | 0.21, 0.38 |
| first at 330 m, 3 | 0.45, 3.65 | 0.36, 3.65 | 0.33, 3.46 | 0.33, 3.46 | 0.33, 3.65 |
| first at 330 m, 1 | 0.14, 0.36 | 0.14, 0.36 | 0.13, 0.36 | 0.13, 0.36 | 0.14, 0.35 |
| last but one, 1 | 0.16, 0.37 | 0.16, 0.37 | 0.15, 0.37 | 0.15, 0.37 | 0.15, 0.36 |

Both drones 3 flew the same way until 113 s, so they are one case, not two. The
3.65 m came from the wrong match. With the meetings alone, the heading at 0.02
takes the mean over the 18 drones from 0.151 to 0.142 m. Replayed through the
server with both, drone 3 of the last flight was 0.21 m off on average and 0.39 m
at most; with the settings as flown, 0.43 and 1.72 m, as in the flight. Example
165 now asks for both over the city. The loops themselves help none of the six by
more than 0.01 m: without them the error is about the same.

At 168.5 s a match to drone 2 that would have corrected the error may have been
dropped for being 1.6 m from the estimate.

###### Air drag and wind

All flights so far were in still air without drag. `--drag`, `--wind` and
`--gust` add both. Simulated flights (seeds 108 to 111, four each, mean ±
standard error), drag 0.25 1/s, about that of a small quadrotor, and the same
with 4 m/s of wind and gusts of 1.5 m/s:

| | No air | Drag | Drag and wind |
| --- | --- | --- | --- |
| Seen in the end (%) | 81.3 ± 1.9 | 79.0 ± 1.3 | 82.5 ± 1.1 |
| Last drone landed (s) | 253.1 | 252.1 | 252.9 |
| Map error after the joint solve (m) | 0.16 ± 0.02 | 0.14 ± 0.02 | 0.11 ± 0.01 |

No difference shows: seen changes by -2.3 ± 2.7 and +1.2 ± 2.5 points, and
single pairs by up to 8 points either way, as any change to a flight does. Four
flights would miss an effect of a few points. Nothing collided. What the simulated
flights cannot show is the visual-inertial odometry's part: the leaning camera
and the gusts in the IMU.

A full flight with the same drag, wind and gusts (2027-01-01): the last drone
landed 253 s after take-off, 84.2% was seen, nothing collided, and the drones came
no closer than 7.0 m. They leaned by 11 degrees on average and 20 at most; the
flight before, without air, by 7 and 15. Against the six full flights at 330 m
without air (mean of the three drones, and the lowest and highest flight):

| | Six without air | With air |
| --- | --- | --- |
| Odometry alone, mean error (m) | 0.21 (0.18 to 0.23) | 0.26 |
| Odometry alone, error at the end (m) | 0.30 (0.24 to 0.37) | 0.54 |
| Odometry alone, drift over 10 s (m) | 0.053 (0.050 to 0.057) | 0.060 |
| Odometry alone, largest heading error (degrees) | 0.08 (0.07 to 0.09) | 0.11 |
| Pose steered on, mean error (m) | 0.18 (0.13 to 0.24) | 0.16 |

The odometry was worse than in any of the six on all four counts, by little over
10 s and by more at the end, where drones 2 and 3 were 0.62 and 0.67 m off. That
points to an effect of the air, but it is one flight, and it took other paths.

The rules for a drone's own loops did what they were made for: no set of own
loops turned the steered pose by more than 0.01 degrees, though some loops were
up to 5.3 degrees off. Its heading was never more than 0.14 degrees off, against
0.57 in the flight before.

The joint solve left 0.09, 0.21 and 0.11 m. Drone 2's 0.21 m is the largest of all
seven flights. It met no other drone itself, only drone 1 once matched a frame
from its first seconds, so nothing corrected what its odometry gained later. Its
one revisit went to a view of its own, and own loops hardly help.

It went there because no other drone's view was in reach. At 137 s it was at the
edge of the city, 77 m or more from any of them, but some 260 m by the ways known
to be free, and a revisit goes 240 m at most. Going back to its own took 29 s, and
the next revisit was due only 330 m later. Now it explores on instead and asks
again every 28 m. That was the only such case in the seven flights, and in 267
routine revisits of the simulated flights at 330 m there was none. So to compare
the two rules the reach was cut to 100 m (seeds 120 to 127, with the same air),
which makes the case come up in every flight:

| | Back to its own view | Explore on, ask again | Difference |
| --- | --- | --- | --- |
| Seen at 150 s (%) | 65.1 | 70.0 | +4.9 ± 0.9 |
| Seen in the end (%) | 81.0 | 81.9 | +0.8 ± 1.1 |
| Meetings | 5.6 | 6.6 | +1.0 ± 1.3 |
| Map error after the joint solve (m) | 0.14 | 0.12 | -0.02 ± 0.01 |

Nothing collided. At 150 s the one drone is still exploring while the other is on
its way back; in the end no difference in what is seen shows, and the map is
truer by little, if at all. The simulated server closes no own loops, so a drone
hovers the full 6 s at its own view, which counts somewhat against the old rule.

A second full flight with the same drag and wind but other gusts, and with the new
rule (2027-01-01): the last drone landed 265 s after take-off, 82.6% was seen,
nothing collided, and the drones came no closer than 12.1 m. They leaned as in the
first, by 10 degrees on average and 20 at most. All three routine revisits found
another drone's view in reach, so the new rule did not come into play.

| | Six without air | First with air | Second with air |
| --- | --- | --- | --- |
| Odometry alone, mean error (m) | 0.21 (0.18 to 0.23) | 0.26 | 0.22 |
| Odometry alone, error at the end (m) | 0.30 (0.24 to 0.37) | 0.54 | 0.32 |
| Odometry alone, drift over 10 s (m) | 0.053 (0.050 to 0.057) | 0.060 | 0.057 |
| Odometry alone, largest heading error (degrees) | 0.08 (0.07 to 0.09) | 0.11 | 0.06 |
| Pose steered on, mean error (m) | 0.18 (0.13 to 0.24) | 0.16 | 0.16 |
| Map error after the joint solve, per drone (m) | | 0.09, 0.21, 0.11 | 0.10, 0.12, 0.11 |

On average over the drones the odometry was no worse than without air, so the
first flight's larger error was not repeated. But one part of it was: drone 3's
odometry sank, to 0.61 and 0.48 m too low at the end, most of it by 200 s, where
in the six flights without air its height was within 0.23 m. The other drones show
no such thing, and drone 1's height was truer than without air. (Every flight draws
the same IMU noise for the same drone, so the six flights are not fully
independent of each other.)

Replays of drone 3's second flight through the odometry show where the sinking
comes from. The simulator's noise can be drawn again and taken out of the IMU's
record, and the stored poses can be rendered again:

| Replay | Runs | Height off at the end (m) |
| --- | --- | --- |
| As flown (repeats the flight exactly) | 1 | -0.48 |
| IMU noise of two other seeds | 2 | -0.47, -0.49 |
| No IMU noise | 1 | -0.52 |
| No IMU noise, feature grid of 40, 45, 55 or 60 px for 50 | 4 | -0.40, -0.34, -0.38, -0.48 |
| The same without the lean against the air, grid of 40, 45, 50 or 55 px | 4 | -0.28, -0.21, -0.24, -0.08 |

So it is not the noise, and not which features are tracked. Nor is it the IMU's
record: integrated without its noise, it ends 4 mm from the truth. What is left is
what the cameras see. In the last row the drone flies the same path with the same
headings, but leans only as its acceleration asks (7.6 degrees on average for
10.5), with pictures and IMU to match. At the same four grids the drone sinks by
0.41 m with the lean and by 0.20 m without. About half of the sinking is thus the
lean against drag and wind, and the rest the path and what is seen from it. It
builds up over the whole flight, not at one place. This is one drone in one
flight; why a leaning camera's tracks pull the height down is not known.

What the cameras see does go wrong in the tracking. visloc-rs finds each point again
in the image before, 20 times a second and in each camera for itself, and the small
errors add up: against where the truth puts a track's first pixel, tracks of drone 3
are 0.16 px off (median) within 0.2 s, 0.48 px after 2 to 4 s and 0.78 px after 4 to
8 s, on average towards one side. Fitting each track's first patch again to the
new image, turned and scaled as the view has changed, undoes most of it
(`config.optical_flow_hold_to_first_patch` in visloc-rs, off by default). The
second flight's images and IMU through the odometry again:

| Odometry alone, mean error (m) | Drone 1 | Drone 2 | Drone 3 |
| --- | --- | --- | --- |
| As flown | 0.14 | 0.16 | 0.35 |
| First patches held | 0.08 | 0.14 | 0.11 |

Drone 3's height ends 0.01 m off instead of 0.48 m, and the drift over 10 s goes
from 0.057 to 0.039 m on average. Fitting the position alone, or position and
turn, helped little; scale is what counts. The limits of the fit were chosen on
this same flight, so a new one has to confirm the gain.

A third full flight with the same drag and wind, again with other gusts, flew on
held tracks (2027-01-01): the last drone landed 262 s after take-off, 85.9% was
seen, nothing collided, and the drones came no closer than 6.8 m. Its images and
IMU through the odometry again without the holding show what it gave on one and
the same flight:

| Third flight, drones 1, 2, 3 | Tracks not held | First patches held |
| --- | --- | --- |
| Odometry alone, mean error (m) | 0.23, 0.24, 0.24 | 0.10, 0.17, 0.16 |
| Odometry alone, error at the end (m) | 0.39, 0.48, 0.48 | 0.22, 0.36, 0.34 |
| Odometry alone, drift over 10 s (m) | 0.061, 0.053, 0.055 | 0.041, 0.050, 0.041 |
| Odometry alone, height at the end (m) | -0.25, -0.44, -0.14 | -0.06, -0.22, -0.27 |
| Map error after the joint solve (m) | 0.18, 0.07, 0.10 | 0.10, 0.06, 0.07 |

So the gain holds on a flight the limits were not chosen on, though it is smaller:
the mean error falls by 40%, where it was half on the second flight. The map after
the joint solve is truer too, 0.08 m for 0.12 m on average; both columns use the
meetings found in the flight, which was steered on held tracks. The sinking is not
cured: with held tracks drones 2 and 3 still end 0.22 and 0.27 m too low, and drone
3 lower than without. The pose steered on was 0.10 m off on average, against 0.16 m
in the two flights before. What the holding does to real images is not tested.

## Decisions

- P1 scene: the warehouse of example 127 (2026-11-26).
- P2 scenes: the generated loop worlds, with the office, maze and
  warehouse as regression checks (2026-11-26).
- P2 configuration: map rebuild with verified submap closures and
  longest-loop revisits, all opt-in; `Slam2d`'s default closure unchanged
  (2026-11-27).
- P3 lives in example 131 behind `--explore`, not a new example: the scene,
  sensor model and estimator are the point of comparison (2026-11-27).

## Open questions

- Whether frontier extraction belongs in `rne_nav` (it is a pure grid
  operation) with only the scoring in `rne_explore`.
- Multi-robot exploration (`rne_nav::coordination`, `map_merge`): later, not
  in this plan.
