# More demos

The [README](../README.md) keeps the montage and the flagship showcase. This
page holds the other demos: full captions, GIFs, measured results, limits, and
commands.

## Vehicle dynamics at the grip limit

![Two GT coupés, green kinematic and orange tire-limited dynamic, take the same fast left-hand sweeper under the same pure-pursuit controller; the green car holds the line while the orange one runs wide across the blue runoff, its trail turning red where the front axle saturates](media/vehicle-dynamics.gif)

*Same controller, two plants, drawn in one scene (they pass through each other): the dynamic car's trail turns red once the front axle saturates.* No-slip follows the line; the dynamic car runs wide past tire grip. [Vehicle dynamics](VEHICLE_DYNAMICS.md).

![Four open-wheel cars race on a circuit with kerbs, tyre walls and a grandstand, filmed from trackside camera posts; the faster cars pass on the straights, and two of them collide and slide](media/car-race.gif)

*Four cars race three laps from a grid in reverse order of pace, and touch when
a driver misjudges a gap. Each is an 800 kg rigid body on a flat road with four
tyres that grip only by slipping, within one friction limit (1.7, wing downforce
folded in; no drag or engine curve, and no wheel lifts). Knocks are impulses at
the point of contact, with friction and a little bounce, so a car hit off its
middle spins and slides. Drivers follow a minimum-curvature line at the speed
their share of the grip allows, tow and pass on the straights, and see the others
a quarter of a second late. In this run, picked from about a hundred settings of
how close they drive, the fastest car comes through from last; on the way it
meets the leader at 13 m/s of closing speed and throws it sideways. Bodies do
not bend or break, and the barriers do not give. The cars are built from their
parts (wings, sidepods, halo, steered and spinning wheels); the circuit uses CC0
Poly Haven asphalt, grass, tyres and barriers.
[source](../examples/128_car_race/main.rs)*

![Six cars race on a lit road in the sky above a city at dusk, through a vertical loop and a corkscrew, bumping each other and knocking a striped block that slides across the road off its mount; the camera rides the road and turns upside down with them](media/loop-race.gif)

*Six cars race two laps of a 2 km road that loops twice, corkscrews and banks
above a city. Nothing holds a car to the road but its speed and its wings.
Each is an 800 kg rigid body on four sprung wheels. The road only pushes, where
a wheel presses on it, and a tyre only grips by slipping, along and across
within one friction limit. A car that runs out of grip slides, and one too slow
at the top of a loop drops out of it. Drivers see the others a quarter of a
second late and do not know what they mean to do, so the race has knocks: cars
bump each other and the road's rails, and knock two of the eight sliding foam
blocks (180 kg) off their mounts. Everything that touches trades momentum at
the point of contact, with friction; bodies do not dent. All six came home
here, with 26 passes; a car knocked off the road would fall and be out. The
cars are made up: 640 to 900 W/kg, and up to 11 g when a bump meets the loop,
more than a real driver would bear.
[source](../examples/166_loop_race/main.rs)*

![Four racing quads fly a gate course between lit towers at nightfall, around striped balls on cables and turning bars; they pass and bump each other, and one hits a bar, breaks a prop and falls to the ground](media/uav-race.gif)

*Four racing drones fly three laps of an eight-gate course, around three balls
swinging on crane cables and two turning bars. Each is a 0.65 kg rigid body
moved by its four rotors: they push along its up axis, take 0.02 s to follow, and
turn it by pushing unequally. The air slows it by the square of its speed, more
from above than from ahead, and drags on the rotors: at 20 m/s it has to lean
44 degrees just to keep its speed. Twenty times a second each pilot flies 297
candidate offsets and speeds ahead with its drone's own limits, and takes the
clearest one that still goes through the gate; what moves it sees 0.2 s late.
Drones, balls, bars, gates and the ground knock each other by impulses, with
friction. A pursuit start sends the slowest off first, and halfway through all
four fly in a bunch: orange passes cyan and magenta, gets bumped by magenta and
lime and rights itself, then hits a bar at 20 m/s, breaks a prop and falls. Lime wins. What is simplified: the
drag areas are estimates, there is no prop wash or wind, a prop breaks at one
impulse for all, 0.8 N s, and frames do not bend.
[source](../examples/129_uav_race/main.rs)*

## Navigation, SLAM, and multi-robot

![Office AGV sharing a corridor with a second AGV, a pedestrian and a hand truck: it swings out to pass the AGV, stops for the pedestrian crossing, and routes around the hand truck to the desk, with its LiDAR returns, tracks and costmap drawn on the floor](media/showcase-nav.gif)

*Nothing but the walls and the desk is on the orange AGV's map. The second AGV,
the pedestrian and the hand truck are bodies in the physics world, so its LiDAR
hits them: red dots are the returns the map does not explain, and yellow rings
are the tracks `ObstacleTracker` makes of them. The route (magenta) is
`plan_path` over a costmap with each track written in, moving ones swept 2 s
ahead, and replanned five times a second. Pure pursuit drives the wheels, and
`avoid_velocities` gives way to the moving tracks. The AGV swings out past the
second AGV (footprints at least 0.32 m apart), stops for 2.2 s while the
pedestrian crosses (0.23 m clear), and docks 0.05 m from the goal. The second
AGV keeps its lane and never needs to brake. It has no simulated sensors: it
gets the orange AGV's pose over the fleet link and the pedestrian's true
position.*

![A robot maps the same warehouse on four days while pallets move, its LiDAR rays and returns drawn live around it; the lifelong map on the board above the far wall updates each evening, with vanished pallets in red and new ones in green](media/lifelong-slam.gif)

*Lifelong SLAM: the robot maps this warehouse on four days, starting somewhere
new each time with 0.6 to 1.6 m of odometry drift over its loop, while pallets
arrive, leave and move. Each day it recognizes where it is in the lifelong map,
registers every keyframe against it, and the map on the board updates:
red where a pallet left, green where one arrived. Every pallet that changed was
detected on every day (9 of 9), and 798 of the 828 cells flagged as changed
lie on a pallet that really changed. The map stays within 3 cm of the building
after rigid alignment, its frame holds where the first day put it, and pruning
keeps the pose graph at the first day plus the latest. The cyan rays, the red
outline and the yellow returns are the scan the robot's LiDAR returns at that
moment. The board and floor marks are drawn from the lifelong map itself.
[Lifelong mapping](SLAM.md#lifelong-mapping-across-sessions),
[source](../examples/127_lifelong_slam/main.rs).*

`rne_nav`/`rne_slam`: deterministic, ROS-free costmaps, a transform tree,
A*/DWA/pure-pursuit, multi-robot avoidance, an EKF, 3D ICP, and online 2D
SLAM with loop closure and AMCL (a ROS 2 adapter maps to Nav2). Details:
[Navigation](NAVIGATION.md), [SLAM](SLAM.md).
`rne_gnss` ray traces GPS and Galileo signals through buildings (multi-bounce
reflections, diffraction, NLOS) into dual-frequency code and carrier-phase
observations; libgnss++ solves RTK and moving-baseline heading from them, and
a localization arbiter uses GNSS outdoors and LiDAR indoors:
[GNSS](GNSS.md), [example 151](../examples/151_gnss_lidar_navigation/README.md)
([3D animation](media/gnss-lidar-navigation-3d.gif)); in real Tokyo
streets from PLATEAU's LOD2 model, with QZSS:
[example 152](../examples/152_plateau_gnss_navigation/README.md)
([Shibuya](media/plateau-gnss-shibuya.gif),
[Shinjuku](media/plateau-gnss-shinjuku.gif)).

### Foresight: planning against the future, learned and classical together

Forecast-aware planning, where the world is a function of time and learned
and classical algorithms compete behind one certifier, started here and now
lives in its own repositories ([ADR 037](adr/037-foresight-modules.md)):
[robot-foresight](https://github.com/rsasaki0109/robot-foresight) (forecasts
and the hybrid pipeline),
[robot-navigation](https://github.com/rsasaki0109/robot-navigation) (3D
space-time navigation and the `rne_nav` 2D stack without its ECS glue),
[robot-manipulation](https://github.com/rsasaki0109/robot-manipulation)
(forecast-aware arm motion and grasps) and
[robot-locomotion](https://github.com/rsasaki0109/robot-locomotion)
(`rne_legged`'s walking templates), gathered with perception, planning,
control and localization by
[robot-stack](https://github.com/rsasaki0109/robot-stack). Overview:
[Foresight](FORESIGHT.md).

## Go2 locomotion

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/showcase-go2-door.png">
    <img src="media/showcase-go2-door.gif" alt="A Unitree Go2 with an arm on its back grips and turns a door knob, pushes the swing door open, walks through the doorway, walks around the open door and pushes it shut from the other side, with its Livox Mid-360 returns drawn coloured by height and a close-up of the gripper on the knob" width="820">
  </picture>
</p>

With an arm on its back, the Go2 opens a latched swing door by its knob,
walks through, and shuts it behind itself. It closes a two-finger gripper on
the round knob, takes hold only once both fingers are measured on it (the
knob is then fixed to the hand until it lets go), and turns it with its wrist until the latch lets go; then it pushes the 6 kg door open to
86° and back shut until the latch catches, and no part of the robot but the
hand ever touches the door. Every walking command comes from its own Livox
Mid-360 localization (0.058 m RMS), with the sensor model fitted to real Go2
recordings. [docs/GO2_DOOR.md](GO2_DOOR.md) ·
[source](../examples/132_go2_door/main.rs)

The pieces underneath, each with its own GIF in the docs:

- **Model-based trot** on `unitree_go2_jump`, the Go2 with its feet attached:
  500 Hz joint torques, stance `tau = -J^T f`, Raibert swing; held headings
  stay within 0.01 rad RMS over 10.8 m.
  [docs/GO2_LOCOMOTION.md](GO2_LOCOMOTION.md#walking-with-feet-a-model-based-trot)
- **Livox Mid-360** fitted to real Go2 recordings: non-repetitive pattern to
  0.13° on a held-out recording, measured rig occlusion and near-range
  blanking; walking, every floor-facing band's no-return fraction stays
  between the recordings'. [docs/LIVOX_MID360.md](LIVOX_MID360.md)
- **Navigation with no map given**: online SLAM on the Mid-360, A* through
  unexplored space, both rooms reached with 0.043 m RMS localization while
  leg odometry alone drifts 5.8 m.
  [docs/LIVOX_MID360.md](LIVOX_MID360.md#navigating-on-the-mid-360)

## G1 locomotion

![A Unitree G1 crosses stepping posts over dark water in an arena, leaps a gap, jumps up and down between blocks, walks a narrow beam, vaults over a wall on both hands and presses a button](media/g1-parkour.gif)

*A G1 on a parkour course, moved by its motors alone: 34 kg, with the torque,
speed and joint limits of its URDF. Every 2 ms one least-squares problem turns
balance, foot, trunk and arm tasks into joint torques. It crosses six uneven
posts with its feet within 3 mm of their marks, leaps 0.82 m, jumps up 0.18 m
and down 0.30 m with its feet within 6.8 cm, and walks a 22 cm beam. Then it
vaults a 42 cm wall: it jumps, puts both hands on top, draws its legs up and
over between its arms, and lands on its feet. For 0.34 s only its hands touch
anything; its soles graze the wall for 6 ms, its shins, thighs, elbows and
trunk never. How to make each jump (fifteen numbers) and the vault
(twenty-two) was searched for in simulation. The motors reach their full
torque, and at most 99% of their speed; for a few milliseconds after a
landing the ground turns an ankle faster than its motor could, and the wall
may do so to a wrist. The robot's own links do not collide with each other.
The course is known in advance, not seen.
[source](../examples/167_g1_parkour/main.rs)*

![A Unitree G1 crosses a field of stepping stones; dots show the map its head LiDAR builds, and tiles the footholds it means to use](media/g1-stepping-stones.gif)

*The same G1 crosses stones it has only seen. Its head Mid-360 fills a height
map (the dots); from that map alone it picks its next footholds (the tiles)
while it walks, and how high to lift each foot. Among the good stones are
leaning ones and ones too small for a foot. On 100 random fields that played no
part in tuning, it crossed 96, fell on 3 and stopped once where it saw no way
on. The robot gets its own pose from the simulator, is told where to go, and
that the deck is flat for the first meter; every field has a way across.
[source](../examples/169_g1_stepping_stones/main.rs)*

![A Unitree G1 walks over platforms it maps with its head LiDAR, steps over a narrow gap and jumps the wide ones, up and down](media/g1-sees-and-jumps.gif)

*Here it also jumps. It walks as far as steps lead; where a gap is too wide or
too high, it finds on its map where to take off and where to land, and works
out the jump from how far and how high that is: 45 to 92 cm from feet to feet,
30 cm down to 20 cm up. No jump is made for one gap; all come from one set of
planes through the three jumps above. On 60 random courses that played no part
in tuning it crossed 56, fell twice while walking and stopped twice; all 198
jumps landed. It is told the same as on the stones.
[source](../examples/170_g1_sees_and_jumps/main.rs)*

![A Unitree G1 maps a course with its head LiDAR, vaults over two red walls with both hands on top and jumps the gaps between platforms](media/g1-sees-and-vaults.gif)

*And here it vaults. It finds each wall on its map, measures how high and how
thick it is, stops 58 cm before its middle, puts both hands on top and swings
its legs through, off the ground on its hands alone. The vault is worked out
from the height, between ways found by search for three heights: 36 to 44 cm,
12 to 20 cm thick. If it lands off balance it catches itself with quick steps.
Vaults are still the hard part: on 40 random courses of two walls and two jumps
that played no part in tuning it crossed 26 and fell in 14, every time at a
wall; 60 vaults landed. Its pose and the goal come from the simulator.
[source](../examples/172_g1_sees_and_vaults/main.rs)*

![A Unitree G1 stands on a striped ball and rides it with quick steps along a winding line, through three gates and into a yellow circle; it hops off over the front of the ball and stands on the floor; red arrows show where it is shoved](media/g1-ball.gif)

*The G1 rides a ball that rolls freely: 65 cm across and 1.5 kg. It takes six
to seven steps a second, and the ball goes where the soles push it. Every 10 ms
a planner looks 1.2 s ahead for how the ball is to roll and where the next foot
is to land on it; a whole-body controller finds the torques at 500 Hz, and knows
how the ball gives way under each foot. Nothing is learned. The way turns up to
45 degrees to either side, at up to 0.4 m/s. Without shoves the ball stays within
5 cm of the line; here the chest is shoved with 25 N on the way and 40 N in the
circle, for 0.15 s each (the red arrows). That throws it up to 20 cm off, and it
ends 2 cm from the middle. On 40 ways of random width and speed that played no
part in tuning, with a shove of 10 to 40 N from any side, it arrived 40 times.
In the end it gets off. The top of the ball is as high as its hips, so no foot
reaches the floor from it: the robot rides on, topples ahead over the ball, kicks
it back, draws up its legs, and lands on both feet. While it topples, the ball
rolls so that the feet stay where they bear the body; after a shove it first
takes the steps that it needs to be steady. How far it topples and how it kicks,
leans, and folds its legs are 20 numbers that a search in simulation found. On 40
more such ways, with a second shove of 10 to 40 N in the circle or as it leaves
it, it got off and stood 40 times without touching the ball again; on two of them
a shove had pushed the ball against a post of a gate before.
Stepping on the spot, shoved at eight moments of its steps, it always took 40 N
from every side and 50 N from the front and from behind; with 50 N from the side
it fell or touched the ball with a shin 11 times of 16, and with 60 N from the
side always.
What is simplified: it lands at about 3 m/s, and whether the feet and joints of a real
G1 bear that was not looked into. The ball is rigid, so that a sole stands on it with its four
corners; a moment of up to 10 Nm stands for the flat patch below a real ball that
keeps it from turning on the spot. The robot gets its own state and the ball's
from the simulator. Its links do not collide with each other, but the room
between its legs is measured, from the knees down, with rods as wide as they are:
1 cm or more on all of those ways and for all shoves up to 40 N, while beyond
that they may pass through each other. Its arms are not checked.
[source](../examples/174_g1_ball/main.rs)*

![The Unitree G1 on the ball takes a cardboard box from a table, rolls back, turns around on the spot, rides through the gates with the box between its hands, sets it down on another table, rolls back, turns around again, and hops off](media/g1-ball-box.gif)

*With `--carry` it fetches a box first, which may stand askew: it moves aside
until it faces the box, rolls straight up to the table with open hands,
crouches as far as its ankles let it, brings the hands beside the middle of the
box, closes them, lifts it, and when it stands again rolls back, turns around by 180
degrees on the spot, and rides the way. Nothing but the squeeze of the two hands
and friction holds the box; it is not attached. To the whole-body controller the
box is one more thing that moves when the robot pushes it, like the ball, so the
hands squeeze as hard as its weight and motion need. Nobody tells the robot that
weight: its hands bear more and more until the box leaves the table, and from
then on the torques of its arms tell. At the end it moves the ball until the box
is over its place, crouches until the other table bears it, and opens its hands;
a box that a shove brought down more than 3 cm off it lifts again. It rises and
waits until the ball is steady before it rolls back half a metre, turns away from
the table, and gets off between the posts of the last gate. The box here
weighs 2 kg, stands 20 degrees askew on a table of 1.30 m, and ends 1 cm from
where it was meant to on one of 1.22 m, with shoves of 30 N while the hands
close, 25 N on the way, and 40 N while the box comes down.
On 40 ways that played no part in tuning, with boxes of 0.5 to 3 kg up to 25
degrees askew and up to 10 cm to the side and 3 cm to the front or back of the
usual place, tables of 1.20 to 1.33 m, and three shoves of 10 to 30 N, one each
while it takes the box, on the way, and while it sets it down, it set the box
down 40 times, at most 3.3 cm off, and got off each time; nothing but its hands
and feet touched anything. It took the boxes for 0.14 kg lighter to 0.03 kg
heavier than they were. `--handle 40` shoves it with 40 N from four sides at six
moments of taking the box and six of setting it down: it set the box down 48
times of 48, at most 3.5 cm off, and once more than its hands and feet touched
something. It squeezes a light box as hard as one of 2 kg, or a shove turns it
between the hands.
What is simplified: the robot knows the box's size and how high the tables are,
and gets the box's place from the simulator. Lower tables than 1.20 m were
tried only a few times, with a box that faced the robot. The shoves push the
chest, not the box. A box that hits the table when it is shoved tips between the
hands and is carried like that until the table levels it. The hands are boxes to the physics, with a friction of 1 on
the cardboard; the controller counts on 0.4.
[source](../examples/174_g1_ball/load.rs)*

![The official Unitree G1 completing a backflip in native RoboSim/Rapier dynamics and landing on its feet](media/unitree-g1-robosim-native-backflip.gif)

*A full backflip in native RoboSim/Rapier: 62.5 µs step, 21 convex body colliders with self-collision, bounded joint effort and gravity only — no imposed base trajectory, no root wrench, no RL. It lands on its feet and is still standing 15 s later. Peak joint speed is 1.039x the URDF rating, under the unchanged 1.05 gate.*

The GIF replays a recorded native rollout — the renderer applies the recorded
poses and takes zero physics ticks, and the model and recording hashes are
checked before the first frame. The controller comes from a parameter search,
not a learned policy. This is a simulator result; hardware is unvalidated.
Details and the full evidence trail:
[docs/G1_CONTACT_BACKFLIP.md](G1_CONTACT_BACKFLIP.md).

![The Unitree G1 walks a figure of eight drawn on a dark floor, leaving a mark at every step, and stops where it began](media/unitree-g1-sustained-walk.gif)

*The G1 walks a figure of eight at 0.47 m/s, forward all the way, on its own
masses (34 kg) and within its motors' limits, though some reach theirs. Its
footsteps are laid along the line beforehand; whole-body torque control does the
rest, with the robot's state read from the simulator. Over two rounds, 27.6 m in
58 s, its feet come down within 3 mm of their places, the way it goes stays
within 3 degrees of where it faces, and it stops 2.5 cm from where it began. The
floor is flat and nothing pushes it.
[source](../examples/92_g1_sustained_walk_gif/main.rs)*

![A Unitree G1 walks along a line and is hit in the chest by a ball: first it keeps to its steps and falls, then it takes the same ball and four more by putting its feet elsewhere](media/showcase-g1-shoved.gif)

*Balls of 3 kg hit the walking G1 in the chest, one from each of five sides. The
first ball comes twice: a robot that keeps to its planned steps falls, one that
decides every step anew does not. It works out where its body is about to tip to,
and puts the foot in the air down there, up to 36 cm from where it was going (the
grey marks) and in 0.19 s instead of 0.38 at the quickest. The motor torques come
from the whole-body control of the walk above.*

| Ball | Shove | Keeps to its steps | Puts its feet elsewhere |
|---|---|---|---|
| 3 m/s | 7 to 10 N s | 0 of 32 | 31 of 32 |
| 4 m/s | 10 to 13 N s | | 28 of 32 |
| 5 m/s | 13 to 17 N s | | 23 of 32 |
| 6 m/s | 15 to 20 N s | | 19 of 32 |

*Who still walks 3 s after one ball, from eight sides at four moments of two
steps (`--sweep`). A ball from the front is the easiest to take. The shove is
the momentum that the ball loses. The film's five balls were picked: of 40 random
orders like it, the robot took 15 to the end. The ball does hit the robot's body
in the simulation, but only boxes around the chest, upper arms, elbows, hands,
thighs and shins feel it, and the legs do not feel each other. The robot reads
its own state from the simulator, and some motors reach their limits.
[source](../examples/175_g1_shoved/main.rs)*

![A Unitree G1 walks over bumpy ground with a ramp: first it takes the ground for a floor and falls on the ramp, then it feels the ground with its soles and walks up, over the flat top and down again](media/showcase-g1-rough-ground.gif)

*The same step-by-step walk on ground that the robot is not told about: bumps up to
2 cm up or down, a ramp of 10 % up, a flat top and a ramp down. A robot that takes
it for a floor falls on the ramp. The other one feels the height and the slope with
the feet that stand, and leads its body and the next foot along them. It pushes only
on the corners of a sole that have touched, lets a foot go on down, as fast as the
body goes ahead, when the ground is lower than expected, and leaves on its toes when a
leg gets nearly straight.*

![A Unitree G1 on rougher ground: the one that only feels it falls at the top of the ramp, the one that sees it with its LiDAR, drawn in colors by height, walks over bumps and both ramps to the end](media/showcase-g1-sees-the-ground.gif)

*Bumps of 6 cm and ramps of 20 %. Feeling the ground is rarely enough here. The second
robot also sees it with the Mid-360 LiDAR in its head and keeps a map (the colored
dots, by height). It turns each foot on its way to lie as the ground does where it
will land, stops the swing at that height, and leads its body along the ground
ahead. The map is within 1 to 2 mm of the ground under a sole.*

| Bumps, up or down | Ramps | Takes it for a floor | Feels the ground | Sees it too |
|---|---|---|---|---|
| 1 cm | none | 7 of 8 | | |
| 2 cm | 10 % | 0 of 8 | 8 of 8 | |
| 3 cm | none | | 8 of 8 | |
| 4 cm | none | | 8 of 8 | 8 of 8 |
| 3 cm | 15 % | | 8 of 8 | 8 of 8 |
| 2 cm | 20 % | | 8 of 8 | 8 of 8 |
| 6 cm | 20 % | | 2 of 8 | 8 of 8 |
| 2 cm | 30 % | | | 8 of 8 |
| 8 cm | 20 % | | | 6 of 8 |
| 10 cm | none | | | 6 of 8 |

*Who gets to the end of 11.3 m, on eight grounds from seeds that nothing was tuned
on (`--sweep`). The films show the first and the second of them: on the first with
bumps of 6 cm, feeling is enough. The bumps are smooth, with no edges or
loose ground, and nothing slips (friction 1), so the robot does not pick better
places for its feet: it only fits them to where it steps anyway. The LiDAR is
simulated with its scan pattern and range noise, but it does not see the first
0.9 m, and the robot is told that the first 0.5 m are flat. Where it is, how it
moves and the contacts of its soles it reads from the simulator, without noise, so
the map does not drift as a real one would. Some motors reach their limits.
[source](../examples/176_g1_rough_ground/main.rs)*

![A Unitree G1 on uneven slabs: the one that only fits its feet to the ground stumbles and falls, the one that picks its footholds, its next steps drawn in white, walks over the slabs, up and down a flight of stairs and over more slabs to the end](media/showcase-g1-footholds.gif)

*Slabs that differ in height by up to 6 cm, and three stairs of 7 cm up and down.
Both robots see them with the LiDAR. The first is the walk from above, which steps
where its stride takes it: a foot lands across an edge or catches on one. The second
picks its places. It plans six steps ahead over ground with no edge under the sole
and no riser right before the toes (white), leads its body to suit those steps, and
at each moment puts the foot on the best place near where its balance wants it. Close
to a riser it lifts the foot straight up first, and over an edge it keeps it up until
it is past.*

| Slabs differ by | Stairs | Sunk slabs | Fits its feet to the ground | Picks its places |
|---|---|---|---|---|
| 3 cm | 4 cm | none | 7 of 16 | 16 of 16 |
| 6 cm | none | none | 2 of 16 | 16 of 16 |
| level | 7 cm | none | 0 of 16 | 16 of 16 |
| 6 cm | 7 cm | none | 0 of 16 | 15 of 16 |
| 6 cm | 7 cm | 10 % | 0 of 16 | 10 of 16 |
| 8 cm | 9 cm | none | 0 of 16 | 8 of 16 |

*Who gets to the end of 11.3 m, on sixteen grounds from seeds that nothing was tuned
on (`--sweep`); the film shows the first of the fourth row. Sunk slabs lie 30 cm
lower. When balance leaves no good place in reach, it still steps on an edge: 109 of
830 steps in the fourth row, against 106 of 282. All tops are level and nothing slips
or tips. The robot is told that the first 1 m is flat, and it reads its own position
and motion from the simulator without noise.
[source](../examples/178_g1_footholds/main.rs)*

![A Unitree G1 on slabs that rock, brown, and then on ice, blue: the first robot slips as it steps on the ice and falls, the second walks over the slabs, slows to small steps on the ice and gets to the end](media/showcase-g1-loose-ground.gif)

*Slabs that rock on a stub under their middle (brown), their edges going down by up to
2 cm, and then ice with a friction of 0.1 (blue). The robot sees neither. The first
is the walk that feels bumps and ramps; it pushes harder than the ice can hold and
falls. The second finds out with its feet. While a foot that stands slides, the
friction is all that slows the body, so it tells the friction from that, asks no more
of the ground from then on, and takes smaller, narrower and quicker steps. When the
ground turns under a flat sole it takes shorter steps too. A foot that slips for less
than 20 ms, or on fewer than three corners of its sole, has only settled on a bump, and
tells nothing.*

| Rocking slabs | Slick slabs | Feels bumps and ramps | Learns its footing |
|---|---|---|---|
| all, by 2 cm | none | 10 of 16 | 16 of 16 |
| all, by 3 cm | none | 2 of 16 | 11 of 16 |
| none | all, friction 0.3 | 0 of 16 | 15 of 16 |
| none | all, friction 0.1 | 0 of 16 | 16 of 16 |
| none | half, friction 0.1 | 0 of 16 | 11 of 16 |
| first half, by 2 cm | second half, friction 0.1 | 0 of 16 | 16 of 16 |
| half, by 2 cm | half, friction 0.3 | 0 of 16 | 7 of 16 |
| half, by 2 cm | half, friction 0.1 | 0 of 16 | 1 of 16 |

*Who gets to the end of 11.3 m, on sixteen pavings from seeds that nothing was tuned
on (`--sweep`). They were counted three times: in between, the way it tells
sliding and how fast a late foot goes down were changed, chosen on other seeds. In the last two rows the kinds are mixed,
a quarter of the slabs are both, and it mostly falls. The slabs are level at rest. How the feet and the body
move is read from the simulator without noise; a real robot would have to estimate
that.
[source](../examples/179_g1_loose_ground/main.rs)*

![A Unitree G1 that knows its own motion only from its sensors, on slabs that rock, brown, and then on ice, blue: the first robot steps on the ice, goes backwards and falls, the second walks to the end; white footprints beside the colored ones show where it takes its feet to be](media/showcase-g1-own-senses.gif)

*Nobody tells this robot how it moves. It works that out from an inertial sensor in
its pelvis, the angles of its joints and switches under its soles, with a Kalman
filter that goes by the feet that stand. The first robot takes every foot that
touches to stand still. Once one slides or a slab moves it, the robot is wrong about
its speed, and falls. The second notices that the foot tells another speed than the
inertial sensor has felt, and goes by that sensor until the foot stands again. White
footprints are where the robot takes its feet to be.*

| Ground | Told how it moves | Trusts its feet | Doubts its feet |
|---|---|---|---|
| level and firm | 16 of 16 | 16 of 16 | 16 of 16 |
| friction 0.3 | 16 of 16 | 0 of 16 | 15 of 16 |
| friction 0.1 | 16 of 16 | 0 of 16 | 11 of 16 |
| slabs that rock by 2 cm | 16 of 16 | 3 of 16 | 6 of 16 |
| the same, then friction 0.1 | 15 of 16 | 0 of 16 | 8 of 16 |
| bumps of 2 cm, ramps of 10 % | 14 of 16 | 10 of 16 | 13 of 16 |
| bumps of 3 cm, ramps of 15 % | 15 of 16 | 11 of 16 | 12 of 16 |

*Who gets past 10.6 m, on sixteen grounds each from seeds that nothing was tuned on
(`--sweep`). All three walk like the robot above that learns its footing. The film
shows a ground picked from six for the difference to be seen; it is not one of the
table. A foot that slides for less than 10 ms is taken for one that settles, unless it
moves faster than 0.3 m/s: on ice a foot shakes to and fro. A foot
that comes down late goes on down at 1 m/s, as fast as the body goes ahead: at the
0.4 m/s of before, the robot that doubts gets over 5 of the same 16 grounds with bumps
of 3 cm, and over 10 where ice follows the slabs that rock. Sixteen grounds are few:
on sixteen others, with the slower foot, it got over 11 with slabs that rock, here
over 4. The robots that doubted their feet and got over were wrong about their tilt by
up to 3.4 degrees, and by up to 1 m about where they were in the end: without eyes
nothing puts that right. The inertial sensor and the joints have noise, biases and
offsets; the switches always tell the truth, no sensor is late, and the robot knows
its own masses and begins at rest where it is told.
[source](../examples/180_g1_own_senses/main.rs)*

![Seen from a camera on a harvesting hand with two fingers and a pair of blades: it comes up to a mandarin between leaves, grips it, cuts its stalk, draws it back, turns to a yellow crate full of mandarins and lets it go there; beside it the depth, and every fruit in a color of its own](media/showcase-mandarin-harvest.gif)

*Pictures to train a harvesting robot with, for a harvest that lasts a few weeks a
year. Nothing in them is a photo: the seed of a take grows the trees and throws the
dice for the sun, the clouds, the ground, the wind and how full the crate is, and the
CPU follows the light as it bounces and shines through the leaves. What is true in a
picture comes with it, on the right: depth and a number for each fruit, and in files
also classes, boxes, how much of each fruit shows, where the stalk is to be cut, and
the poses and openings of the hand at every instant.*

![Twelve such pictures from four seeds, in sun, under clouds and in the evening, over dry grass, earth and a white sheet](media/mandarin-harvest-takes.jpg)

| What a take holds | |
|---|---|
| picks whose hand went through no twig and no other fruit on its way in | 24 of 24, in 12 trees |
| time for a picture of 640 x 360 with 8 paths a pixel | 8 s, on a cloud machine with four cores |
| time for the 110 pictures of a take of 11 s at 10 Hz | about 15 minutes |

*The hand moves along a planned path: there is no arm behind it, so nothing says that
a robot could reach there. Fruits are picked that are easy to come at from the front.
Once gripped, the fruit is fixed to the hand, without friction or force, and the twig
does not spring back when its stalk is cut. Leaves make way for the hand by a rule, not
by a force. In the crate the fruit falls and rolls by the physics engine, and the blue
crate shows the same pile turned around.
[source](../examples/181_mandarin_harvest/main.rs)*

![The same kind of take from a tree that the network has not seen: blue boxes around the mandarins on the tree and in the crate, red crosses where their stalks are to be cut](media/showcase-mandarin-finder.gif)

*What such pictures teach. A network of 2.1 million weights learned from 840 single
pictures of 70 trees, and from nothing else, to box the fruits and to mark where to cut.
It is asked about 12 trees that it has not seen, and about 57 photos of real oranges, of
which it has seen none either. Beside it: taking every orange patch for a fruit.*

| | orange patches | 5 trees | 20 trees | 70 trees |
|---|---|---|---|---|
| rendered pictures of new trees, 2563 fruits: average precision (boxes that overlap by half) | 0.31 | 0.86 | 0.88 | 0.89 |
| photos, 274 oranges: average precision | 0.20 | 0.38 | 0.42 | 0.49 |
| cut points in sight within 1 m, 901: found within 4 pixels | | 65 % | 76 % | 78 % |
| marks that are right | | 84 % | 81 % | 84 % |
| cut points of the fruit to be picked, 83: found | | 96 % | 100 % | 100 % |

*With 70 trees a mark that is right is off by 3.4 mm across the view in the middle of
them and by 18 mm at worst, reckoned with the true depth; the network does not tell
depth. Pictures are 384 x 216. Each column is one training, so small differences between
columns may be chance. In photos it finds half of the oranges and four boxes in ten are
wrong: it splits large fruits into several and overlooks green ones, which it was never
shown. The photos have no cut points, so those are tested on rendered pictures only. The
photos are the oranges of the DeepFruits set and are not in this repository.
[source](../examples/181_mandarin_harvest/find_fruit.py)*

![Seen from the camera on the hand, in rain: blue boxes around the mandarins and red crosses where to cut; the hand comes closer, grips a mandarin, cuts its stalk and puts it into the crate](media/showcase-mandarin-by-eye.gif)

*The hand picks with its color camera alone, here in rain. It is not told
where a fruit is nor how deep a picture is, only where the hand itself is, how large
mandarins are about, and how far it may reach. It looks at the tree, chooses a fruit,
looks again from four places on its way, reckons from all of them where the fruit hangs,
and closes the fingers and blades there. Whether that holds the fruit and cuts the stalk
without cutting the peel is judged by shapes. Every row below is 12 trees that no training
and no tuning has seen, up to four grips each. It hardly ever snows where and when
mandarins are picked: light snow is there as a hard test, not as a usual day.*

| | dry | rain | light snow |
|---|---|---|---|
| orange patches in place of a network, trees 4001 to 4012 | 35 of 46 | | |
| network taught with 70 dry trees, trees 4001 to 4012 | 43 of 47 | 45 of 47 | 37 of 47 |
| the same network, trees 5001 to 5012 | | | 34 of 48 |
| network taught with 24 dry, 23 rainy and 23 snowy trees, trees 5001 to 5012 | 47 of 48 | 46 of 48 | 43 of 48 |

*Rain does not trouble a network that has only seen dry trees. Snow lies on the fruits and
hides where the stalk begins: its marks for the cut are off by 6.0 mm in the middle of
them instead of 3.4 mm, and the blades miss the stalk. With snow among its lessons that
becomes 3.1 mm, for as many pictures and as much time to learn, and dry trees are found
as well as before (average precision 0.89). It is a little worse in photos, 0.48 instead
of 0.49. These are one training each.*

*What is left out here: there is no arm, so nothing says that a robot could reach there, and
no force between fingers and fruit. Of the 136 fruits that the last network picked, the hand
came to 52 past everything; to 75 it went through green twigs thinner than 4 mm, which
would bend but do not here, and to 9 through another fruit or thicker wood, which a real
hand could not. It turned around 44 times before it closed. Rain and snow fall through
the leaves, none lands on the lens, and fruit in the crates has no snow on it. Everything
here is rendered; no real tree has been tried.
[source](../examples/181_mandarin_harvest/pick_by_eye.py)*

![Close beside a mandarin tree: the hand on its arm comes up to a cluster, grips a mandarin and cuts its stalk, the twig and the other fruits sway as it draws back; then from farther off the arm puts it into a crate, first in the sun, then in rain; in a corner what the camera on the hand sees](media/showcase-mandarin-arm.gif)

*The same hand on an arm: an OpenArm v2.0 with its true lengths, joint limits and joint
speeds, 0.44 m from shoulder to wrist, on a deck that drives, lifts and carries the
crate. Before the deck drives up, the joints for the whole way are worked out, to the fruit,
back and into the crate; where they do not exist, the hand comes from another side.*

*Twigs bend like rods of green wood, fruits swing on their stalks, and both press back on
hand and arm. The fingers close until they press with 5 N and hold the fruit by friction
alone. A cut twig springs up as far as beam theory says (3.5 mm in the test). The arm stops
at wood of 4 mm and more, and where a fruit or a twig presses back with more than 5 N. The
program only feels that it touched something, turns back and tries another side or another
fruit.*

| trees 7001 to 7012, not seen before, 4 grips each | dry, twigs that do not bend | dry | rain |
|---|---|---|---|
| picked | 43 of 47 | 45 of 48 | 46 of 48 |
| turned back before it closed the hand | 47 | 34 | 31 |
| of those, because something stopped it | 12 | 10 | 14 |
| pressed hard on something on its way back | 1 | 5 | 7 |

*The first column is the version before, in which the hand went through thin twigs; it found
only three fruits to grip at one tree. Of the five fruits that were lost, three were not
where the program took them to be, one was not cut, with a blade 3.7 mm deep in its peel,
and one was cut but did not get to the crate after the hand ran into a twig. The fingers
squeeze a fruit by about 1.8 mm.*

| trees 7001 to 7006, dry | picked | most that a fruit was squeezed |
|---|---|---|
| as above | 24 of 24 | 1.8 mm |
| twigs half as stiff | 24 of 24 | 1.8 mm |
| twigs about twice as stiff | 24 of 24 | 1.8 mm |
| half the friction on the fingers | 23 of 23 | 2.1 mm |
| fruits three times as soft | 24 of 24 | 7.7 mm |

*How stiff green twigs and fruits are and how well the fingers grip is chosen, not measured,
hence this second table. Mandarin flesh is said to suffer from about 8 mm on, so the softest
fruits come close to that.*

*What is left out here: the arm follows its path exactly, with no weight, motors or
bending, and a touch stops it at once. Twigs do not touch each other, leaves only add
weight, and no twig breaks. The wheels do not slip, and the deck goes sideways as easily as
ahead. The program knows exactly where the hand is. Fruits below about 0.8 m are often out
of reach, as the deck gets no lower, and the program leaves alone what is deep in the tree.
[source](../examples/181_mandarin_harvest/swing.rs)*

![A walk down the aisle of a greenhouse while cherry tomatoes grow from seedlings to the wire; then trusses that turn red from the top down; then the same view in colors by what it is and by part; then as a cloud of points that turns](media/showcase-growing-crop.gif)

*348 cherry tomato plants in a greenhouse, each grown by a model from day to day and then
drawn leaf by leaf: nodes, leaf area and dry weight after the reduced TOMGRO model
([Jones, Kenig and Vallejos 1999](https://doi.org/10.13031/2013.13203)), flowering, ripening
and the growth of every fruit after [de Koning (1994)](https://edepot.wur.nl/205947). Light
and warmth of each day decide how many leaves and fruits there are, how large and how red.
The leaves that are drawn add up to the leaf area that the model counts, to 0.1 %. Every
picture comes with depth, class, plant and part of each pixel, and all of it as points.*

| mean of all plants, seed 7 | day 20 | day 40 | day 60 | day 80 | day 100 | day 120 |
|---|---|---|---|---|---|---|
| nodes | 14.5 | 22.1 | 29.7 | 37.4 | 45.2 | 53.1 |
| leaves on the plant | 14 | 22 | 29 | 25 | 24 | 24 |
| leaf area index | 0.32 | 0.74 | 1.34 | 1.55 | 1.69 | 1.79 |
| fruits on the plant | 0 | 26 | 69 | 111 | 110 | 112 |
| of those, ripe | 0 | 0 | 0 | 11 | 11 | 13 |
| picked, kg on a square meter | 0 | 0 | 0 | 0 | 1.4 | 2.6 |

*Trusses flower at 0.125 a day at 20 °C, though their pace comes from the nodes of the one
model; the other source measured 0.135. Growers take off the leaves below the truss that
turns red, so leaf area stays below that of a crop that keeps them.*

*What is chosen here and not measured: a fruit of 14 g at most, 18 flowers a truss, how
soon they open, that fruits of cherry tomatoes ripen as fast as those of round ones, where
trusses sit, the shape of leaves and the weather. No real crop was compared. What is left
out: water, nutrients, diseases, leaves that touch, wind,
and the glass of the roof, which is not drawn. Nothing can be picked yet.
[source](../examples/182_growing_crop/main.rs)*

![A Unitree G1 on a snowboard: it turns down a slope between trees, jumps over a kicker, turns over backwards once over a second one, lands and rides on](media/showcase-g1-snowboard.gif)

*A G1 with its feet fixed to a snowboard rides 328 m in 36 s: three curves, a
straight jump of 5 m, and a back flip of 13 m and 1.5 s, at up to 17 m/s. The board
cannot be pushed sideways: it is tilted, and then runs in a circle that the robot
leans into. For the flip it bends forward and swings back before the edge, more or
less hard so that it leaves with the planned angular momentum. In the air it tucks
just as much as it needs to come around in time, and it stretches its legs for the
landing. In the hardest one its center of mass loses speed at 6 times gravity.*

| Of 20 runs, pushed aside by 2 to 20 N at the start | |
|---|---|
| fell while landing the flip | 1 |
| fell 47 m after that landing | 1 |
| rode to the end | 18 |

*The GIF shows seconds 16 to 33 of the run without a push. Nothing was learned; the
motions are computed at every step, and only weight, snow, the drag of the air and
the robot's motors move it. The slope and the gains were tuned until that run went
well, and then on other pushes than those in the table (`--sweep`). The run that
fell in the landing had lost most of its turning at the edge. The snow is a
simple model: it gives way like a stiff spring that swallows most of the shock,
lets the board glide along its edges, and holds it across them as hard as it is
tilted. Only the board feels the snow, not hands or knees, and the slope is the
same all across. The robot reads its own state and the shape of the slope from the
simulator, without noise, and some motors reach their limits. A flat spin was tried
too and came only half around.
[source](../examples/177_g1_snowboard/main.rs)*

The searched torque overlays walk much worse. Example 68 holds the v0.3
sustained envelope upright for 3000 ticks / 50 s, turning the commanded way the
whole time (+1.6 / −2.2 rad) without holding its heading target, but **that walk
goes backwards**: the knees bend toward the way the robot faces while the body
travels the other way, because the search that found its torque overlay scored
distance without a direction. Measured along the facing, its 8 s windows are
-0.16 m and -0.22 m. This walk and the next stand on placeholder masses (1 kg a
link, 5 kg the pelvis) and one torque limit for all joints, not on the real G1's.

[`UnitreeG1TorqueOverlay::FORWARD_STRIDE`](../examples/124_g1_forward_stride/main.rs)
walks forwards, straight and without turning: +0.14 to +0.16 m per window,
travel within a mean 0.20 rad of the facing. It holds only under the exact
conditions it was trained in. A constant 1e-6 N·m of extra hip-yaw torque
tips it over, so it cannot yet be steered or stopped. This is a
stability-and-direction claim, not a navigation one. Details:
[docs/G1_LOCOMOTION.md](G1_LOCOMOTION.md).

## Dog and humanoid

![A Unitree G1 presses a button that lowers a gate for a Go2, which trots to a floor plate; posts rise from the water for the G1, which crosses them and opens the last gate for the dog](media/dog-and-humanoid.gif)

*A Go2 and a G1 cross a course that neither can cross alone. The G1's button
lowers the dog's gate; the G1's posts stay above water only while the dog
stands on its plate; the second button lets the dog go on. Each robot only
waits for the course to change. The fingertip came down 10 mm from the middle
of both buttons, and the dog's trunk never tilted more than 1.4 degrees, over
its 5 cm steps included. The robots read their state and the course from the
simulator.
[source](../examples/168_dog_and_humanoid/main.rs)*

The dog's trot is under the same whole-body control as the G1. Beside the
spring trot of example 126, at the speed that one is used for
(`168_go2_trot_comparison`):

| | Spring trot, 0.25 m/s | Whole body, 0.25 m/s | Whole body, 0.5 to 1.0 m/s |
| --- | ---: | ---: | ---: |
| Trunk tilt, deg rms | 3.74 | 0.23 | 0.22 |
| Height ripple, mm rms | 1.37 | 1.49 | 1.86 |
| Speed error, m/s rms | 0.013 | 0.017 | 0.075 |
| Standing foot slip, m/s rms | 0.005 | 0.002 | 0.009 |

The trunk is far steadier, the speed range wider, and the feet slip less. A foot
bears weight from when it touches the ground, not from when it was due to; it
stops over its place before it comes down, and keeps off the edges of steps.

## Logistics across floors

<p align="center">
  <img src="media/warehouse-logistics.gif" alt="Forklift AGV lifting a case off a goods-in stand, carrying it into a lift, riding to the upper floor and setting it down on an outbound stand" width="720">
</p>

**Goods-in to delivery.** A forklift AGV takes a case off a stand, calls the
lift, rides up with the load and sets it down on the floor above. The mast is a
prismatic joint with a position servo and the case is an ordinary dynamic body
throughout: it moves 0.038 m on the tines across the whole carry. The driving is commanded:
the truck's speed is set, sideways too, and its wheels are not modelled.
[source](../examples/123_warehouse_logistics/main.rs) · more lift demos in
[Multi-floor navigation](MULTI_FLOOR_NAVIGATION.md) and
[More demos](#two-trucks-one-lift)

## Forty-AMR warehouse fleet

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/warehouse-fleet.png">
    <img src="media/warehouse-fleet.gif" alt="Forty warehouse AMRs picking and delivering loads, waiting for reserved lanes, charging, and routing around an aisle closure" width="900">
  </picture>
</p>

Example 140 records 40 AMRs under seeded dispatch and non-preemptive RNE
traffic reservations. The 5× replay shows real task, waiting, and charging
states with a temporary aisle closure; the HUD reads the recorded telemetry.
The 240-second run completes 16 deliveries, while the captured 100–220 second
interval increases the delivery counter from 4 to 15. Four robots begin at
chargers, and R36 reaches its assigned charger at 212.3 seconds.

Headless validation checks exact full-state replay, swept robot separation,
rack clearance, bounded translation/rotation/acceleration, and closure
occupancy. A same-seed control without the closure traverses the affected
corridor. The directed planner, dispatcher, and scenario battery model are
local to the example; wheel traction, contact forces, physical pickup,
sensing errors, and hardware operation are not modelled.

```bash
cargo run --release --locked -p warehouse_fleet --example 140_warehouse_fleet
```

[Source and regeneration](../examples/140_warehouse_fleet/README.md) ·
[metadata](media/warehouse-fleet.json).
The scenario was inspired by [WareTwin](https://github.com/WayneChou-bot/WareTwin);
the code, meshes, and media are original.

Physical URDF fleets can use `spawn_urdf_robot_with_owned_collisions` or its
document equivalent with `UrdfSpawnConfig { self_collisions: false, ..Default::default() }`.
Each robot then excludes contacts only within its own generational owner group,
while contacts with other owners or unmarked environment colliders remain
eligible under their independent masks. This avoids assigning one mask bit per
robot, including beyond 32 robots. Native and Rapier implement the pair filter;
MuJoCo binds solid-pair exclusions when compiling the model and rejects
owner-marked sensors. The legacy spawn APIs still use their
shared mask. See [the ownership policy and validation scope](architecture/016_contact_dynamics.md#per-robot-self-collision-exclusion).

## Office AGV delivery

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/showcase-office.png">
    <img src="media/showcase-office.gif" alt="Office AGV taking a tote pushed onto its deck at the dock, waiting at the yield line while an oncoming robot passes, then pushing the tote onto a tray at the desk" width="600">
  </picture>
</p>

The tote is a dynamic body moved only by contact: the dock's pusher slides it
onto the AGV's deck, friction carries it (8 mm of slip), and the AGV's own
pusher slides it onto the tray at the desk. On the way the AGV waits at the
yield line while the oncoming AGV comes through the single-lane section, which
is drawn, not collided with. This was a README front-page showcase until the
Go2 door took its place. [metadata](media/showcase-office.json) ·
[source](../examples/90_showcase_captures/office.rs)

```bash
cargo run --release --locked -p showcase_captures --example 90_showcase_captures -- --capture --environment office
```

## Two trucks, one lift

<p align="center">
  <img src="media/warehouse-relay.gif" alt="An orange forklift takes a case off the goods-in stand, turns round and sets it on a stand inside the lift car; the car carries the case up alone and a blue forklift on the upper floor takes it out, turns round and sets it on the outbound bay" width="600">
</p>

A truck on each floor and the lift as the conveyor between them. The
ground-floor truck sets the case on a stand inside the car and backs out; the
car goes up with only the case; the upper-floor truck forks it out and
delivers it. A light-curtain check holds the doors while anything is in the
doorway, and the case moves 6 mm and 1.5 mm on the two trucks' tines. Driving
and turning are commanded; the wheels are not modelled.
[source](../examples/125_warehouse_relay/main.rs)

## Camera-based localization with visloc-rs

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/triple_demo.png">
    <img src="media/triple_demo.gif" alt="Third-person 3DGS view of a URDF diff-drive robot carrying a stereo camera, the first-person view, and a 2D map with ground truth and the localized trail" width="640">
  </picture>
  <br>
  <sub>A URDF mobile base with a stereo camera drives a U-shaped route through the real-capture Dr Johnson 3DGS interior. Top: third-person view. Bottom-left: first-person (the exported cameras). Bottom-right: the prebuilt COLMAP map, ground truth (black), and the localized trail (red). Stereo + IMU VIO reaches 0.029 m ATE; map matching relocalizes 377/400 frames at 0.058 m.</sub>
</p>

Example 113 runs a deterministic diff-drive episode in a photo-derived 3DGS
interior and exports an EuRoC-format stereo + IMU dataset (cameras at 20 Hz,
IMU at 60 Hz, ground truth, Double-Sphere calibration). The RNE side owns the
scene, the robot, and the sensors; [visloc-rs](https://github.com/rsasaki0109/visloc-rs)
consumes the export for VIO and map-matching relocalization against a map built
from a separate episode.

```bash
cargo run -p drjohnson_euroc_export --example 113_drjohnson_euroc_export -- target/drjohnson_euroc
```

With people walking through the room: `RNE_WALKERS=DIR` adds walkers as
splat actors (sorted with the scene, so they occlude it and are occluded by
it), pacing lines across the route with their gait phase following the
distance walked. `DIR` holds `walker_<i>_phase_<k>.ply`, written by
visloc-rs `ros2/visloc-ros2/gs/walker_splat_plys.py`.
`RNE_WALKER_MODE=ahead` keeps them crossing from side to side just in front
of the robot instead, so they hide much of its view.
`RNE_WALKER_MODE=still` has them stand at the start of their lines for the
whole episode, as people waiting or at a desk while a map is built.
`RNE_START_WAYPOINT=N` starts the route elsewhere for a query episode, and
`RNE_NO_PREVIEW=1` skips the preview images:

```bash
python3 ros2/visloc-ros2/gs/walker_splat_plys.py --out walkers --count 4   # in visloc-rs
RNE_WALKERS=walkers RNE_START_WAYPOINT=2 RNE_NO_PREVIEW=1 \
  cargo run --release -p drjohnson_euroc_export --example 113_drjohnson_euroc_export -- target/drjohnson_people
```

Every export also writes `wheel_odom.tum`: the base's wheel odometry with a 2 % distance
and 3 % turn error, in its own z-up frame (x forward, y left; the body is the IMU turned
-90 degrees about x), which people walking past cannot disturb.

visloc-rs measures its map localization among these walkers in
`docs/dynamic_obstacle_localization.md`.

Details: [navigation integration plan](VISLOC_NAVIGATION_PLAN.md),
[source](../examples/113_drjohnson_euroc_export/main.rs).

## PLATEAU city and sensors

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/plateau-car.png">
    <img src="media/plateau-car.gif" alt="Vehicle driving through an official PLATEAU Sanjo City tile with traffic signals, lanes, and LiDAR overlay" width="800">
  </picture>
  <br>
  <sub>PLATEAU city import: official tile, traffic signals, kinematic vehicles, and sensor overlay.</sub>
</p>

Example 46 imports a bounded official PLATEAU Sanjo City tile once, then renders
both the deterministic 100-actor traffic capture and a bounded, controlled
quadrotor flight through the same detailed streetscape. Example 47 replays the
traffic runtime headlessly. The hero vehicle carries physics-aware LiDAR and
RGB-D sensors with seeded noise, material response, timing, and replayable output.

```bash
cargo run -p plateau_drone_gif --example 46_plateau_drone_gif
cargo run -p traffic_city_replay --example 47_traffic_city_replay
```

Details: [PLATEAU import](PLATEAU_IMPORT.md),
[traffic runtime](TRAFFIC_RUNTIME.md),
[LiDAR](LIDAR_SIMULATION.md), and [camera](CAMERA_SIMULATION.md).

## Go2 learning boundary

The shared `LocomotionPolicy` contract supports seeded Go2/G1 batches,
checkpoints, replay digests, CEM smoke tests, and a Python PPO smoke path.

```bash
cargo run --release -p go2_pure_torque --example 64_go2_pure_torque
cargo run --release -p go2_velocity_terrain --example 65_go2_velocity_terrain
cargo run --release -p locomotion_vectorized --example 66_locomotion_vectorized
```

See [GO2_LOCOMOTION.md](GO2_LOCOMOTION.md) and [ROADMAP.md](ROADMAP.md).

## Manipulation learning

Example 27's `train_clutter.py --smoke` learns bounded IK tracking scales and
gripper speed in a fixed-base friction-grasp episode. It checks reward
improvement, actual grasp, exact observed replay, and failed open-gripper/stopped-arm
controls; placement is reported separately. See the
[RL example](../examples/27_mobile_manipulator_rl/README.md) for setup and the learning scope.

## G1 manipulation and deformables

![A Unitree G1 looks at a table from a good meter away, walks up to it, opens the middle drawer of a unit with its left hand and takes a pink roll of tape out with its right one, then shuts the drawer and opens the top one with the left hand while the right one holds the roll, puts it in and shuts the drawer; insets show the depths and the colors its head camera sees, with the bars and the roll marked in green](media/g1-drawers.gif)

*A G1 walks to a table and moves a roll of tape from the middle drawer to the
top one with both hands, by sight: the insets are its head camera's colors,
green what it took for a bar or the roll, and depths, red where there are none.
The camera has the troubles of a real one: the drawers' clear plastic mostly
gives no depth or that of what is behind it, edges and dark things have holes,
depths err in patches, and every room has other light. Lamps and a window mirror
in the plastic and the table top, and where they are bright the camera sees
white and measures next to no depth. It starts 1.2 to 1.6 m short of where it
works, up to 0.5 m to the side and turned by up to 0.4 rad, finds the bars,
walks up short of the table, looks again and walks the rest to where they are
within reach. Then the left hand hooks its fingers behind a drawer's bar, pulls
and stays there, while the right one takes the roll by its wall between thumb
and fingers. The right hand waits with it beside the drawers while the left one
pushes the drawer shut and opens the one above. A whole-body controller gives
the legs the torques that keep the center of mass over the soles, and the waist
turns the head to what it looks for. The drawers slide freely and the roll is
held by friction alone; nothing is welded. Three boards 2 to 10 mm thick lie in
the way, and three times something shoves its chest with 20 N for 0.15 s (the
red arrow); it is told of neither. It feels its feet land from the torques of
its legs' motors, and stands on a board it meets early. The unit stands up to
0.25 rad askew on the table, which the robot sees by the bars once it is near.
Its motions flow into each other, its knees bend when the hand goes low, and it
stands and walks upright otherwise. In 40 rooms not used in tuning, with the
unit also moved by up to 3 cm nearer or farther and 6 cm to either side, it did
it 40 times, in 30 to 37 s, without trying any part again. A foot slid 0.7 cm at
most after the walk, and it misjudged a place by 0.9 cm at most. Before that,
versions of it did 39 of 40 other rooms three times, and what went wrong was
mended each time. A foot in the air lands up to 30 cm from where it was planned
when the body sways too far. Nothing tells it how its pelvis moves: it estimates
that from an inertial sensor with noise and biases, its joint angles and the
feet that stand, to within 1 degree of tilt and 3.1 cm over a walk; at work the
arms make up for how far the chest is from where it was meant to be, and it
looks at the shut drawers again halfway to tell where it stands. It cannot take
everything: stronger shoves were tried in a few rooms only, and half on a board
it does not stand firmly enough to work, so none lies where it does. How often
the plastic and the edges fail, and how much glares, is a guess, not measured on
a real camera. The robot knows the shapes and the drawers' heights, and the
hands' paths are written by hand, not learned.
[source](../examples/173_g1_drawers/main.rs)*

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/unitree-g1-dex3.png">
    <img src="media/unitree-g1-dex3.gif" alt="Unitree G1 Dex3 two-contact grasp" width="520">
  </picture>
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/unitree-g1-cloth.png">
    <img src="media/unitree-g1-cloth.gif" alt="Unitree G1 Dex3 cloth handling" width="520">
  </picture>
</p>

*These two are older and simpler than the drawers above: the pelvis is fixed, and
once the fingers touch, the cube or the cloth is attached to the palm until the
script releases it. Friction does not hold it.*

```bash
# Roll of tape from one drawer to another
cargo run --release -p g1_drawers --example 173_g1_drawers

# Two-contact Dex3 grasp, lift, carry, and release (then welded to the palm)
cargo run -p unitree_g1_dex3_pick_place --example 42_unitree_g1_dex3_pick_place

# G1 hand handling live XPBD cloth
cargo run --release -p unitree_g1_cloth_handling --example 45_unitree_g1_cloth_handling

# Deterministic cable and cloth rollouts
cargo run -p deformable_cable --example 43_deformable_cable
cargo run -p deformable_cloth --example 44_deformable_cloth
```

## Native motion planning

`rne_planning` is a deterministic, MoveIt-inspired joint-space planning layer
built on the generic `rne_robot` kinematic model and collision checker: planning
scene and SRDF groups, goal and path constraints, a planner registry and
pipeline, PTP/LIN/CIRC motions, RRT-Connect, RRT*, informed RRT*, PRM,
BIT\*-style, CHOMP and STOMP trajectory optimization, hybrid planning, and
request adapters with velocity- and acceleration-limited time parameterization.
No MoveIt or ROS dependency is added to core.

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="media/motion-planning.png">
    <img src="media/motion-planning.gif" alt="The OpenArm v2 7-DOF arm driven by rne_planning: RRT-Connect swings the dark arm and gripper around a red spherical obstacle, leaving a cyan end-effector trail, while straight joint interpolation is blocked" width="820">
  </picture>
  <br>
  <sub>The checked-in RNE-converted <b>OpenArm v2 left arm</b> (7-DOF, GLB meshes), planned by RRT-Connect and rendered by the real wgpu renderer. A collision object blocks straight joint interpolation; the cyan trail traces the collision-free end-effector detour. <a href="../examples/102_motion_planning_media/main.rs">capture source</a> · <a href="architecture/011_joint_motion_planning.md">architecture</a></sub>
</p>

```bash
cargo run -p motion_planning --example 101_motion_planning
cargo run --release -p motion_planning_media --example 102_motion_planning_media
cargo run -p motion_planning_media --example 102_motion_planning_media -- --smoke
```

See [joint-space motion planning](architecture/011_joint_motion_planning.md).

## Native articulated dynamics

`rne_dynamics` is the backend-neutral, deterministic articulated-body dynamics
layer that model-based legged and mobile-manipulation control builds on: spatial
algebra, the composite-rigid-body mass matrix, recursive Newton-Euler inverse
dynamics with gravity and velocity bias, deterministic forward dynamics, the
center of mass, and the center-of-mass Jacobian. Fixed- and floating-base trees
are supported, and the Go2 diagnostics example checks the equation of motion on
a real 18-DoF quadruped.

```bash
cargo run -p dynamics_diagnostics --example 103_dynamics_diagnostics
```

See [articulated-body dynamics](architecture/012_dynamics.md).

## Hard-contact time stepping on fractal terrain

`rne_dynamics::contact_step` advances an articulated model with unilateral
contacts and the exact Coulomb cone, solved per contact with bisection in the
style of RaiSim, and integrates joint PD implicitly so stiff gains stay stable.
`rne_physics::FractalTerrain` generates seeded RaiSim-style height maps. Example
133 drops the Go2 onto such terrain, lets it stand on its four feet with
stand-pose PD only, checks that the contacts carry its weight, and replays the
run to confirm it is bit-for-bit deterministic.

```bash
cargo run -p go2_contact_terrain --example 133_go2_contact_terrain
```

Example 134 trots the Go2 across generated terrain on the same step: an
open-loop diagonal trot on implicit PD inside the Go2's declared actuator effort
limits, covering about 3.5 m in 8 s with roll and pitch under 0.12 rad.

```bash
cargo run -p go2_terrain_trot --example 134_go2_terrain_trot
```

Example 135 drives the Go2 with the feedback trot of `rne_locomotion` over
rougher terrain: it tracks 0.4 m/s, turns 2 rad on command, and is level again
a second after a 150 N lateral push, with example 134's open-loop gait run on
the same course for comparison (it cannot turn and falls after the push).

```bash
cargo run --release -p go2_feedback_trot --example 135_go2_feedback_trot
```

Example 136 batches 32 Go2 terrain episodes — each with its own terrain,
heading, and command — and steps them in parallel with
`VectorizedEpisode::step_parallel`, the raisimGym pattern, checking that the
parallel batch replays the serial one bit for bit.

```bash
cargo run --release -p go2_parallel_rl --example 136_go2_parallel_rl
```

Example 137 builds the Go2 the way the asset loader does and drives it through
the backend-neutral `PhysicsBackend` loop on `rne_physics_native`, the native
backend built on the same step, and on Rapier for comparison. It then drops the
Go2 onto a free crate beside a free tower of boxes, where the robot, the crate,
the tower, and the ground share one contact solve. On both backends it casts a
ray down onto the standing robot's base and a grid of rays onto the terrain.

```bash
cargo run --release -p go2_native_backend --example 137_go2_native_backend
```

Example 138 grips, lifts, and holds 5, 20, and 50 kg cubes with a two-finger
multibody gripper — a palm on a prismatic lift and two pads squeezing with a
constant effort — on the native backend and on Rapier through the same
`PhysicsBackend` loop. Squeezed with a 25 % margin over what friction needs,
every cube rises with the palm; squeezed 35 % short, every cube stays on the
floor. The native run must hold with no slip and no twist and replay bit for
bit.

```bash
cargo run --release -p heavy_grasp --example 138_heavy_grasp
```

Example 138 also supports `--benchmark-json native|rapier|mujoco`, with
MuJoCo behind the optional `mujoco` feature. See the
[heavy-grasp comparison](HEAVY_GRASP_COMPARISON.md) for runtime setup, repeated
measurements, strict task thresholds, and the retained failed cases.

See [hard-contact time stepping](architecture/016_contact_dynamics.md).

## Kick disturbance comparison

<picture>
  <source media="(prefers-reduced-motion: reduce)" srcset="media/kick-comparison.png">
  <img src="media/kick-comparison.gif" alt="An animated human kicks toward a dynamic Go2 and G1 side by side; both recover from the prescribed disturbances labeled above each panel" width="900">
</picture>

*Both panels: the same 40 N·s lateral impulse over 80 ms, 67% above the earlier capture.* Dynamic Go2
(16.087 kg) and G1 (34.134 kg) use declared URDF inertials, attached feet and
bounded joint PD with IMU/COM feedback at 1 kHz. Wider joint stances and
G1 outward-arm feedback keep the targets within the source limits. The controllers react to
observed motion; capture requires upright recovery and exact observed replay.
The CC0 human uses a planted support foot, knee chamber, extension and
retraction. It is a visual actor; the impact is a prescribed body wrench.
This measured lateral simulation does not establish hardware kick resistance
or recovery from every direction.
[Source and regeneration](../examples/139_kick_comparison/README.md) ·
[metadata](media/kick-comparison.json).

A second Go2 capture replaces the prescribed wrench with a simulated kicking
leg derived from the same human: its shoe hits the robot through physics
contact, so the 28 N·s impulse and 1.4 kN peak (10 ms average) are measured,
not declared. A trained-strength kick at 10.5 m/s delivers 79 N·s. It knocks
the Go2 onto its back on a grippy floor (friction 0.9); on the default floor
(0.5) the robot slides about a metre and recovers. The G1 is kicked the same
way through convex hulls of its collision meshes. Its hanging arm takes most
of a nominal kick, and a 10 m/s kick to the hip knocks it over.
[Go2 kicking-leg GIF](media/kick-physical-go2.gif) ·
[harder kick](media/kick-physical-go2-strong.gif) ·
[G1](media/kick-physical-g1.gif) ·
[G1 harder kick](media/kick-physical-g1-strong.gif) ·
[method and limits](../examples/139_kick_comparison/README.md#simulated-kicking-leg).

Example 139 records Go2/G1 recovery under a common 40 N·s, 80 ms lateral
half-sine body wrench at 1 kHz. Dedicated URDF-derived plants use declared
masses/COM/inertias, joint-origin rotations, welded fixed children and complete
foot collision geometry. ForceBased PD respects authored effort caps and
rate-limited joint targets; Go2 adds IMU leg-length feedback and contact-load
stance regulation with hip abduction ±0.45 rad, and G1 uses a ±0.24 rad
stance with COM/DCM/IMU ankle/hip feedback and outward-arm reactions.
Controllers react to current state without reading the impact schedule. Physical recovery and exact observed replay gate capture.

The optional comparison renderer uses a CC0 skinned human with weight
transfer, forward knee flexion and a planted support foot. The human is a
visual actor; its foot does not produce simulated collision impulses.
The measured envelope is lateral recovery, not hardware qualification or
all-direction resistance. The impulse is 67% above the earlier README capture.
The same 40 N·s nominal probe toppled both earlier controllers; the wider-stance controllers
recover without changing mass, inertia, effort ceilings, friction or recovery
thresholds. The G1 hip-attitude gain is 0.5, preserving support margin in the
late-onset and 500 Hz cases where the 1.0-gain prototype fell. G1 recovers
at 32 N·s nominally and falls at 48 N·s. Stronger and directional probes
retain their outcomes rather than define maximum hardware ratings.
All 12 required 40 N·s recovery cases pass with exact observed replay;
the full 18-case report retains both front-impact failures and G1's oblique failure.

```bash
cargo run --release -p kick_comparison --example 139_kick_comparison -- --headless
cargo run --release -p kick_comparison --example 139_kick_comparison -- \
  --validate-recovery --output target/rne-kick-validation
```

The broader validation retains zero-force, rate, onset, reverse-direction,
matched feedback-ablation and front/oblique limit cases with exact replay.
A feedback-off case can still recover through joint PD and its stance; both
plants are measured against a matched zero-force baseline. GIF encoding
requires the complete report with all 12 required cases passing.
Successful recovery at both rates does not establish
full-trajectory numerical convergence.
`--physical-kick` replaces the prescribed wrench for the Go2 with a simulated
kicking leg derived from the rendered human (bone lengths, hip-abduction axis,
shoe box and trouser radii), Dempster/Winter segment masses for an assumed
70 kg adult, and torque caps of 120-200 N·m. The shoe reaches the robot
through physics contact. The nominal kick arrives at 5.2 m/s and delivers a
measured 28 N·s normal impulse with a 1.4 kN peak averaged over 10 ms, and the
Go2 recovers. An extension-speed sweep from 2.0 to 7.0 m/s shoe speed recovers
in every case with exact replay. `--strength 2 --kick-speed 3.5
--follow-through 0.3` reaches the roughly 10 m/s of trained front kicks. On
the default floor it slides the Go2 about a metre. With `--floor-friction 0.9`
it flips the robot onto its back. `--robot g1` kicks the G1 with the mid kick,
through convex hulls of its collision meshes. Its hanging left arm takes most
of a nominal kick, which it recovers from. A 10 m/s trained-strength kick to
the hip knocks it over. The kicker's torso is kinematic and the contact is
rigid; see
[the method and limits](../examples/139_kick_comparison/README.md#simulated-kicking-leg).

```bash
cargo run --release -p kick_comparison --example 139_kick_comparison -- \
  --physical-kick --render --output target/rne-kick-physical
```

The separate `--observation-probe` diagnostic measures sampled, delayed and
deterministically perturbed synthetic state estimates. It keeps physics and
outer-control evaluation at 1 kHz, reads only arrived DataBus frames, and retains
failed settlement and recovery cases. These are declared sensitivity bounds,
not measured hardware sensor specifications. The inner position PD continues
to use instantaneous simulated joints; the probe does not qualify a new GIF.
In the fixed-seed eight-profile matrix, Go2 recovered in all eight conditions.
G1 recovered in five and fell in the 5 ms latency, 20 ms latency and bounded-error
conditions. Both plants' combined zero-input baselines stayed upright. All 16
plant and observation/control recordings matched fresh replay. These outcomes
do not establish a monotone latency/error tolerance or hardware robustness.
The source-bound results are retained in
[the observation study](media/kick-observation-study.json).

```bash
cargo run --release -p kick_comparison --example 139_kick_comparison -- \
  --observation-probe --output target/rne-kick-observations
```

See [capture, physical models, validation, and regeneration](../examples/139_kick_comparison/README.md).

The separate `--g1-observation-diagnosis` mode pairs four G1 observation
profiles with zero input and the unchanged 40 N·s wrench. It streams every
control tick, including settlement, with arrived estimates, evaluator-only
truth and original bounded joint decisions. Fresh replay and logging-on/off
comparisons check that the diagnostic itself does not alter behavior. Matched
zero-input cases distinguish standing instability from a kick-dependent
failure without changing the controller or recovery predicate.

```bash
cargo run --locked --release -p kick_comparison --example 139_kick_comparison -- \
  --g1-observation-diagnosis --output target/rne-g1-observation-diagnosis
```

All four matched zero-input cases recover; the same 40 N·s wrench reproduces
the three delayed/bounded-error falls while the ideal reference recovers.
See the [complete diagnostic evidence](media/g1-observation-diagnosis.json)
for the eight measured outcomes and replay/compatibility proofs.

`--g1-orientation-age-experiment` adds an explicit comparison between raw
feedback and orientation projected from an arrived frame's capture age and
world gyro. Its 16 cases hold gains, physics and recovery criteria fixed.
Zero-age feedback is unchanged; all other channels retain captured values.
The primary test is recovery under 5 ms delay and the same 40 N·s wrench.
All failed cases remain in this headless experiment's evidence, which is
separate from public GIF qualification.

```bash
cargo run --locked --release -p kick_comparison --example 139_kick_comparison -- \
  --g1-orientation-age-experiment --output target/rne-g1-orientation-age
```

In the complete fixed-seed matrix, projection restores full-predicate recovery
for the 5 ms delayed 40 N·s kick, reducing peak tilt from 1.638381 to
0.309082 rad. The 20 ms delayed and bounded-error kicks still fail, while all
eight zero-input runs recover. Default feedback remains raw. See the
[16 measured outcomes and source-bound proofs](media/g1-orientation-age-experiment.json)
for the full comparison and literal replay scope.

`--g1-lateral-gyro-experiment` compares that orientation policy with a fixed
5 ms EMA on positive-age world gyro X. Orientation still uses the original
captured gyro; capture spacing drives EMA updates. Held/missing frames leave
history unchanged, and zero-age payloads retain their original bits. Its
16 cases keep plant, gains, actuator caps and recovery criteria fixed.

```bash
cargo run --locked --release -p kick_comparison --example 139_kick_comparison -- \
  --g1-lateral-gyro-experiment --output target/rne-g1-lateral-gyro
```

The primary gate is complete recovery under 20 ms delay and 40 N·s, together
with preserved standing, 5 ms recovery, replay and compatibility. Failed
settlement/recovery remain outcomes. Default feedback remains raw; the
candidate stays opt-in and cannot qualify public GIF evidence. The study
does not establish hardware reliability. See the
[method and selectors](../examples/139_kick_comparison/README.md#fixed-lateral-gyro-experiment).

The completed matrix fails candidate advancement: the 20 ms kicked case still
falls, and the EMA loses the earlier 5 ms kicked recovery (peak tilt
0.309082 -> 1.638850 rad). All eight zero-input runs recover, with zero-age
equality and the bounded-error negative control preserved. Replay and
compatibility checks pass independently of these failed recovery outcomes.
The candidate is not promoted; see the
[16 measured outcomes and compact proofs](media/g1-lateral-gyro-experiment.json).

Example 139 also offers private completed-motor evidence without changing its
controllers or public GIF:

```bash
cargo run --locked --release -p kick_comparison --example 139_kick_comparison \
  --features position-motor-diagnostics -- --headless --g1-lateral-gyro-experiment \
  --motor-effort-diagnostics --output target/rne-g1-motor-effort
```

The default-off feature is forwarded through AI to the Rapier backend. Separate
motor JSONL/report data contain signed impulse, actual solver-time interval means,
effective ceilings, availability/coverage, and FINAL positive-finite-bound
exposure. Three fresh worlds retain existing replay/outcomes and compare readback
ON repeats against a backend-OFF legacy comparison. All 23 G1 joints are reported
in fixed consumer windows; high slice-bound occupancy is distinct from an
interval-mean torque peak and does not identify hardware saturation or a fall
cause. Diagnostics are headless-only and rejected by render/encoder admission.

The 16 fixed cases/48 fresh worlds retain 11 recoveries and five failed outcomes;
this adds observation, not a new recovery policy. All 23 joint records are
available and full-step-qualified in the 131,200 first-ON rows, with measured
zeros retained. See [all cases/joints and source-bound proofs](media/g1-motor-effort-diagnostics.json)
and [method and output scope](../examples/139_kick_comparison/README.md#completed-position-motor-diagnostics).

## Contact and motor stage collection

Example 142 records one unchanged held-grasp Rapier case from example 138 at
500 Hz. It retains all 1250 settle/lift/hold steps, native row and velocity
words, ordered solver boundaries, exact native entity checkpoints and ECS words.

```bash
cargo run --locked --release -p contact_motor_stages \
  --example 142_contact_motor_stages -- \
  --mass-kg 5 --observer on --label baseline-m5-on \
  --output /tmp/baseline-m5-on.jsonl.gz
```

All flags are mandatory and existing output is never overwritten. Choose mass
`5`, `20` or `50` and observer `on` or `off`. The final `collection: ok` means
the stream completed and gzip finalized; physical acceptance, replay and motor
accuracy require separate assessment. See the
[record layout and failure contract](../examples/142_contact_motor_stages/README.md).
The first fixed eighteen-world collection completed, but its frozen palm-only
numerical reader rejects additional native finger rows. This failed qualification
and both late metadata repairs are retained in the
[study evidence](evidence/contact-motor-stages/README.md); collection is not a
contact-reopening or solver-improvement result.

The [generation 5 cohort](evidence/contact-motor-stages-generation5/README.md)
preregisters palm and both zero-authority finger roles before eighteen new runs.
Captured-state replay and source-ordered normal/zero arithmetic pass all six
build/mass profiles. The historical failed gates, rejected candidate and scalar
0/4 accuracy result remain unchanged. Its six whole derived detail streams are
retained outside Git; public download verification is pending upload credentials.
All eighteen compressed streams reproduce the original raw checksums, allowing
the exact approved TAR to be reconstructed under persistent storage.

A separate [baseline coupled-contact diagnostic](evidence/coupled-contact-v1/README.md)
uses nine new processes: 5/20/50 kg, each ON/fresh ON/OFF, with unchanged
example-142 defaults. All original exits and the one frozen reader exit are
zero; captured-state replay and source-domain checks cover all three internal
motor rows, including the zero-cap finger pair. It retains 135,000 motor visits,
45,000 rebuilt diagonals and 270,000 contact-row intervals. No strict reopening
is counted; contact stages change defects that are already nonzero. This is no
accuracy, convergence or historical example-138 cause claim. The complete
external archive is locally verified; the proposed download location is pending
upload authentication recovery and public byte verification; publication has
already been approved. Collection commands above
are individual examples, not permission to rerun the completed cohort.

## Isolated position-motor calibration

Example 141 compares a contact-free one-DOF sphere motor with an independent
first-slice fixed point. The fixed 24 conditions use the unchanged G1 gain pairs,
small signed/zero targets, one/32 small steps, and one/two PGS passes. Each condition
executes two fresh readback-ON worlds and one OFF world for exact replay checks.

```bash
cargo run --locked --release -p position_motor_calibration \
  --example 141_position_motor_calibration -- \
  --output target/position-motor-calibration.json --require-calibration
```

The command retains every condition before returning a failing exit if the
predeclared numerical requirement is unmet. Collection completeness, exact replay
and calibration accuracy have separate outcomes. Existing output is never
overwritten. Checking the retained report executes no new worlds:

```bash
cargo run --locked -p position_motor_calibration \
  --example 141_position_motor_calibration -- \
  --verify-report docs/media/position-motor-calibration-inactive-limit-source.json
```

See [the fixed protocol and output contract](../examples/141_position_motor_calibration/README.md)
and [all current-source conditions](media/position-motor-calibration-inactive-limit-source.json). The retained
run completes 72/72 worlds with exact ON/fresh/OFF state replay and 8/8 motionless
zero targets. Its four primary N32/PGS1 nonzero conditions all fail the predeclared
accuracy requirement; `--require-calibration` therefore exits 2. Loaded-report
verification exits 0 while printing `primary_calibration=FAIL`. This fixture changes
no production solver or control settings and makes no kick-recovery or hardware claim.

Example 143 separately records actual motor-construction inputs and the velocity
used immediately before coordinate integration. Six fixed sign/ON/fresh/OFF
processes pass captured-state replay and 128 construction plus 128 coordinate
checks. Final writeback velocity remains distinct from integration input;
these diagnostics do not turn the scalar accuracy failure into a pass.
See [the collector and fixed fixture](../examples/143_motor_construction/README.md)
and [whole retained data and provenance](evidence/motor-construction-v1/README.md).

A separate external visitation study derived from example 143 compares public
PGS/stabilization counts 1/2, 1/0 and 3/0 in eighteen fixed sign/ON/fresh/OFF
processes. All original exits and the one frozen audit pass, with exact captured
replay and 384 constructor, 384 coordinate and 896 motor-visit checks without
arithmetic exclusions. Both first-slice discriminators remain inconclusive.
For the positive target at the last slice, the 1/2 profile integrates at
0.0243901238 rad/s and writes back 0.0312500075 rad/s. The 1/0 profile preserves
the captured coordinate with both velocities at 0.0243901238 rad/s; the 3/0
profile changes the coordinate endpoint and has both velocities at 0.0312500075
rad/s. This external prototype adds no workspace CLI or production setting.
See [the whole retained study](evidence/motor-visit-placement-v1/README.md).

A separate external physical diagnostic uses two source-copy builds and twenty
fixed contact-free ForceBased inertia/time/cap conditions. All 120 original
processes and the one frozen reader complete with source/state fidelity checks
passing. Inactive-cap cases meet the independently declared nominal-SI allowances
in 0/8 baseline and 8/8 candidate cases; saturated and zero controls meet them in
both builds. These are one-interval diagnostics with integration/final velocity
kept distinct, not a new workspace example or production setting. The earlier
global inverse-(w+g) rejection and four-primary calibration failure are unchanged.
See [the full physical diagnostic](evidence/motor-physical20-v1/README.md).

The scalar 0/4 failure and rejected inverse-diagonal candidate remain unchanged;
these observations establish no motor-accuracy or hardware improvement.

The schema-2 reports use postcard 1.1.3. The
[original schema-1 report](media/position-motor-calibration-bincode-generation-1.json)
and [codec migration receipt](media/position-motor-calibration-codec-migration.json)
retain the failed results from both 72-world generations. Exposed IEEE state and
ordered telemetry match exactly; the current verifier rejects old schemas and
stale source bindings. The migration adds no dependency-policy exception.

The [rejected inverse-diagonal experiment](evidence/position-motor-diagonal-experiment/README.md)
adds a separate historical 72-world report: its four primary calibration cases
pass, but example 138's Rapier grasp numbers change and fail the preregistered
compatibility gate. All candidate code is rolled back, and a new release run
restores examples 133–138's complete physical outputs. This historical report
has a different source binding and is intentionally rejected by the current
example 141 verifier. Its rejected admission and the default calibration FAIL
remain unchanged; no G1 or hardware recovery is established.

Strict vendored Rapier lint cleanup later changes lifetime spelling, a malformed
documentation link and ineffective annotations in two selected source files. The
[original schema-2 report](media/position-motor-calibration.json) remains
byte-identical historical evidence. A new fixed 72-world current-source run
allows only those two source hashes to differ and requires every other report
byte to match; CI verifies this new report through the unchanged verifier.
See the [source-transition and strict validation receipts](evidence/rapier-strict-validation/README.md).

## G1 sim2sim: pretrained walking policy

![A Unitree G1 walks a 0.6 m circle in RNE; its pelvis path in blue lies on MuJoCo's in orange](media/g1-sim2sim.gif)

unitree_rl_gym's pretrained G1 walking policy (an LSTM actor trained in Isaac
Gym) runs on RNE's Rapier backend with Unitree's MuJoCo deployment loop: PD
torque every 2 ms clamped to the URDF effort limits, policy at 50 Hz. The
weights are a float32 blob copied out of the TorchScript archive without
executing it, and the Rust policy reproduces MuJoCo's actions within 1e-4.
Across 0.5, 0, 0.3 + 0.5 rad/s and 0.8 m/s commands, RNE's forward speed is
within 0.02 m/s of MuJoCo's, its turn rate within 0.011 rad/s and its mean
pelvis height within 2 mm. Armature, joint friction and floor friction change
forward speed by at most 0.011 m/s. Four inertia-less sensor frames that RNE's
importer weighted at 1 kg each made the first port crouch 19 mm low; the
12-DoF model now merges its fixed upper body into the pelvis, as the MJCF
does, and is pinned at 32.107 kg. One G1 runs at 11.7× real time with four
solver iterations and 25.6× with one; MuJoCo steps the same model at 23.6× in
`mj_step` alone in the same session. Skipping the zero columns of each leg's Jacobian in Rapier's
mass-matrix rebuild, in nalgebra's exact arithmetic order, made the default
step 1.5× faster with byte-identical walk records. `--throughput` runs one to
eight walkers on threads; four walkers reach 45–107 simulated seconds per wall
second on four cores, against MuJoCo's 95. The walker lets Rapier own its link
poses and synchronizes only the joint motors between policy steps, which
removed the rounding of the ECS round trip and moved walking metrics by at
most 0.025 m/s.
`--robot h1` runs unitree_rl_gym's H1 policy on the H1, whose feet are convex
hulls of its ankle meshes: no fall, pelvis height within 2 mm, and forward
speed 0.02–0.05 m/s above MuJoCo's at every command.
`--robustness` pushes the walking robot at 20 forces, four directions and
eight gait phases and lowers the floor friction, and `mujoco_robustness.py`
repeats every trial in MuJoCo. 94.5% of the G1's 640 push trials and 92.8% of
the H1's end the same way on both engines, and the G1's fall forces agree
within 1% forward and left. Most disagreements are MuJoCo's legs colliding
with each other after a push, which its MJCF allows and RNE's walking models
do not: with that switched off in MuJoCo, agreement rises to 94.8% and 95.2%.
`--self-collision` lets RNE's links collide too, except a link and its parent
as in MJCF: the G1's right push then topples it at 300 N against MuJoCo's
283 N (500 N without), and agreement with MuJoCo as shipped rises to 95.6%
and 94.4%.
`--train-residual` trains a push-recovery correction for the policy with
evolution strategies; a residual trained in RNE also reduces falls in MuJoCo,
and one trained in MuJoCo in RNE. Training simulates 73 s per wall second on
four cores against MuJoCo's 63 in alternating rounds, after hull bounding
boxes by hill climbing, hulls built once, walker resets that replay a new
walker bit for bit and the leaner synchronization above.
`--residual-model mlp` trains a 1,408-parameter MLP on tilt, spin, joint
state and gait phase instead, with penalties that keep the undisturbed walk
and its speed. Over three seeds and 20 generations, MLPs trained in RNE cut
the 640-push sweep's falls from 366 to 294 on average in RNE and from 345 to
291 in MuJoCo. MLPs trained in MuJoCo reached 321 and 315, and RNE's runs
took 10% less time.
The browser playground's Physics walking mode runs the same G1 policy and
physics as WebAssembly in real time: in headless Chromium without a GPU the
real-time factor held 0.99–1.01 with physics and policy using under a third of
each simulated second.

```bash
cargo run --release -p g1_sim2sim --example 144_g1_sim2sim
cargo run --release -p g1_sim2sim --example 144_g1_sim2sim -- --timing
cargo run --release -p g1_sim2sim --example 144_g1_sim2sim -- --throughput
cargo run --release -p g1_sim2sim --example 144_g1_sim2sim -- --robustness
cargo run --release -p g1_sim2sim --example 144_g1_sim2sim -- --robustness --self-collision
```

See [the method, results and limits](../examples/144_g1_sim2sim/README.md) and
[the browser mode](../web/rne_web_viewer/README.md#physics-walking).

## Pretrained models on the CPU: depth from RNE renders

![Depth Anything V2 Small on RNE renders: RNE's exact depth beside the float32 and int8 models' aligned depth](media/onnx-depth-eval.png)

`tools/onnx_eval` fetches pretrained ONNX models pinned by revision and
SHA-256, runs them on the CPU with tract, and scores them against what RNE
knows exactly. Depth Anything V2 Small, on eight renders of a warehouse corner
at 518 px, reaches AbsRel 0.017 and δ1 0.997 after the usual scale-and-shift
alignment. The publisher's int8 quantizations are 3.6× smaller (27 MB against
99 MB) and stay within about 1% of float32, but on x86 tract runs them slower:
3.3 s against 3.0 s on one thread, and 2.4 s against 1.3 s on four. RNE's
ground truth also shows where the model is wrong: every variant pulls a flat
roller shutter out of its wall. The same runtime runs the G1 walking policy
rebuilt as a standard ONNX graph: its actions match MuJoCo's recording within
8.3e-7 at 14–23 µs per step. The tool keeps its own lockfile outside the
workspace because tract would add twelve duplicated crate names.

```bash
python3 tools/onnx_eval/fetch_models.py
cargo run --release --manifest-path tools/onnx_eval/Cargo.toml -- --threads 4
```

See [the method, results and limits](../tools/onnx_eval/README.md).

## Native legged walking templates

`rne_legged` is the deterministic, backend-free template layer for legged
walking: the Linear Inverted Pendulum Model, Divergent Component of Motion and
capture point, closed-form capture-point foot placement, Kajita-style ZMP
preview control, footstep plans with smooth double-support transitions, and a
full center-of-mass walking pattern. It turns a footstep request into a
replayable trajectory without a physics backend or renderer.

```bash
cargo run -p legged_pattern --example 104_legged_pattern
```

See [legged walking templates](architecture/013_legged_templates.md).

The same crate adds a classical **centroidal layer** for dynamic maneuvers: a
single-rigid-body contact-force distribution with a Coulomb friction cone,
Raibert foot placement, and a minimal-jerk swing trajectory, following the
open-source `cajun` and `go2-convex-mpc` centroidal controllers. This is the
reduced-order abstraction a push-off / flight / landing controller needs.

## Native whole-body control

`rne_wbc` realizes task-space objectives as joint torques on a floating-base
articulated model: a deterministic weighted inverse-dynamics solve over joint
accelerations and contact wrenches, with the floating-base equations of motion
and contact no-slip rows, friction-cone projection, and torque recovery from
`rne_dynamics`. The Go2 example supports the exact body weight through four foot
contacts with a base-residual below `1e-8`.

```bash
cargo run -p whole_body_control --example 105_whole_body_control
```

See [whole-body control](architecture/014_whole_body_control.md).

## Native optimal control

`rne_oc` is the native Crocoddyl-style layer for generating agile maneuvers:
a discrete shooting problem solved by **DDP** with Levenberg-Marquardt
regularization and a backtracking line search, central-difference dynamics
derivatives, quadratic running/terminal costs, and an `ArticulatedDynamics`
adapter that integrates `rne_dynamics` forward dynamics. A pendulum swings up
from hanging to upright under the solver, deterministically and without any
external optimal-control library.

See [native optimal control](architecture/015_native_optimal_control.md).

Example 109 plans a Go2 **crouch–push–flight jump** with the FDDP solver and
executes it with the whole-body controller.

<p align="center">
    <source media="(prefers-reduced-motion: reduce)" srcset="media/go2-jump.png">
    <img src="media/go2-jump.gif" alt="A Unitree Go2 crouches, pushes off, leaves the ground, and lands upright" width="460">
  <br>
  <sub>Crouch–push–flight jump planned by the native FDDP solver on the same 16.087 kg Go2 it runs on, executed by the whole-body controller with torque feed-forward and low-gain tracking. The body rises 0.140 m, the feet clear 100 mm, the peak lean is 0.45 rad, and it lands upright (settled tilt 0.007 rad). Every joint is held to the URDF's torque and speed limits, the calves to 15.7 rad/s. The controller does not keep the plan's timing: the feet leave the ground ten nodes before the planned takeoff. <a href="../examples/109_go2_jump_sim/main.rs">source</a></sub>
</p>

```bash
cargo run --release -p go2_jump_sim --example 109_go2_jump_sim -- --wbc-stance
```
