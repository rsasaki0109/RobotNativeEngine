# Legged robot simulator

A browser page, on Pages at
<https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/>, with a Unitree
Go2 on slopes, steps, stairs and bumps. It walks with RNE's feedback trot in
RNE's own contact physics. You drive it, push it, change its gait and the
ground, and see where it falls. In a house and on a field without walls it finds its own way with a LiDAR.
With an arm on its back it fetches things from the floor. Or your own program walks it or finds the way, from its sensors alone. Nothing is installed or downloaded at run time.

## What runs

One WebAssembly module, `sim/` (Rust), steps the robot in a worker
(`worker.js`); the page (`app.js`, three.js) draws it and passes on the controls. In Node, 10 s of walking take
about 0.3 s.

- **Physics:** `rne_locomotion`'s `QuadrupedTerrainSim` at 500 Hz: the Go2's
  articulated body (16.087 kg) with hard contacts and an exact friction cone.
  The robot moves only by its 12 joint motors, within their torque limits, and
  holds the ground only by friction. Its body, hips and thighs touch the ground
  too, so it can lie on it after a fall.
- **Gait:** `rne_locomotion`'s `TrotController::update_on_seen_ground`. Diagonal pairs
  of legs step in turn, and each foot lands where it catches the difference between
  the speed asked for and the speed measured. The body leans with the slope its feet
  have found, a foot that meets the ground early stands there, and one that
  finds none reaches down for it. Pushed while it stands, it steps. It lands beside an edge instead of on
  it, up to 10 cm ahead or behind, keeps to that place when its speed changes, and lifts its feet over the highest
  ground on their way.
- **What the gait knows** (`sim/src/sight.rs`): only what the robot's sensors tell, with their noise. Its speed and
  lean come from the legs and the IMU (`odometry.rs`). The LiDAR's points near the feet make a map of
  heights in 4 cm cells that moves along with the body, and each twentieth of a second of points is laid on it,
  since a foot that slips takes the odometry along. Walls do not count for that: from another height other
  points of them are seen. Just after landing a foot may still slide, and does not count for the speed. Whether a foot is loaded is the contacts' own word. The page
  can switch the look at the ground off.
- **Courses** (`sim/src/course.rs`): 20 × 8 m height fields, sampled every 4 cm,
  so a riser slopes over 4 cm. The robot starts 15 m from the finish. The bumps
  have 20 shapes to choose from. The house has rooms on two floors, joined by five
  stairs and by a ramp, and boxes that stand elsewhere for each of 20 seeds. The field has a bank and a
  gully right across it with sides of 45°, each with one gentle way of 8 to 20° (the level), ten rocks, five trees, bumps of 5 cm and
  a low hedge around it. Its seed moves all but the hedge.
- **Falls:** it has fallen when it leans more than 57° or its body is less than
  12 cm above the ground. Its joints then go limp until you let it [get up](#getting-up).

The same settings give the same run. The page keeps the course, its difficulty
and the friction in its address, so a link opens the same course.

## What the built-in gait can do

How many of twelve starts, up to 30 cm apart, reach the finish without a fall in
1.5 times what the speed would need, with the usual gait and a friction of 0.8. After the slash, without
looking at the ground:

| Course | 0.3 m/s | 0.5 m/s | 0.7 m/s | 0.9 m/s |
| --- | --- | --- | --- | --- |
| Bumps, 14 cm (the highest) | 12 / 12 | 12 / 12 | 12 / 12 | 12 / 12 |
| Slope, 20° (the steepest) | 12 / 12 | 12 / 12 | 12 / 12 | 12 / 12 |
| Steps, 8 cm | 12 / 12 | 12 / 12 | 12 / 12 | 12 / 12 |
| Stairs, 8 cm | 12 / 12 | 12 / 12 | 12 / 12 | 12 / 11 |
| Steps, 10 cm | 12 / 0 | 12 / 5 | 12 / 1 | 11 / 2 |
| Stairs, 10 cm | 12 / 1 | 12 / 10 | 12 / 3 | 11 / 2 |
| Steps, 12 cm (the highest) | 12 / 0 | 12 / 0 | 12 / 0 | 12 / 0 |
| Stairs, 12 cm (the highest) | 11 / 0 | 11 / 0 | 12 / 0 | 10 / 0 |

Of 96 other starts on the stairs of 12 cm it walks 88, 92 and 90 to the finish at 0.3, 0.5 and 0.7 m/s, and of 96 it
walks 76 at 0.9. There it also falls now and then on 10 cm, in 3 of 192 runs on the steps and the stairs. It falls mostly on the
way up, when a foot stands on an edge and slips off.
At 1 m/s it went up the slope of 20° in 47 of 48 runs.

It lifts its feet 10 cm, and higher over steps it sees. At 0.5 m/s it withstood
pushes of 15 N·s from the side (0.1 s long) from each of five starts, and from two of them 20; standing, it fell at 20.

## Getting up

After a fall it gets up by its own 12 motors, within their torque limits, and by its IMU, joints and foot forces
alone (`sim/src/get_up.rs`):

1. It folds its legs and waits until it lies still.
2. If it does not lie on its belly, it rolls over the side it leans to: the legs swing over the body, press on the
   ground behind its back and turn it over in under two seconds. The poses were found by a search in the simulation.
   With the arm on, it holds that out before its head meanwhile: folded on the back it would be in the legs' way, and the robot got up at
   the first attempt in only 6 of 48 falls. So it does in all 48.
3. It pushes itself up, on a slope of more than 11 degrees with its feet downhill of the middle to keep the weight above them, and counts as standing when it is upright and its feet carry its weight.

If that fails it tries again, over the other side. If it leaned too far as it pushed itself up, on the side of a bank, it stretches
the legs downhill the next time, so that its body leans up to 23 degrees less than the ground. After five tries the simulator sets it on its
feet, and the page says so. On the field that is where the ground is about level, if there is such a place within 60 cm,
and the body leans as the ground there does. Set down level instead on the sides of the bank and the gully, it had only a foot or two on the ground, and fell at once in 81 of 300 trials; now in 4.

The legs could pass through each other and through the body here, as the robot does not touch itself. So the motion was chosen
to keep them apart: between the middle lines of two legs, or of a leg and the body's box, there are always at least 3.5 cm (a test
holds it to that). Only as it folds its legs out of the pose it fell in may they cross.

**Throw it down** on the page drops it limp from 45 cm, turned any way. How often it then got up by itself:

| Where, 100 throws each | Up by itself | Still up 2 s later | Time |
| --- | --- | --- | --- |
| level ground | 100 | 100 | 4.5 s |
| level ground, slippery (friction 0.25) | 100 | 100 | 4.5 s |
| bumps of 14 cm | 100 | 100 | 4.6 s |
| slope of 12° | 100 | 100 | 5.6 s |
| slope of 20° | 100 | 100 | 5.4 s |
| stairs of 8 cm | 100 | 100 | 5.0 s |
| stairs of 12 cm | 92 | 97 | 6.8 s |
| beside a wall in the house | 99 | 100 | 5.1 s |
| beside a box in the house | 99 | 99 | 4.8 s |

The second count includes the throws after which it was set on its feet. The longest took 15 s.

It has no map of the ground when it stands up, and looks around while it stands. Sent straight off in any direction from
the middle of the stairs, it can fall again.

Looking costs little: a second of walking takes about 0.03 s to compute, against 0.01 s without the LiDAR. Only rays
that can end near the feet are cast.

## Finding its own way

In the house and on the field, click the ground or the map and the robot walks there, or let it go to the
far room upstairs or beyond the bank and the gully. Click several places and it goes on a round, see [below](#a-round-and-falls). Nobody tells it where it is or what the house looks like.

- **Sensors** (`sim/src/lidar.rs`): a Livox Mid-360's scan pattern from `rne_sensor`, on the back
  and tilted 25° forward to see the ground ahead of the feet. A third of the sensor's points
  are cast, one by one while the body sways, with 1 cm of noise. The IMU, joints and foot forces
  are those your own gait gets.
- **Where it is** (`odometry.rs`, `nav.rs`): the legs' and the IMU's speed, added up. The lean
  comes from the gyro, corrected where gravity and the legs' speed disagree. The walls,
  1 to 1.7 m above the floor, put that right (`walls.rs`): it keeps a piece of their faces every 10 cm, each where
  it was first seen, averaged over its first looks to a few millimetres, and moves what it sees now onto them. So errors do not add up on a
  long way, and back where it was it is within 1 cm of there. Twice through the house and back, 16 times, it was
  off by 1 cm on average and by 5 cm at most.
- **The ground:** a map of heights in 5 cm cells. Each frame is laid on what was mapped before.
- **The way:** `rne_nav`'s costmap and planner, once a second. A rise of more than 11 cm
  within 20 cm is an obstacle, and what it has not seen yet is worth a try. Over steps it goes at
  most 0.4 m/s. Its middle keeps 27 cm from walls. In the house, if it has found no way for a second it goes as near as 22 cm,
  at 0.25 m/s: the map blurs a wall by a cell, which may close a narrow way that it came through. If there is still none it
  forgets the map further off and looks once more before it gives up.

- **What moves** (`movers.rs`): a group of points that stands apart, is no larger than a person and
  is seen to move. It is kept off the map, which also forgets what is no longer there. What has not moved for a second
  is a part of the house, but if it stands within a metre of the robot's way only after eight: someone may have stopped there to let it pass. The way goes around it
  and where it will be in a second. The robot slows or stops for what would come within 70 cm in
  the next two seconds, and waits rather than walk more than 3 m further. On stairs of more than 8 cm it always waits.

It keeps to its path unless another one is clearly better, so that it does not swerve before the stairs.

From the start to the far room upstairs, with other arrangements of the boxes and other starts, at 0.5 and at 1 m/s:

| Stairs | Arrived without a fall | Mean time, 0.5 · 1 m/s |
| --- | --- | --- |
| 2 cm | 16/16 · 16/16 | 39 · 22 s |
| 6 cm | 16/16 · 16/16 | 40 · 25 s |
| 8 cm | 24/24 · 48/48 | 41 · 26 s |
| 10 cm | 48/48 · 48/48 | 41 · 26 s |
| 12 cm | 120/120 · 118/120, by the ramp | 53 · 36 s |

In one of the runs that failed it fell, in the other it took a way for closed and gave up.
It climbs stairs up to 10 cm, and takes the ramp instead of those of 12 cm. By the stairs it would be there in 41 and 27 s,
but it fell in 6 of 240 such runs, against 1 of 240 by the ramp.
It stops about 15 cm from the goal, where it takes itself to be there. With your own gait connected,
navigation steers that one instead. The simulation runs 3 to 5 times as fast as real time
here in Node, against about 25 to 30 times on the other courses.

### Without walls

On the field there is next to nothing at the height of the walls it matches in the house. When it sees walls in fewer than a quarter
of the directions, it goes by the ground instead (`sim/src/ground.rs`). It goes over to the other than it started with only after ten looks in a row, and back at once: down in a gully, or as it falls over, it may take one for the other.

- **Where it is:** each frame of points is laid on the map of heights it has made so far, which tells the position wherever the ground
  is not flat. The fit moves only a part of the way each time and is held to the odometry, loosely: held up by a step too high for it, its feet slip, and the odometry goes on.
  Then the side of the step tells that it does not get on. Driven at the bank, 41 times for 2 to 8 s, it was off by 18 cm on average then, not 43, but still by more than 40 cm in 5. The gyro's bias
  shows at the feet: while two or more stand, they stay where they are to each other. If they seem to turn, that is the bias, and it is taken off.
- **The way:** slopes of more than 23° are closed to it, steep ones cost more, and so do edges behind which the ground is not seen. So it looks
  for the gentle ways. On slopes it goes at most 0.5 m/s. In a gully the unseen floor below its sides looks like such an edge too. So if there is no
  other way, only ground that lies deeper than its feet, or across which no ray passed low, stays closed.

From the start to beyond the bank and the gully, 32 seeds each:

| Gentle ways | Arrived within 50 cm without a fall, 0.5 · 1 m/s | Mean time | Mean error of its position |
| --- | --- | --- | --- |
| 8° | 32/32 · 32/32 | 41 · 33 s | 6 cm |
| 14° | 32/32 · 30/32 | 47 · 44 s | 5 cm |
| 20° | 32/32 · 32/32 | 55 · 52 s | 6 cm |

On the spot it does not turn beside a thing or an edge, where it would trip. If something within 60 cm stands higher than 12 cm, it first steps away from it.
The LiDAR does not see an edge so near. But there the body leans to where the ground lies deep, so it steps back the other way.

While it falls, slides and rolls, its legs tell nothing. It adds up what the IMU feels instead, and whenever it lies still for 0.1 s, or stands again, it knows that its speed is none
and takes back what had added up wrongly, most of it for when it turned fastest: struggling up it may not lie still for seconds, in which its speed runs off to 4 m/s.
So it knows where it slid to about 15 cm, and searches only as far as it may be off.

After a fall it walks down first if the ground leans more than 11 degrees. If it may be off by more than 50 cm, it also turns back to where it was heading;
otherwise it walks on at once, for turning on uneven ground it falls easily. It searches the place at which the ground, and the sides of rocks, trees and the hedge, fit its map. How it turned the gyro knows to a degree or two, and
the search hardly touches that: a heading 5° off costs 90 cm over the next 10 m. Where it slid to ground it never saw, there is little to go by:
what fits by less than 15% of what it sees it takes only within how far it may have slid. And
it keeps the map from before the fall, and looks every three seconds whether what it has seen since fits better elsewhere on it, until it was right three times or has looked eight times at ground it knows.

Where it got up on the side of a bank it easily fell again, nearly always sideways, whichever way the ground sloped. So for 20 s after it
got up on the field it braces itself on slopes of more than 5 to 11 degrees, and beside steps that it sees within 35 cm: its feet stand 2 cm further out to each side,
and its body 4 cm lower. Thrown down on the sides of the bank and the gully 640 times, it fell again within 12 s of getting up after 19, not 76.
Braced, it takes high steps less well, so it does not walk like that all the time.

This is harder than with walls. Sent there and back and pushed over twice on the way, 128 seeds for each of the three gentle ways:

| Of 384 runs | |
| --- | --- |
| Both places within 50 cm | 355 |
| Both places reached by its own reckoning | 374 |
| Falls without a push | 18 |
| Off by more than 1 m, 15 s after a fall | 4 of 769 falls |
| Distance from the place on arrival, mean · worst | 18 cm · 3.6 m |

In 19 of the others it was further off than it knew, in 8 it found no way on or got no nearer, and in 2 it fell three times without getting nearer.

### A round, and falls

Places clicked one after the other are visited in that order (`sim/src/round.rs`), up to 20 of them; with **Clicks
add to the round** off, a click sends it straight there instead. The page lists each place and how it went:

- A place it finds no way to, or gets no nearer to, is left out, with the reason, and it goes on to the next.
- When it falls it lies for two seconds, gets up and goes on. After three falls on the way to one place
  without getting a metre nearer to it, by its own reckoning, it leaves that one out.

In the house, it slides up to a metre or two while it falls, and only the IMU tells how far. So it
looks around for half a second and searches the places up to 2 m around the place of the fall, about the way round that the gyro tells,
where what it sees fits the walls on its map. Rooms and corridors look alike, so it looks closer at the best twelve, and takes the one that
fits best. A place from which it would have seen through a wall that it knows counts far less, and one further from where the IMU takes it to be a little less.
Then it lies on the faces of the walls. Its height is off by up to 40 cm by then. It takes the one at which most of what it sees within 3 m, but for the walls,
fits its map, and if it sees no floor that it knows, that of the floor under it. What it mapped
within 1.5 m of itself while it fell is wrong, so there it goes back to its map of a second or two before the fall, which still holds
the box that its LiDAR is too close to see. Beside a wall or a box it then first steps away from it for up to 3 s, without
turning: its feet would hit it. If it finds no way from there, it maps the nearest 1.5 m anew, once. After that it is as sure of its place as before the fall. It [gets up by itself](#getting-up); where it cannot, the simulator puts it on its feet where it lies, or up to 60 cm
beside that if it lies against a wall or a box.

In 860 rounds of three places among three people, pushed over with 45 N·s up to four times in each, 28 s apart, it was off by 2 cm on average 8 s after it got up, and by 53 cm at worst.
In 851 of the rounds it got to all three places. In the other 9 it fell three times without getting nearer to one of them, mostly from the pushes.
In all the rounds it fell 22 times without a push.

### People

**People walking around** (0 to 3; `people` in the options) puts people on routes through the
house (`sim/src/people.rs`): around the hall, through the rooms upstairs, and up the stairs and down the
ramp. The robot is not told about them, only its LiDAR sees them; the page shows them as they are.

- They walk at 0.55 to 0.8 m/s. Speeds and starting places come from the seed.
- A person stops for the robot, or for another person, about a metre ahead, and turns back after 2 to
  4 s. Nobody walks into a robot that stands still, so a contact is the robot's doing. It is counted, and
  pushes the robot back.

From the start to the far room upstairs with three people, as above:

| Stairs | Arrived without a fall or a contact | Mean time, 0.5 · 1 m/s |
| --- | --- | --- |
| 6 cm | 48/48 · 48/48 | 48 · 33 s |
| 10 cm | 48/48 · 46/48 | 49 · 34 s |

It touched nobody in any of these runs. In the two that failed it fell. People add little to the time it takes to compute.

## Fetching things

**Arm on its back** (`arm` in the options) puts an arm with five joints and a two-finger gripper on the robot, 1.46 kg together
(`assets/robots/go2_description/go2_arm.rne.urdf`), and four things in the house, on the floor or [on low tables](#from-tables): a can (350 g, 11.5 cm high), a carton
(200 g), a wooden block (60 g) and a jar (250 g). Click one, or the floor near it, and the robot fetches it (`sim/src/fetch.rs`):

1. It walks to the place by its own navigation. It is told only the place clicked, not what lies there.
2. The depth camera on its hand (`sim/src/camera.rs`: 96 × 72 pixels, 70° wide, five pictures a second, with 2 to 4 mm of noise up to a metre away) looks
   for something that stands by itself on the floor within 60 cm of the place. Nearer than 1.2 m, what is thinner than 1.5 cm is the strip that it sees of the side of a box, and no thing. If it sees
   nothing from there it turns once on the spot.
3. It walks up until the thing is 41 cm ahead and 14 cm to one side, the one it is nearer to: straight ahead the arm would come against the robot's
   head on its way down. Once its gait has stopped stepping it looks at it from above and measures it: how wide, long and high it is, and how it is turned.
4. The open hand goes over it and down, and the fingers close across the narrow side. If they close on nothing, it tries again, up to four times.
   If the hand comes down on something, which it feels as the arm stays behind, it goes up again and starts anew from step 3.
5. It carries the thing upright before its chest, above what the LiDAR has to see, back to where it stood, or to any place (`fetchTo`).
6. There it lowers the thing until the arm feels the floor under it, opens the fingers and takes the hand away.

What lies against a box or another thing it takes too. Seen from above, a thing that leans on a box hangs together with it. So where it finds nothing else,
it leaves out what is higher than 17 cm, and 3 cm around that for the box's sloping side, and looks at the rest. If the map has something high there too, it goes to the open side and faces the box, so
that neither the body nor the arm comes against it. Then it looks for a place where the fingers have room on both sides and the hand has room too: the two ends of a jar that lies along
the box, or the one of two things that it can get hold of. A can that lies along the box is too long for that. Then it puts its closed fingers on top, near the box, draws the thing 10 cm
towards itself, and looks at it again. What is much thinner than the carton, which is 4 cm, it may not see beside a box. Told a place so near to a box that it could be
on top, it looks there first, as on [a table](#from-tables), and then down beside it. What it sees there meanwhile it goes to if there is nothing on top.

After a fall it gets up. If it still holds the thing it goes on, and if not it looks for it there. Where people block the way it waits
four seconds and tries again. On its last steps to a thing it stands still, for up to 20 s, while going on would take it into someone. If they
have stood there for 4 s, and may not get past it either, it steps back from them where it has room. Someone who stands close by a wall looks like a part of it, so for 10 s after something has moved near it, it stops for walls right before it too. It says so when it finds nothing, when the thing is wider than 7 cm, when it finds no way, and when it gives up.

The physics is one solve for the robot and what it touches (`rne_locomotion`'s `QuadrupedTerrainSim::add_thing`). The fingers press with 25 N each, and only
friction holds the thing: it can slip, swing or fall. The weight in the hand acts on the walk. The LiDAR sees the things too, and does not see through the arm.

Told a place up to 28 cm from the thing, one thing in each run, 80 runs each. It succeeds when the thing stands upright within
20 cm of where it was to go:

| House | Fetched | Mean time there and back |
| --- | --- | --- |
| Stairs of 6 cm | 80/80 | 58 s |
| Stairs of 12 cm | 80/80 | 67 s |
| Stairs of 6 cm, three people | 80/80 | 67 s |

It touched nobody in any of these runs.
While it carries something the simulation runs about as fast as while it only walks. Without the arm every run is as it was before there was one.

Your own gait can walk with the arm on its back, which then stays folded. Your own navigation can [fetch things too](#fetching-with-your-own-program).

## Your own gait

Press **Connect** under **Your own program** and a gait on your machine has the
12 motors. The page sends it what the robot's sensors measure (`sim/src/own.rs`)
and waits for the answer, so a slow program slows the simulation and misses
nothing:

- **It gets**, 100 times a second or at a rate of its choice from 50 to 500: the
  joints' angles, rates and torques, the ground's force on each foot, the IMU at
  500 Hz with its own attitude estimate, and the speed asked for. Every 0.05 s comes the ground around the
  feet, as heights on a grid of 1.2 by 0.64 m: the map that the built-in gait uses, made from the LiDAR. All but the
  torques have noise, and the IMU has biases, drawn from the seed. It is never sent the
  body's true position, speed or lean, nor the true shape of the ground.
- **It answers** with an angle, a rate, a stiffness, a damping and an extra torque
  for each motor, as a real Go2's low-level commands do.

The [protocol and an example to start from](../bridge/README.md#your-own-gait)
are in `web/bridge`. The example, `trot_gait.py`, is about 400 lines of numpy. It
estimates its speed from its feet and the IMU, leans with the slope it finds, and stops a foot that meets the
ground early. On the map it sets its feet beside edges and lifts them over steps, as the built-in gait
does. It climbs steps and stairs of 10 cm, and some of 12 ([below](#evaluate-a-gait)). It also gets the robot up after a fall. A gait that does not
say it does that (`gets_up`) is not asked while the robot lies: RNE's motion gets it up.

With both on one machine an answer took 2 to 3 ms in Chromium, enough for three times
real time.

## Your own navigation

A program that says it takes the task `"goto"` navigates instead, in the house and on the field, and the
built-in gait walks it (`sim/src/own_nav.rs`):

- **It gets**, every 0.1 s: the LiDAR's points, each with the moment it was measured; the IMU, the
  joints and the feet's forces at 500 Hz; an odometry made from the legs and the IMU, which drifts; and the goal, those after it on a round
  and the speed asked for. It is never sent the true position, the map of the house, or how high the stairs are.
- **It answers** with a speed forward, to the left and in turning, and says when it has arrived or
  gives up. It can send its path and its own position for the page to draw. The page's map then
  shows the LiDAR's points where the program says it is.

The [protocol and an example](../bridge/README.md#your-own-navigation-on-legs) are in
`web/bridge`. The example, `lidar_nav.py`, is about 1000 lines of numpy: it finds its place by the faces of the walls, or by the slopes of the ground where there are none, maps the ground's height, tells people by how their points move, plans with A*, and finds itself on its map after a fall.

### From tables

**Things on low tables** (`tables` in the options) puts each of the four things on a table 25, 30, 35 or 40 cm high, 6 to 14 cm from an edge that the
robot can walk up to. The robot is told as little as before: the place, up to 28 cm off, and nothing of a table. It finds that out:

- **Whether there is one**, from its own map of the ground: around the place that is higher than the floor beside it. How high exactly the
  camera tells, for the map blurs the edges.
- **From where to take it.** The hand reaches a thing 43 to 58 cm ahead of the body's middle, and head and legs need floor to stand on. On the
  map it looks for the nearest place and direction with room for the body, and with a last bit of 10 to 25 cm straight ahead. Floor that it has not
  seen costs extra, since there may be more of the table. It goes there by navigation, and decides anew once it sees the thing or more of the table.
- **How to hold it.** Far out the arm does not reach straight down. The hand then keeps one slant from the grasp until the thing stands on the floor, and
  closes level from its sides on what is round, which would turn between slanted fingers.
- **Away from there** it first walks straight back, and draws the arm in slowly.
- If the thing is not on the table, it looks for it on the floor around: it may have fallen off.

In the [evaluation](#evaluate-fetching) it brought the thing in 36 of 36 runs with tables, and 640 of 640 things when [tidying up](#evaluate-tidying-up) from them.
Where the thing stood in the end was 4 cm from where it was to go on average.

### Tidying up

**Tidy it all up…**, then a click on open floor, brings all the things there into a row (`sim/src/tidy.rs`):

- **It is told** where each thing stands to the nearest 25 cm, where the row goes and which way to face as it puts things down. The row may shift
  by up to 50 cm to where the floor is level and free, before it and for the robot behind it. Without such a place the page says so.
- **One after the other**, those nearest to the row first, since beside the row it has no room to turn. What fails it tries once more, after the others.
- **If it falls** with something in the hand, it turns round once to find its place on the map again, and then looks for the thing up to 1.6 m
  around itself.
- **It keeps off** what it has put down and where the others are said to stand: ground near them costs navigation extra. The LiDAR does not
  tell such small things from the ground.
- **To its place in the row** it comes from straight behind, 95 cm away, and turns there and not beside the others. Where someone stands in the way it waits for
  them first. It has the place to its left or right, whichever leaves it facing the row more squarely. They stand 28 cm apart.

### Fetching with your own program

One that takes the task `"fetch"` as well as `"goto"` gets, with the arm on, the clicks on things:

- **It gets** also the place told and the place to bring the thing to, the picture of the hand's depth camera five times a second as points,
  and the arm's joints, where the hand is and is sent, and how wide the fingers stand open. It is never sent what the thing is, where it really stands, or
  whether the fingers hold it.
- **It answers** also with a place for the hand or the five joint angles, and opens or closes the fingers. The hand keeps to a place while the body sways.

The [protocol and a start](../bridge/README.md#fetching-things-on-legs) are in `web/bridge`. The example, `fetch_nav.py`, is about 630 lines of numpy on
top of `lidar_nav.py`. It gets tidying up as one fetch after the other, and is told of the row.

## Evaluate a gait

**Run the evaluation** on the page walks twenty-four tasks (`bench.js`), each on a
fresh simulation: one that follows commands, seventeen courses to the finish, two that push, and four that throw it down. With your own gait connected, it and RNE's walk the same ones. The
same runs from the command line, several at a time:

```bash
web/legged_sim/build.sh
node web/legged_sim/bench/run.mjs --own ws://localhost:8765 --out results.json
```

`--seeds 1,2,3` (the default) sets the runs of each task. The seed sets where the robot
starts (up to 30 cm along the course, 20 cm across and 3° of heading from the usual
place), the bumps, the sensors' noise and when the pushes come. `--only stairs-6,slope-16`
picks tasks, `--no-rne` leaves out RNE's gait, and `--blind` shows neither the ground. The page's runs are those of
seeds 1, 2, ..., with the same numbers.

- **Success** on a course: it reaches the finish without a fall, in 1.5 times what
  the speed asked for would need. The speed is 0.5 m/s, and 0.9 in `fast`; the friction is
  0.8, and 0.25 in `slippery`. In `commands` it must stay up for 34 s of walking in every
  direction and turning, within 15 cm/s and 0.3 rad/s of the command (root mean
  square).
- **Pushes** of 5, 10, 15... up to 40 N·s come from alternate sides every 3 s until it falls. The
  strongest one withstood is the result, and 15 N·s are a success.
- **Getting up:** it is thrown down three times, on level ground, on the bumps, on the slope and on the stairs, and has to get up and
  stand for 2 s by itself each time. The mean time it takes is the result.
- **Speed error** is the root mean square difference between the command and the
  true speed, averaged over about a stride. The command's ramps are in it.
- **Cost of transport** is the motors' positive mechanical work per weight and
  distance. The heat in the motors is not in it.
- Speed error and cost are means over the successful runs without pushes. Compare them only
  where both succeed as often.
- A program that fails in one run loses that run, and the next one starts with a
  new connection. When nothing answers there any more, the evaluation stops.

Both go by the same kind of sensors and the same map of the ground, but RNE's gait plans 500 times a second. `trot_gait.py` and RNE's, `--seeds 1,2,3,4,5`
(successes, speed error and cost of transport, the push withstood, or the time to get up):

| Task | trot_gait.py | RNE |
| --- | --- | --- |
| commands | 5/5 · 11.5 cm/s · 0.73 | 5/5 · 11.1 cm/s · 0.46 |
| fast | 5/5 · 9.6 cm/s · 0.43 | 5/5 · 8.5 cm/s · 0.24 |
| slippery | 5/5 · 7.2 cm/s · 0.46 | 5/5 · 4.2 cm/s · 0.24 |
| bumps-6 | 5/5 · 5.1 cm/s · 0.49 | 5/5 · 4.0 cm/s · 0.24 |
| bumps-14 | 5/5 · 5.2 cm/s · 0.51 | 5/5 · 4.0 cm/s · 0.26 |
| slope-12 | 5/5 · 5.1 cm/s · 0.54 | 5/5 · 4.0 cm/s · 0.29 |
| slope-16 | 5/5 · 5.2 cm/s · 0.59 | 5/5 · 4.2 cm/s · 0.32 |
| slope-20 | 5/5 · 5.7 cm/s · 0.66 | 5/5 · 4.6 cm/s · 0.38 |
| steps-4 | 5/5 · 5.2 cm/s · 0.53 | 5/5 · 4.0 cm/s · 0.27 |
| steps-6 | 5/5 · 5.3 cm/s · 0.56 | 5/5 · 4.3 cm/s · 0.33 |
| steps-8 | 5/5 · 5.6 cm/s · 0.60 | 5/5 · 4.2 cm/s · 0.35 |
| steps-10 | 5/5 · 5.9 cm/s · 0.64 | 5/5 · 4.3 cm/s · 0.40 |
| steps-12 | 5/5 · 6.4 cm/s · 0.69 | 5/5 · 4.5 cm/s · 0.43 |
| stairs-4 | 5/5 · 5.3 cm/s · 0.51 | 5/5 · 4.1 cm/s · 0.28 |
| stairs-6 | 5/5 · 5.4 cm/s · 0.55 | 5/5 · 4.4 cm/s · 0.32 |
| stairs-8 | 4/5 · 5.8 cm/s · 0.60 | 5/5 · 4.5 cm/s · 0.36 |
| stairs-10 | 4/5 · 5.8 cm/s · 0.63 | 5/5 · 4.7 cm/s · 0.39 |
| stairs-12 | 3/5 · 7.0 cm/s · 0.73 | 5/5 · 5.4 cm/s · 0.44 |
| push-standing | 5/5 · 15.0 N·s | 5/5 · 15.0 N·s |
| push-walking | 5/5 · 15.0 N·s | 5/5 · 18.0 N·s |
| get-up | 5/5 · 5.3 s | 5/5 · 4.6 s |
| get-up-bumps-14 | 5/5 · 5.5 s | 5/5 · 4.7 s |
| get-up-slope-12 | 5/5 · 5.3 s | 5/5 · 4.6 s |
| get-up-stairs-8 | 4/5 · 5.9 s | 5/5 · 5.3 s |
| **All** | 115/120 · 6.2 cm/s · 0.58 · 15.0 N·s · 5.5 s | 120/120 · 4.9 cm/s · 0.33 · 16.5 N·s · 4.8 s |

The two walk in much the same way. RNE's steps at 500 Hz and follows
the command more closely, at about 60 % of the work. With `--blind`, `trot_gait.py`
climbs the stairs of 10 cm in 6 of 10 runs and those of 12 cm in none, 83 successes in the 100 runs that do not throw it down, with about a tenth less work; RNE's climbs 10 cm in 9 of 10 and 12 cm in none.
Five runs of a task are few: a difference of one or two there
says little. With seeds 6 to 17 as well, `trot_gait.py` climbs the stairs of 8 cm in 16 of 17 runs and those of 10 cm in 15.

## Evaluate a navigation

Twenty-one tasks, sixteen in the house and five on the field, chosen on the page under **Evaluation**, or

```bash
node web/legged_sim/bench/run.mjs --nav --own ws://localhost:8765 --out results.json
```

In the house it goes to the hall, upstairs with stairs of 2 to 12 cm, upstairs at 1 m/s (the others are at 0.5), upstairs and
back to the first room, to the hall, upstairs and back with three
people walking around, to a place inside a solid block that cannot be reached, and on a round of three places: to the
hall, upstairs and back to the first room, alone, among three people, and pushed over with 45 N·s about 8 and 45 s after the start. On the field
it goes beyond the bank and the gully, with gentle ways of 8, 14 and 20° and at 1 m/s, and there and back, pushed over about 12 and 57 s after the start. The seed moves the
boxes, the rocks and the gentle ways, the start and the pushes, and changes the sensors' noise.

- **Success:** it says it has arrived within 50 cm of each goal, by the truth, without a fall and
  without touching anyone. On a round it may fall and get up. For each goal it
  has 30 s and three times what the straight way would need, and 20 s more for each push. For the place out of reach, it has to
  say that it gives up.
- **Time**, **distance from the goal** at the end (the furthest of its goals) and the mean **error
  of its position** are means over the successful runs with a goal that can be reached.

Both navigations walk on the built-in gait and get the same sensors' readings, with different noise.
`--seeds 1,2,3,4,5`:

| Task | lidar_nav.py | RNE |
| --- | --- | --- |
| hall | 5/5 · 23.3 s · 0.15 m · 0.01 m | 5/5 · 23.2 s · 0.16 m · 0.01 m |
| up-2 | 5/5 · 38.8 s · 0.14 m · 0.01 m | 5/5 · 38.4 s · 0.13 m · 0.01 m |
| up-6 | 5/5 · 40.1 s · 0.14 m · 0.01 m | 5/5 · 39.4 s · 0.13 m · 0.01 m |
| up-8 | 5/5 · 40.6 s · 0.14 m · 0.01 m | 5/5 · 40.1 s · 0.13 m · 0.01 m |
| up-10 | 5/5 · 40.7 s · 0.13 m · 0.01 m | 5/5 · 40.2 s · 0.13 m · 0.01 m |
| up-12 | 5/5 · 51.6 s · 0.13 m · 0.01 m | 5/5 · 50.3 s · 0.12 m · 0.01 m |
| up-fast | 5/5 · 23.8 s · 0.14 m · 0.01 m | 5/5 · 24.0 s · 0.14 m · 0.01 m |
| round-trip | 5/5 · 86.6 s · 0.14 m · 0.01 m | 5/5 · 89.2 s · 0.13 m · 0.01 m |
| people-hall | 5/5 · 24.9 s · 0.14 m · 0.01 m | 5/5 · 24.3 s · 0.14 m · 0.01 m |
| people-up-6 | 5/5 · 51.9 s · 0.13 m · 0.01 m | 5/5 · 47.0 s · 0.14 m · 0.01 m |
| people-up-10 | 5/5 · 53.3 s · 0.13 m · 0.01 m | 4/5 · 47.1 s · 0.13 m · 0.01 m |
| people-round-trip | 5/5 · 110.1 s · 0.14 m · 0.01 m | 5/5 · 113.6 s · 0.14 m · 0.01 m |
| nowhere | 5/5 · – · – · – | 5/5 · – · – · – |
| round | 5/5 · 98.1 s · 0.16 m · 0.01 m | 5/5 · 98.9 s · 0.16 m · 0.01 m |
| people-round | 5/5 · 116.9 s · 0.16 m · 0.01 m | 5/5 · 121.2 s · 0.15 m · 0.01 m |
| pushed-round | 5/5 · 105.6 s · 0.18 m · 0.03 m | 5/5 · 104.5 s · 0.16 m · 0.03 m |
| field-8 | 5/5 · 39.0 s · 0.17 m · 0.05 m | 5/5 · 40.1 s · 0.13 m · 0.03 m |
| field-14 | 5/5 · 42.2 s · 0.17 m · 0.04 m | 5/5 · 46.0 s · 0.13 m · 0.03 m |
| field-20 | 5/5 · 49.7 s · 0.18 m · 0.05 m | 5/5 · 56.8 s · 0.14 m · 0.03 m |
| field-fast | 5/5 · 36.2 s · 0.17 m · 0.05 m | 5/5 · 42.7 s · 0.13 m · 0.03 m |
| pushed-field | 4/5 · 109.5 s · 0.26 m · 0.20 m | 5/5 · 97.9 s · 0.15 m · 0.08 m |
| **All** | 104/105 · 58.6 s · 0.15 m · 0.03 m | 104/105 · 59.4 s · 0.14 m · 0.02 m |

RNE fell once, on the stairs of 10 cm among people. Of 120 more runs there at 1 m/s it fell in one.
There is little between the two, but after a push on the field the example finds its place less often. In 16 runs there, with seeds 1 to 16, it succeeded in 13, and RNE in 15.
Not pushed, it crossed the field in 63 of 64 runs with those seeds. RNE
once was not where it took itself to be after it had been pushed over. With seeds 6 to 13 as well, both succeed in 24 of 24 rounds, and the example in 32 of 32 other
runs with people.

## Evaluate fetching

Sixteen tasks in the house with the arm, chosen on the page under **Evaluation**, or

```bash
node web/legged_sim/bench/run.mjs --fetch --own ws://localhost:8765 --out results.json
```

It fetches the can, the carton, the block and the jar, two of them also with stairs of 12 cm, two with three people walking around, and
the can once pushed over with 45 N·s about 8 s after the start. In `nothing` there is nothing at the place. In the six with `table` the things stand [on tables](#from-tables), one of them
in a house with stairs of 12 cm, one with people and one pushed over. The seed says where the things stand, how far the place told is from them (up to 20 cm
along x and y each), and where it starts.

- **Success:** the thing stands upright within 20 cm of where it was to go, a second after the program said it was done, and the hand has let go of
  it. It has 70 s and six times what the straight way there would need, and 20 s more for a push. In `nothing` it has to say that it
  gives up.
- **Time** from the click to the end, **distance** of the thing from where it was to go, and the mean **error of its position** are means over the successful
  runs with a thing.

`--seeds 1,2,3,4,5,6`:

| Task | fetch_nav.py | RNE |
| --- | --- | --- |
| can | 6/6 · 62.8 s · 0.03 m · 0.01 m | 6/6 · 62.5 s · 0.03 m · 0.01 m |
| carton | 6/6 · 57.9 s · 0.03 m · 0.01 m | 6/6 · 58.5 s · 0.03 m · 0.01 m |
| block | 6/6 · 50.5 s · 0.02 m · 0.01 m | 6/6 · 50.5 s · 0.03 m · 0.01 m |
| jar | 6/6 · 60.7 s · 0.03 m · 0.01 m | 6/6 · 59.4 s · 0.03 m · 0.01 m |
| can-12 | 6/6 · 76.6 s · 0.03 m · 0.01 m | 6/6 · 74.7 s · 0.03 m · 0.01 m |
| block-12 | 6/6 · 56.5 s · 0.02 m · 0.01 m | 6/6 · 56.4 s · 0.03 m · 0.01 m |
| people-carton | 6/6 · 66.5 s · 0.03 m · 0.01 m | 6/6 · 63.5 s · 0.03 m · 0.01 m |
| people-jar | 6/6 · 68.5 s · 0.02 m · 0.01 m | 6/6 · 69.9 s · 0.03 m · 0.01 m |
| pushed-can | 6/6 · 76.5 s · 0.03 m · 0.02 m | 6/6 · 73.6 s · 0.03 m · 0.04 m |
| nothing | 6/6 · – · – · – | 6/6 · – · – · – |
| table-can | 6/6 · 53.7 s · 0.02 m · 0.01 m | 6/6 · 55.6 s · 0.03 m · 0.01 m |
| table-carton | 6/6 · 68.3 s · 0.03 m · 0.01 m | 6/6 · 68.5 s · 0.03 m · 0.01 m |
| table-block-12 | 6/6 · 52.9 s · 0.02 m · 0.01 m | 6/6 · 50.7 s · 0.03 m · 0.01 m |
| table-jar | 6/6 · 46.3 s · 0.02 m · 0.01 m | 6/6 · 45.6 s · 0.03 m · 0.01 m |
| people-table-block | 5/6 · 58.1 s · 0.02 m · 0.01 m | 6/6 · 57.0 s · 0.03 m · 0.01 m |
| pushed-table-jar | 6/6 · 59.1 s · 0.03 m · 0.01 m | 6/6 · 60.2 s · 0.03 m · 0.09 m |
| **All** | 95/96 · 61.0 s · 0.03 m · 0.01 m | 96/96 · 60.4 s · 0.03 m · 0.02 m |

There is little between the two. `fetch_nav.py` failed once: among people it did not find the block on the table.

## Evaluate tidying up

Six tasks: all four things into a row near the start, in the usual house, with stairs of 12 cm, with three people walking around, and pushed over twice; and from
[tables](#from-tables), alone and with three people.

```bash
node web/legged_sim/bench/run.mjs --tidy --own ws://localhost:8765 --out results.json
```

It is told places up to 20 cm off along x and y. A run succeeds when all four stand within 20 cm of their places in the row, let go of, and no one was
touched. In `pushed-tidy` they may lie there: the arm cannot stand up again what fell over with the robot. For each thing it has 70 s and six times what the straight way there would need, and 20 s more for each push. The table also counts the things that stand
in the row. `--seeds 1,2,3,4,5`:

| Task | fetch_nav.py | RNE |
| --- | --- | --- |
| tidy | 5/5 · 257.1 s · 0.03 m · 0.01 m · 20/20 things | 5/5 · 255.3 s · 0.03 m · 0.01 m · 20/20 things |
| tidy-12 | 5/5 · 283.8 s · 0.03 m · 0.01 m · 20/20 things | 5/5 · 280.8 s · 0.03 m · 0.01 m · 20/20 things |
| people-tidy | 5/5 · 293.1 s · 0.03 m · 0.01 m · 20/20 things | 5/5 · 301.8 s · 0.03 m · 0.01 m · 20/20 things |
| pushed-tidy | 5/5 · 289.6 s · 0.03 m · 0.01 m · 20/20 things | 5/5 · 283.8 s · 0.03 m · 0.03 m · 20/20 things |
| table-tidy | 5/5 · 247.1 s · 0.03 m · 0.01 m · 20/20 things | 5/5 · 242.2 s · 0.04 m · 0.01 m · 20/20 things |
| people-table-tidy | 4/5 · 280.2 s · 0.03 m · 0.01 m · 19/20 things | 4/5 · 275.7 s · 0.04 m · 0.01 m · 19/20 things |
| **All** | 29/30 · 275.0 s · 0.03 m · 0.01 m · 119/120 things | 29/30 · 273.2 s · 0.03 m · 0.01 m · 119/120 things |

Successes, time, distance of the things from their places, error of the robot's position, and things in the row. Each failed once, with
one thing of four among people and tables.

RNE in more runs, with seeds 1 to 80, 480 in all:

| Task | Succeeded | Things in the row |
| --- | --- | --- |
| tidy | 79/80 | 319/320 |
| tidy-12 | 79/80 | 319/320 |
| people-tidy | 80/80 | 320/320 |
| pushed-tidy | 76/80 | 316/320 |
| table-tidy | 80/80 | 320/320 |
| people-table-tidy | 79/80 | 319/320 |
| **All** | 473/480 | 1913/1920 |

It walked into nobody. Three times a thing lay in its place in the row instead of standing. The other 4 failed after they were pushed over: in 2 a
thing was put down too far off, and in 2 it did not find the thing that it had dropped.

With seeds 81 to 160, which nothing was tuned on, it succeeded in 312 of 320 runs of `tidy-12`, `people-tidy`, `pushed-tidy` and `people-table-tidy`. In 2 of the 8
that failed it touched someone as it went up to a thing: once one who had stood still all the time, and once one close beside it as it turned.

Things that lie against the side of a box, 32 seeds for each way of laying them, without people or pushes:

| Thing | Fetched |
| --- | --- |
| can, upright | 32/32 |
| can, lying towards the box | 32/32 |
| can, lying along the box | 32/32 |
| carton, upright | 32/32 |
| carton, lying along the box | 31/32 |
| block | 31/32 |
| jar, upright | 32/32 |
| jar, lying towards the box | 32/32 |
| jar, lying along the box | 32/32 |
| **All** | 286/288 |

It did not fall. In the 2 that failed it could not get hold of the thing.

## Limits

- The sensors have no delay, and the foot forces are the contacts', not a
  pressure sensor's.

- A foot feels a riser only once its centre is over it, a limit of
  `rne_locomotion`'s sphere contacts.
- The body touches the ground at points and spheres on its collision shapes.
- The arm touches the robot's head, body and legs, walls and boxes, the ground and the things, but not people. Against the robot it is a row of
  spheres. The things touch each other at points about 3 cm apart on their
  surfaces.
- The legs do not touch each other or the body. While it falls, and as it folds its legs after that, they may pass through each other.
- After a fall it looks for itself within 2 m of where it fell, or 3 m where there are no walls. Moved further, it would not find itself.
- Navigation expects walls above everything it walks on, or ground that is not flat: on a flat field without anything on it only the odometry is left. People walk in the house only. It takes someone who has not moved since it
  first saw them for a part of the house until they walk on, and people beyond 6 m are not told apart.
- People keep to their routes and do not step aside.

## Build and run

```bash
web/legged_sim/build.sh                       # pkg/: the module, the Go2's meshes, three.js
python3 -m http.server -d web 8000            # then open http://localhost:8000/legged_sim/
```

Tests:

```bash
(cd web/legged_sim/sim && cargo test --release)
node --test web/legged_sim/legged_sim.test.mjs   # after build.sh; with numpy it also walks trot_gait.py
```

The meshes are Unitree's
([provenance and license](../../assets/robots/go2_description/UPSTREAM.md)).
