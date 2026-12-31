# Mobile manipulator simulator

A browser page, on Pages at
<https://rsasaki0109.github.io/RobotNativeEngine/robot_sim/>, with a wheeled
robot and an arm in a furnished apartment or an office, simulated with Rapier
physics. The robot knows the place only through its own sensors. It builds its map and
localizes with RNE's 2D SLAM, plans and drives with RNE's costmaps and planners,
explores with RNE's frontier explorer, and finds, picks up, carries and puts
down objects on its own, with a gripper that holds them by its pads' friction.
Nothing is installed or downloaded at run time.

![The robot drives through the three rooms of the apartment, seen from above, and brings eight things one by one from the tables, the desk and the floor to a ring on the living room floor](../../docs/media/robot-sim-tidy-up.gif)

It finds eight household things and brings them to one place, in about nine minutes (20× speed).

## What runs

Everything below is one WebAssembly module, `sim/` (Rust), in a Web Worker.
The page (`app.js`, three.js) only draws what the worker sends and passes on the
controls.

- **The apartment** (`sim/src/world.rs`) is a 10 × 8 m apartment with three rooms
  joined by 1.1 m doorways. The living room has a sofa, a coffee table, a TV
  stand, a bookshelf, a side table and a plant. The kitchen has a counter, a
  fridge, and a dining table on legs with two chairs. The bedroom has a bed, a
  wardrobe and a desk. There is a 1.5 kg cardboard box the robot can push, and
  four 5 cm, 100 g cubes: two on the coffee table, one on the dining table and
  one on the floor.
- **The office** (`sim/src/office.rs`), chosen under *Place* (`place` in the
  options), is 14 × 10 m. A 1.6 m wide corridor joins three rooms alike and a
  meeting room, through 1 m doorways, with cubicles (one a dead end), a break
  room, and a store that is reached only by a passage 1 m wide and an aisle
  0.85 m wide. It has the same four cubes and box.
- **The things** (`sim/src/things.rs`), chosen under *Things to pick up* (`things` in the
  options), are the cubes or household things: a can, a bottle, a cup, a paper
  cup, a snack box, a sponge, a ball and a banana in the apartment, four of
  them in the office. They weigh from 20 g to 500 g, and their friction differs.
  From seed to seed their sizes change by up to 12 %, their places by up to 6 cm,
  and they are turned any way. Squeezed too hard, a paper cup (8 N), a banana (18 N) or
  a snack box (20 N) is crushed. Round things roll,
  and come to a stop as on carpet.
- **The robot** (`sim/src/robot.rs`, `sim/src/arm.rs`) is one Rapier
  multibody. It is moved only by motors, with no kinematic shortcuts:
  - **Base:** a 0.48 × 0.38 m chassis on two 8 cm wheels with a 0.44 m track,
    plus two frictionless casters. The wheels have velocity motors limited to
    12 N m.
  - **Arm:** a turret (yaw), then shoulder, elbow and wrist (pitch), then a
    wrist roll. Links are 0.40 m and 0.35 m. Each joint has a position motor
    with a torque limit, and its setpoint moves at up to 1.2 rad/s.
  - **Gripper:** two prismatic fingers with force-based motors that squeeze
    with as much as they are told, 24 N at most, geared together so that
    they close evenly. They open 8.8 cm wide. The pads' static
    friction is a model of its own (`sim/src/pads.rs`), because the solver's
    friction lets a held object creep: a spring and damper along the pads
    between the hand and what both fingers squeeze, which slides beyond about
    10 N for a 100 g cube. Letting go drops the cube, and a cube that catches
    on something is pulled out.
  - **IK:** `arm::top_down` is a closed-form solution that puts the point
    between the fingers anywhere in reach, with the hand pointing down and the
    fingers turned square to a cube. `arm::hand_out` does the same with the
    hand level, or at any slant.
  - **Brakes:** told to stand, the base keeps its place unless it is pushed
    harder than its brakes hold.
- **The sensors** (`sim/src/sensors.rs`) are ray-cast against the physics
  colliders. They never see the robot's own links, as a real robot masks its
  own returns.
  - **2D LiDAR:** 720 beams, 360°, 8 m, 1 cm noise, 10 Hz, at 0.30 m.
  - **Depth camera:** 64 × 40 pixels, 80° × 57°, 3.5 m, 5 Hz, on the front of
    the chassis, tilted 3° down. Its noise grows with the square of range.
  - **Hand camera:** 48 × 48 pixels, 57°, 1.5 m, 5 Hz, on the hand, tilted
    13° forward so that it sees past what the fingers hold.
  - **Gyro and wheel encoders:** the gyro has a bias, and the odometry's wheel
    radii are off by +1.2 % and −0.6 %. Odometry alone drifts by tens of
    centimetres a room. Whenever the wheels stand still, the odometry measures
    the gyro's bias and takes it out.
- **The autonomy** (`sim/src/autonomy.rs`) uses only those sensors. The map
  frame is where the robot started; the page draws it in the world through that
  start pose.
  - `rne_slam::Slam2d` matches a LiDAR keyframe every 0.25 m or 0.25 rad, and
    every 2 s in between, and closes loops. A scan that shows nothing new only gives the pose,
    and does not go onto the map: drawn over the same walls for minutes, each a few
    millimetres off, they would take the map along with them.
  - A depth-camera obstacle layer marks anything between 6 cm and 1.1 m above
    the floor, and clears where the floor is seen, except under something it
    has seen higher up. It also clears a cell when the camera sees past where
    the obstacle's top was, which keeps table edges from smearing outwards.
    While the arm works, the hand camera adds to the same layer. It exists because the LiDAR's plane passes under table
    tops and chair seats, which would catch the arm. It also keeps the height
    of the highest thing seen in each cell: the surfaces to put things on.
  - `rne_nav` builds a costmap from both. Cells closer than the base's 0.33 m
    radius plus a 6 cm margin are lethal.
  - A* replans every second, through unknown space when needed. When the goal
    itself is blocked, the robot goes to the nearest place it can actually
    drive to (a goal on a table or in a gap too narrow for it).
  - `DwaPlanner` (dynamic window) follows the path at up to 0.5 m/s. When it
    finds no admissible command, the robot turns towards the path, then backs
    off. A goal it makes no progress towards for 12 s is given up as failed.
  - What walks around is planned around while the LiDAR sees it on floor that the
    map has as free, and comes off the depth layer once the LiDAR's beams pass
    where it stood. Once something as narrow as two legs has been seen to walk on,
    there are people about: what looks like legs then goes on the map only after 12 s in
    one place, and what the map has comes off it again when the beams pass there.
  - When someone in the way makes it more than 1.5 m longer, the robot drives up to 1 m
    before them and waits up to 20 s for them to walk on, before it goes round. Stopped short of the goal
    with people about, it looks round for another 10 s before it says it is there.
  - With no way to the goal at the usual 6 cm beyond the footprint, or only a much
    longer one, a way at 1 cm is taken: the map can have a doorway a few
    centimetres too narrow. With none there either, the robot waits up to 30 s. After 3 s it
    forgets the depth layer more than 1 m away, and the small things on the map there that
    stand by themselves, as people may have left while out of sight, and turns on the spot to look at the rest again.
  - **Explore** asks `rne_explore`'s information-gain `Explorer` for frontiers
    until none is left.
- **Pick and place** (`sim/src/perception.rs`, `sim/src/manip.rs`) uses the
  same sensors and map. Nothing is told where the things are.
  - **Telling things apart** (`sim/src/detect.rs`): in every image of the depth and the
    hand camera, the floor and other wide level surfaces are taken out, and the rest is
    split where it is not connected in space, or by colour where a thing cannot be
    told from the wall behind it. What is small enough to pick up is compared with what
    the robot knows of each kind: its colours, in whatever light, and about how high
    and wide it is (within 18 % for household things), whichever way it lies. The
    result is how likely each kind is, and something else.
  - **Remembering** (`sim/src/perception.rs`): one image can mislead, above all from afar,
    where a thing is a few pixels. What the images say of one place on the map
    adds up, and the robot takes something for a cube only when that is likelier than
    60 %. A mistake is put right by looking on, and what is no longer where it was is
    forgotten. The page shows how sure the robot is. Up close, the hand camera
    fits a cube's top face: its centre, and the turn of its sides.
  - **Search:** turn on the spot, look on the tables close by, explore, then look
    wherever the camera has not looked yet. While searching, the arm holds the hand
    camera high (*scan* pose), about 30° down, so it sees over table tops, near ones and
    those 3 m away, which the base's camera, 30 cm above the floor, cannot. Each time the robot goes to the pose from which it
    sees the most for the way it has to drive there, around the walls: a table's top, with
    floor under it, counts more than a bed or the floor, and more still something that may be
    what it searches for. Exploring, it stops at tables on its way. A top counts as looked at
    from within 1.5 m, and a look takes at least a second. The floor seen under a table does not
    tell that no top is above it: the rest of a table counts as not looked at until the hand
    camera has looked on it, or through its height beside it.
  - **Approach:** the base pose to work from is chosen by driving distance,
    among poses facing the object from which the arm reaches it with a 4 cm
    margin, and from which the upper arm and forearm clear every surface the
    depth camera has seen. It must not reach over a wall. The last stretch is
    docked straight in, at 3 cm from obstacles rather than the planner's 6.
    Where there is no room to turn, such as between two chairs, the robot lines
    up 12 cm further back and pulls in and out straight. A pose that failed is
    not tried again until the robot has looked at the object from other sides,
    which sharpens its map there.
  - **Grasp:** the hand moves only in straight lines, in 5 cm pieces, each
    waiting for the joints to catch up. It goes up or down above the base,
    then out over the object, looks with the hand camera, then lines up with
    the top face, goes down, and closes. The grasp counts once the fingers stop
    with a cube between them; a cube that falls out is searched for again.
  - **Place:** a spot on the same kind of surface (floor or the same table top)
    with 10 cm of room, near the spot asked for, within reach. At the place,
    the hand camera picks the flat spot (90 % of the points within 1.2 cm of
    each other over a 10 cm radius) nearest to the spot asked for, and the
    cube is lowered onto it and let go.
  - **Carry:** the hand above the front of the base, inside its footprint and
    above table tops, so that nothing the base clears can catch it.
- **Household things** (`sim/src/grasp.rs`, and the same `manip.rs`) have no known
  size or shape. The robot knows how each kind usually looks, which tells it which is
  which; everything it needs to grasp one it measures:
  - **Measuring:** in the hand camera's points it finds the surface, and what
    stands up from it near the place looked at. The smallest box around the part
    that the fingers would reach gives its middle, its narrow and long side and
    its turn. Something seen only at a distance or at the edge of an image is
    looked at from closer up first.
  - **Ways to take it:** from above, across the narrow side, then across the long
    one, then further along; each only if it fits between the fingers and nothing
    stands where they go down. Or from the side, with the hand level: what is
    too tall, or stands too high, to be reached from above. A bottle is rather
    taken from the side than by its neck. If one way fails, or the thing slips
    away, the robot tries another, from another place. When the base cannot get to where the
    narrow side of a box points, because of a wall, or when one push will probably do, one open
    finger pushes the far end of the box up to 9 cm on, low down, until it has turned.
    From near enough, the hand camera sees which way a box points before the robot sets
    off, and it goes to the narrow side at once. Below, without that and with it (2× speed; in
    this run it takes 18 s rather than 38 s, on average over many 30 s rather than 37 s):

    ![Two runs side by side: on the left the robot goes to the wide side of a snack box on a desk, cannot take it, and drives round to the narrow side; on the right it goes there at once and takes the box in half the time](../../docs/media/robot-sim-narrow-side.gif)

  - **By feel:** the fingers close with 5 N. As the thing is lifted, they squeeze
    as hard as its pull at the pads needs at the friction they assume, half as
    much more to be safe, and assume less whenever it slides.
  - **Putting down:** lowered until the pads feel that it stands, then let go. If
    it hides the place from the hand camera, the robot goes by its map there.
- **Tidying up** (`sim/src/tidy.rs`) brings everything to one place on the floor, up to eight
  things, one in the middle and the others around it, about 26 cm apart: what it has seen first, the nearest first, then it searches
  for the rest. If another thing comes into view meanwhile, it takes that. What fails is
  tried again later, three times in all, and what cannot be put down in one place goes to another. On the way it drives around what lies
  on the floor, which the LiDAR does not see.
- **The step** (`sim/src/sim.rs`): physics at 200 Hz, control at 20 Hz, LiDAR
  at 10 Hz, depth at 5 Hz. The worker runs as many steps as the chosen speed
  asks for, at most 0.1 s of simulated time per animation frame, so a slow
  device runs slower than real time instead of falling behind. Runs are
  deterministic, so the same inputs repeat exactly.

## Using it

- **Drive by hand:** W A S D or the arrow keys.
- **Click a goal:** click the floor or furniture in the 3D view, or a point
  on the robot's map.
- **Explore:** map the whole place.
- **Arm:** Stow folds the arm over the base. Ready reaches forward. Carry
  holds the hand above the front of the base, for driving with something. The three
  sliders and *Move the hand there* place the point between the fingers in the
  base's frame, with the hand pointing down. Close and open the gripper with
  its button.
- **Pick and place:** choose a cube, or a household thing after choosing those
  under *Things to pick up*. *Pick it up* finds it and lifts it.
  *Bring it to…* and *Put down at…* then take a click on the floor or a table
  top, in the 3D view or on the map: the first fetches the cube there, the
  second puts down what the robot holds. The stage shows in the panel and the
  table, the hand camera's image beside the depth camera's, and where the robot
  saw each cube on the map and as rings in the view.
- **Tidy up:** *Tidy it all up…*, then a click on open floor: the robot brings all the
  things there. The ring is 40 cm around the place. The table shows how many it has brought, how hard the
  fingers squeeze, and what has been crushed.
- **To pick up a cube by hand:** drive until the cube is about 0.5 m in front
  of the base. Set the sliders 10 cm above it, then at it, close the gripper,
  and raise the hand. Driving by hand, a goal, the arm controls and the gripper
  end any pick-and-place job.

The table on the view compares the robot's estimate with the simulator's
ground truth: SLAM's position error, the error of odometry alone, keyframes
and loop closures, distance driven, and bumps into furniture. The map shows:

- walls and furniture from the LiDAR (SLAM);
- obstacles only the depth camera saw;
- free space, and cells too close to an obstacle for the base;
- the planned path;
- the true pose and the estimate;
- the cubes where the robot saw them, and the place asked for.

The camera images show the colours the robot gets, darker the further away.

## Run your own navigation

A program on your machine can drive the base in place of RNE's planners:

```bash
python3 -m pip install numpy
python3 web/bridge/dwa_nav.py     # the example, on ws://127.0.0.1:8765
```

Press **Connect** under **Your own program**, then click a goal or press
**Explore**. After every LiDAR scan (10 Hz) the page sends the scan, the depth
camera's points when there are new ones, the odometry, the goal, and the page's
own SLAM pose and map, and waits for a speed and a turn rate.
[`web/bridge/README.md`](../bridge/README.md) has the protocol and a template.

- The run is lock-step: the simulation waits for each answer, so a slow program
  slows the run and misses nothing.
- The truth is never sent. The robot starts at the origin of the map frame, and
  goals are given in that frame.
- You can plan on the page's map and pose, or make your own from the sensors. If
  the answer has a `pose`, the page draws it on the map in yellow and shows its
  error.
- **Last drive** in the table scores the last goal or exploration by the truth,
  the same way for your navigation and RNE's: time, distance, bumps, and how far
  from the goal the robot ended. To compare them, press Restart, drive, and do
  the same after Connect or Disconnect. Restart connects again by itself.
- A goal inside furniture cannot be reached. RNE's planner and the example stop
  at the nearest place they can, and call that done; the distance says so.
- Picking, placing and fetching stay with RNE's programs while a navigation is
  connected.

## Run your own pick and place

A program can take the pick, place, fetch and tidying-up jobs instead, and leave the
rest to RNE's:

```bash
python3 web/bridge/pick_place.py  # the example, on ws://127.0.0.1:8765
```

Press **Connect**, choose a thing, and press **Pick it up**, **Bring it to…** or
**Tidy it all up…**. The program gets what a navigation gets, and the hand camera's
points and colours, the joint angles, the gap between the fingers and what their
pads feel. It never gets where the things are, nor how large the household things
are. It answers with where the hand goes, or the joint angles, opens and closes the
gripper, and says how hard it squeezes. It can drive the base itself or give the page's
navigation a place to drive to. The page shows the program's notes on what it is
doing. [`web/bridge/README.md`](../bridge/README.md#your-own-pick-and-place) has
the protocol and a template.

How the example does is [below](#evaluate-pick-and-place), also with
[household things](#evaluate-household-things).

## Evaluate a navigation

With **navigation** chosen under **Evaluation**, **Run the evaluation** on the page drives the tasks (`bench.js`) of the chosen place, each from
a fresh start with an empty map. The apartment has twelve: seven goals, an
exploration, and four goals with three people walking around. The office has
eight: four, one and three. With your own navigation connected, it and RNE's planners drive the same ones. The same runs
from the command line, several at a time:

```bash
web/robot_sim/build.sh
node web/robot_sim/bench/run.mjs --kind navigation --own ws://localhost:8765 --out results.json
```

`--seeds 1,2,3` (the default) sets the runs of each task; the seed sets the
sensors' noise. `--only bedroom,explore` picks tasks, `--place office` those of a place
(otherwise all), and `--no-rne` leaves out
RNE's planners. The page's runs are those of seeds 1, 2, ..., with the same numbers.

- **Success:** the navigation says it is done in time, and the robot really is
  within 25 cm of the goal. An exploration must have seen 55 m² of floor,
  or 90 m² in the office.
  Touching a person on the way fails the drive.
- **Time and distance** are simulated, and means over the successful drives.
  Compare them only where both succeed as often.
- **Bumps** into furniture are counted over all drives, and do not make a drive fail.
- A program that fails in one drive loses that drive, and the next one starts
  with a new connection. When nothing answers there any more, the evaluation stops.

`dwa_nav.py` and RNE's planners, `--seeds 1,2,3,4,5` (successes, time, distance,
bumps into furniture; nobody was touched):

| Task | Example | RNE |
| --- | --- | --- |
| living-room | 5/5 · 12.9 s · 5.3 m · 0 | 5/5 · 12.1 s · 5.3 m · 0 |
| behind | 5/5 · 10.2 s · 2.8 m · 0 | 5/5 · 9.7 s · 4.1 m · 0 |
| bedroom | 5/5 · 18.6 s · 7.7 m · 0 | 5/5 · 16.5 s · 7.4 m · 0 |
| kitchen | 5/5 · 24.6 s · 10.5 m · 0 | 5/5 · 22.7 s · 10.6 m · 0 |
| around-table | 5/5 · 13.7 s · 4.6 m · 0 | 5/5 · 25.5 s · 11.6 m · 0 |
| kitchen-to-bedroom | 5/5 · 19.8 s · 8.0 m · 0 | 5/5 · 25.8 s · 10.0 m · 0 |
| bedroom-to-shelf | 5/5 · 25.9 s · 10.2 m · 0 | 5/5 · 25.6 s · 11.9 m · 0 |
| explore | 5/5 · 41.9 s · 16.6 m · 0 | 5/5 · 35.4 s · 17.2 m · 0 |
| people-bedroom | 4/5 · 28.4 s · 10.0 m · 0 | 5/5 · 16.9 s · 7.5 m · 0 |
| people-kitchen | 5/5 · 31.6 s · 13.1 m · 0 | 5/5 · 24.0 s · 10.5 m · 0 |
| people-kitchen-to-bedroom | 3/5 · 42.8 s · 13.1 m · 0 | 5/5 · 33.3 s · 10.6 m · 0 |
| people-bedroom-to-shelf | 5/5 · 31.0 s · 12.1 m · 0 | 5/5 · 55.3 s · 19.2 m · 0 |
| office-room | 5/5 · 25.5 s · 10.3 m · 0 | 5/5 · 21.9 s · 10.2 m · 0 |
| office-next-room | 4/5 · 20.5 s · 8.2 m · 0 | 5/5 · 18.0 s · 8.2 m · 0 |
| office-cubicle | 5/5 · 32.4 s · 13.9 m · 0 | 5/5 · 28.4 s · 13.3 m · 0 |
| office-store | 3/5 · 79.6 s · 33.3 m · 0 | 5/5 · 54.9 s · 25.0 m · 0 |
| office-explore | 5/5 · 163.2 s · 53.8 m · 0 | 5/5 · 175.4 s · 77.4 m · 0 |
| office-people-room | 2/5 · 72.8 s · 26.0 m · 0 | 5/5 · 24.3 s · 10.2 m · 0 |
| office-people-cubicle | 0/5 · – · – · 0 | 5/5 · 51.7 s · 16.2 m · 0 |
| office-people-store | 1/5 · 40.4 s · 16.1 m · 0 | 5/5 · 72.8 s · 26.8 m · 0 |
| **All** | 82/100 · 36.7 s · 13.7 m · 0 | 100/100 · 37.5 s · 15.7 m · 0 |

In the apartment without people the tasks tell apart how fast a navigation is;
with people, and in the office, whether it arrives at all. The example keeps 6 cm
from everything when it plans, and so finds some of the office's narrow ways shut.
With people, the example takes its way for shut when someone stands in it, or has stood
there; RNE's waits for them, and gets there in all 35 drives with people, though the way round
can take long. In an earlier measurement 3 of the 35 failed. The seeds were also used while tuning. Five
runs of a task are few: a difference of one or two there says little.

## Evaluate pick and place

The same for **pick and place**: eight tasks in the apartment, the last with
three people walking around, and four in the office. The robot starts with an
empty map and does not know where the cubes are. In five tasks it picks a cube
up, off the floor or a low or high table; in seven it also puts it down at a
place on the floor or a table. A program that takes `pick` and `fetch` does the
same ones as RNE's.

```bash
node web/robot_sim/bench/run.mjs --kind pick-place --own ws://localhost:8765 --out results.json
```

- **Success:** the program says it is done in time, and a second later the cube
  really is where it should be: held at least 5 cm above where it lay, or let go
  within 15 cm of the place asked for, resting on the right surface. Touching a
  person fails the run.
- **Off the place** is how far from the place asked for the cube ended, a mean
  over the successful runs, as are time and distance. Bumps are of all runs.

`pick_place.py` and RNE's pick and place, `--seeds 1,2,3` (successes, time,
distance, off the place, bumps into furniture; nobody was touched):

| Task | Example | RNE |
| --- | --- | --- |
| pick-near | 3/3 · 19.3 s · 1.5 m · – · 0 | 3/3 · 22.3 s · 1.5 m · – · 0 |
| pick-floor | 3/3 · 31.9 s · 4.1 m · – · 0 | 3/3 · 32.5 s · 2.0 m · – · 0 |
| pick-high | 3/3 · 28.6 s · 5.9 m · – · 0 | 3/3 · 29.1 s · 5.7 m · – · 0 |
| to-floor | 3/3 · 36.2 s · 2.7 m · 2.9 cm · 0 | 3/3 · 43.7 s · 2.7 m · 1.9 cm · 0 |
| to-low-table | 3/3 · 62.4 s · 9.1 m · 7.4 cm · 0 | 3/3 · 56.4 s · 6.5 m · 6.4 cm · 0 |
| to-high-table | 3/3 · 119.4 s · 28.0 m · 5.4 cm · 0 | 3/3 · 50.2 s · 9.1 m · 1.4 cm · 0 |
| from-far | 3/3 · 127.1 s · 33.6 m · 2.9 cm · 0 | 3/3 · 93.7 s · 23.1 m · 2.8 cm · 0 |
| people-to-floor | 3/3 · 52.9 s · 8.8 m · 5.4 cm · 0 | 3/3 · 72.9 s · 11.2 m · 3.2 cm · 0 |
| office-pick-floor | 3/3 · 29.5 s · 1.6 m · – · 0 | 3/3 · 26.2 s · 1.4 m · – · 0 |
| office-pick-low | 3/3 · 16.0 s · 0.7 m · – · 0 | 3/3 · 16.3 s · 0.6 m · – · 0 |
| office-to-room | 3/3 · 36.8 s · 4.2 m · 3.4 cm · 0 | 3/3 · 41.5 s · 4.4 m · 3.7 cm · 0 |
| office-to-desk | 3/3 · 76.7 s · 14.2 m · 3.6 cm · 0 | 3/3 · 64.1 s · 14.1 m · 2.5 cm · 0 |
| **All** | 36/36 · 53.1 s · 9.5 m · 4.4 cm · 0 | 36/36 · 45.8 s · 6.9 m · 3.1 cm · 0 |

Both succeed every time. Three runs of a task are few: that says little about how often one
would fail.

## Evaluate household things

The same for **household things**, whose sizes, places and turns differ from seed to
seed: in the apartment eight tasks to take one off where it stands, and two to tidy
up, five things and all eight; in the office, all four. A program that takes `pick`
and `tidy` does the same ones as RNE's.

```bash
node web/robot_sim/bench/run.mjs --kind household --own ws://localhost:8765 --out results.json
```

- **Success** is as for a cube, held at least 5 cm above where it stood. Tidying up
  succeeds when every thing lies on the floor within 40 cm of the place asked for.
  Something crushed is not picked up, and does not count as tidied up.
- **Things tidied** counts those there at the end, also of runs that failed.

`pick_place.py` and RNE's, `--seeds 1,2,3,4,5` (successes, time, distance, things
tidied, crushed, bumps into furniture):

| Task | Example | RNE |
| --- | --- | --- |
| take-can | 5/5 · 18.8 s · 1.4 m · – · 0 · 0 | 5/5 · 20.1 s · 1.3 m · – · 0 · 0 |
| take-paper-cup | 4/5 · 33.8 s · 3.5 m · – · 0 · 0 | 5/5 · 32.3 s · 3.8 m · – · 0 · 0 |
| take-sponge | 5/5 · 20.2 s · 1.6 m · – · 0 · 0 | 5/5 · 23.9 s · 1.5 m · – · 0 · 0 |
| take-ball | 5/5 · 25.0 s · 1.4 m · – · 0 · 0 | 5/5 · 23.3 s · 1.2 m · – · 0 · 0 |
| take-banana | 5/5 · 28.3 s · 1.9 m · – · 0 · 0 | 5/5 · 37.9 s · 2.3 m · – · 0 · 0 |
| take-snack-box | 2/5 · 22.9 s · 0.8 m · – · 0 · 0 | 5/5 · 26.3 s · 1.2 m · – · 0 · 0 |
| take-bottle | 0/5 · – · – · – · 0 · 0 | 5/5 · 58.5 s · 11.6 m · – · 0 · 0 |
| take-cup | 4/5 · 76.5 s · 16.7 m · – · 0 · 0 | 5/5 · 69.9 s · 15.9 m · – · 0 · 0 |
| tidy-five | 5/5 · 220.2 s · 28.2 m · 25/25 · 0 · 0 | 5/5 · 261.3 s · 31.1 m · 25/25 · 0 · 0 |
| tidy-all | 0/5 · – · – · 31/40 · 0 · 14 | 5/5 · 539.0 s · 85.5 m · 40/40 · 0 · 0 |
| office-tidy | 0/5 · – · – · 15/20 · 0 · 0 | 5/5 · 425.5 s · 102.9 m · 20/20 · 0 · 0 |
| **All** | 35/55 · 58.5 s · 7.3 m · 71/85 · 0 · 14 | 55/55 · 138.0 s · 23.5 m · 85/85 · 0 · 0 |

RNE's succeeds in all 55 runs; none of the things is crushed. How long it takes to find a
single thing is partly luck: the cup took between 63 s and 76 s. The example takes things from above only, and never took
the bottle; nor does it get everywhere on the high tables and in the office. The seeds were also used while tuning.

## People

**People walking around** (0 to 3; `people` in the options) puts people on
routes through the place (`sim/src/people.rs`). The robot is not told about
them: the LiDAR sees their legs, and the depth camera what is in view. The page
shows them as they really are.

- They walk at 0.55 to 0.8 m/s, faster than the base. Speeds and starting places
  come from the seed.
- A person stops for the robot, or for another person, less than a metre ahead,
  and turns back after 2 to 4 s. Nobody walks into a robot that stands still, so
  a contact is the robot's doing. Standing, they put their feet together, and do not
  squeeze past a robot they nearly touch. They do not step aside. In the office's
  corridor they keep to the north side, which leaves the robot just room to pass.

## Apartment visuals

The page shows the worker's shapes immediately. Each body gets a local
[generated model](models/PROVENANCE.md) as its download finishes. A missing or
invalid file leaves the original shapes in place. Restart shares downloads,
geometry, materials and textures. A late result can only replace shapes on a
body still in the scene. The office and the people have no models, and stay
shapes.

Both goal and placement clicks use the closest fixed collider in the view,
excluding the transparent walls. These shapes remain available for picking
after the artwork loads. Trim, robot parts and loose items cannot intercept
the ray. A table hit stays on the table plane even when a cube is in the way.
Destination markers use the heights supplied by the worker.

The sensor images, LiDAR, contact and replay all use the original simulation.
The artwork only affects the orbit view.

## Files

- `sim/`: the standalone crate `rne_robot_sim` (Rapier 0.22 from
  `third_party/rapier3d`, `rne_slam`, `rne_nav`, `rne_explore`). It is built to
  WebAssembly by `build.sh` (wasm-bindgen, `--target no-modules`) and tested
  natively. `src/lib.rs` is the worker's API.
- `bridge.js`: your own program in place of the built-in ones (above), over
  `bridge_client.js`, the connection it shares with `web/lidar_sim` and
  `web/vio_sim`. `sim/src/own.rs` makes the frames and takes the answers.
- `sim/src/things.rs`, `grasp.rs`, `tidy.rs`: the household things, measuring and taking
  them, and tidying up.
- `sim/src/look.rs`, `detect.rs`, `perception.rs`: what things look like to a camera, telling
  them apart, and remembering them. `things.js` draws the household things, without files.
- `bench.js`: the evaluation's tasks and scoring (above), for the page and for
  `bench/run.mjs`, the command line.
- `worker.js`: runs the simulation in a Web Worker and paces it.
- `app.js`, `index.html`: the page, in English and Japanese (`?lang=ja`).
- `vendor/three.js`: three.js r186, `OrbitControls` and `GLTFLoader`, limited to the
  classes in `tools/three_entry.js` and bundled by `tools/make_three.sh`. MIT, see
  `vendor/three.LICENSE`.

## Build and test

```bash
web/robot_sim/build.sh                       # sim/ -> pkg/ (wasm-bindgen)
python3 -m http.server -d web 8000           # then open http://localhost:8000/robot_sim/
(cd web/robot_sim/sim && cargo test --release --locked)
node --test web/robot_sim/robot_sim.test.mjs  # after build.sh: your own programs, and the evaluation
python3 web/robot_sim/tools/check_models.py  # after build.sh, with NumPy and Node.js
node web/robot_sim/tools/scene.cjs --smoke  # headless pose and status digests
```

The tests (`sim/tests/robot_sim.rs`) check that:

- the base drives 1.2 m on its wheels on command, straight and on the floor;
- the gripper lifts the red cube off the coffee table by friction, carries it
  while the base drives, and drops it when opened;
- the robot reaches the bedroom from the living room on its own map, with
  under 10 cm of SLAM error and no bumps;
- a goal pose on top of the coffee table fails instead of being tried forever;
- the heading estimate stays within 0.02 rad over a minute of standing still;
- a held cube moves less than 3 mm in the hand over a minute of jerky turning;
- exploration maps over 55 m² of the apartment, with no bumps;
- the robot finds the red cube on the coffee table, carries it through the
  doorway and puts it on the dining table, within 30 cm of the spot asked for
  and standing on the top;
- it fetches the red cube to a spot on the floor within 10 cm, and the green
  cube from the dining table, between the chairs, to the coffee table. These
  three need three of four seeds to succeed with at most one bump each: the
  physics is chaotic, and its floating point (libm) can differ between
  platforms, so a single run is not the same everywhere;
- putting down with an empty hand fails;
- the hand camera's top-face fit gives a cube's centre and turn (unit tests in
  `sim/src/perception.rs`).
- of two seeds each of the can, the paper cup, the sponge, the ball and the banana,
  at least nine of ten are lifted and none of those crushed; the bottle is taken from the side in
  two of three; all the strength of the fingers crushes a paper cup;
- it tidies up three things, in two of three seeds at least;
- an outside program can take tidying up, hold the hand level or close the fingers
  along a direction, and set how hard they squeeze;
- the brakes hold against a shove, and leave no force once the robot drives off;
- the shape of a box, and which ways to take it are free, come out of points
  (unit tests in `sim/src/grasp.rs`);
- an outside navigation is told what the robot knows and nothing more, drives the
  base to a goal, is scored by the truth, and moves nothing once it is done;
- people walk clear of the furniture, never into a standing robot, and the LiDAR
  sees them; driving into one counts; the robot gets past them to another room;
- in the office, the robot gets down the passage to the store without a bump, and past
  people to a cubicle, and nobody kicks it away;
- a run repeats exactly;
- the depth camera never sees the robot;
- a box whose narrow side points at a wall gets pushed round and taken;
- searching the office, the robot does not go back and forth;
- tidying up, a thing goes to another place when there is no way to the first;
- the far side of a table seen only in part is looked at before driving off;
- exploring, the robot takes nothing for a thing that it is not.

`build.sh` does not run wasm-opt, because binaryen 108 breaks wasm-bindgen's
externref table.

## Limits

- The robot and its sensors are generic, not a model of a product.
- The physical gripper and arm retain their simple box links.
- The robot knows the colours and usual sizes of the things beforehand, and there is one
  of each kind. Its cameras see plain colours and simple markings in changing light, with
  noise, but no shadows, reflections or fine texture, and nothing else of the same
  colours and size is lying about: a real detector has a harder time.
- Cubes are taken from above only, by their known size. A household thing has
  to have a side of under 8 cm, and nothing but tables, boxes and floor around it:
  the robot does not take things out of a heap, a drawer or a shelf.
- A crushed thing stays as large in the simulation, and is only drawn narrower.
- What the page draws of the household things is finer than what the robot's cameras see and
  its fingers touch: a cup is solid there, and lettering is left out.
- Pick and place succeeds in nearly every run but not all. Over 36 seeds of
  four fetches each (red cube to the dining table and to the floor, green cube
  to the coffee table, yellow cube to the desk), 142 of 144 runs, natively and
  before the robot told things apart by looks,
  ended with the cube within 35 cm of the spot asked for, and none dropped it.
  The seeds were also used while tuning. Both failures were the green cube
  between the chairs, which can be reached from hardly more than one place.
- The fingertips can brush the surface while putting a cube down, which counts
  as a bump.
- A table's edge that the base camera has not had in view is not on the map. Exploring, the
  robot turns in under one in about one run of fifty, and touches it.
- The apartment and the office are fixed plans.
- Finding a cube in the office can take minutes of searching.
