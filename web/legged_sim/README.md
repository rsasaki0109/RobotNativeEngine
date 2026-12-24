# Legged robot simulator

A browser page, on Pages at
<https://rsasaki0109.github.io/RobotNativeEngine/legged_sim/>, with a Unitree
Go2 on slopes, steps, stairs and bumps. It walks with RNE's feedback trot in
RNE's own contact physics. You drive it, push it, change its gait and the
ground, and see where it falls. Or your own program walks it, from its sensors
alone. Nothing is installed or downloaded at run time.

## What runs

One WebAssembly module, `sim/` (Rust), steps the robot in a worker
(`worker.js`); the page (`app.js`, three.js) draws it and passes on the controls. In Node, 10 s of walking take
about 0.2 s.

- **Physics:** `rne_locomotion`'s `QuadrupedTerrainSim` at 500 Hz: the Go2's
  articulated body (16.087 kg) with hard contacts and an exact friction cone.
  The robot moves only by its 12 joint motors, within their torque limits, and
  holds the ground only by friction. Its body, hips and thighs touch the ground
  too, so it can lie on it after a fall.
- **Gait:** `rne_locomotion`'s `TrotController`. Diagonal pairs of legs step in
  turn, and each foot lands where it catches the difference between the speed
  asked for and the speed measured. It reads the body's true position, speed
  and lean, with no sensor noise, and does not know the ground ahead.
- **Courses** (`sim/src/course.rs`): 20 × 8 m height fields, sampled every 4 cm,
  so a riser slopes over 4 cm. The robot starts 15 m from the finish. The bumps
  have 20 shapes to choose from.
- **Falls:** it has fallen when it leans more than 57° or its body is less than
  12 cm above the ground. Its joints then go limp until you set it back on its
  feet.

The same settings give the same run. The page keeps the course, its difficulty
and the friction in its address, so a link opens the same course.

## What the built-in gait can do

Whether it reaches the finish by itself within 60 s, with the usual gait and a friction of
0.8:

| Course | Finishes at every speed from 0.3 to 0.9 m/s | Finishes at 0.5 m/s | At 0.5 m/s, does not finish |
| --- | --- | --- | --- |
| Bumps (one shape) | up to 10 cm | up to 14 cm (the highest) | – |
| Slope | up to 12° | up to 12° | 16°: falls |
| Steps | up to 4 cm | up to 8 cm | 10 cm: gets stuck |
| Stairs | up to 4 cm | up to 6 cm | 8 cm: gets stuck |

These are single runs, and a little luck is in them: started a few centimetres
elsewhere, some end otherwise (see [the evaluation](#evaluate-a-gait)). They are at the levels 4, 6, 8, 10 and 14 cm for the bumps, 6, 8,
10, 12 and 16° for the slope, and 3, 4, 5, 6, 8 and 10 cm for steps and stairs.
At 0.5 m/s on level ground it withstood a push of 15 N·s from the side (0.1 s
long) and fell at 20 N·s.

## Your own gait

Press **Connect** under **Your own gait** and a program on your machine has the
12 motors. The page sends it what the robot's sensors measure (`sim/src/own.rs`)
and waits for the answer, so a slow program slows the simulation and misses
nothing:

- **It gets**, 100 times a second or at a rate of its choice from 50 to 500: the
  joints' angles, rates and torques, the ground's force on each foot, the IMU at
  500 Hz with its own attitude estimate, and the speed asked for. All but the
  torques have noise, and the IMU has biases, drawn from the seed. It is never sent the
  body's true position, speed or lean, nor the shape of the ground.
- **It answers** with an angle, a rate, a stiffness, a damping and an extra torque
  for each motor, as a real Go2's low-level commands do.

The [protocol and an example to start from](../bridge/README.md#your-own-gait)
are in `web/bridge`. The example, `trot_gait.py`, is about 220 lines of numpy. It
estimates its speed from its feet and the IMU, and finishes at every speed from
0.3 to 0.9 m/s on bumps up to 14 cm, slopes up to 16°, and steps and stairs up to
6 cm (the levels of the table above and 20°; single runs again). At 8 cm of
steps and stairs it finishes at some speeds, at 10 cm at none. Unlike the
built-in gait it lifts its feet 9 cm instead of 7, leans with the slope it
finds, and stops a foot that meets the ground early. Walking at 0.5 m/s on
level ground it withstood a push of 20 N·s from the side and fell at 25.

With both on one machine an answer took 2 ms in Chromium, enough for four times
real time.

## Evaluate a gait

**Run the evaluation** on the page walks sixteen tasks (`bench.js`), each on a
fresh simulation: one that follows commands, thirteen courses to the finish, and
two that push. With your own gait connected, it and RNE's walk the same ones. The
same runs from the command line, several at a time:

```bash
web/legged_sim/build.sh
node web/legged_sim/bench/run.mjs --own ws://localhost:8765 --out results.json
```

`--seeds 1,2,3` (the default) sets the runs of each task. The seed sets where the robot
starts (up to 30 cm along the course, 20 cm across and 3° of heading from the usual
place), the bumps, the sensors' noise and when the pushes come. `--only stairs-6,slope-16`
picks tasks, and `--no-rne` leaves out RNE's gait. The page's runs are those of
seeds 1, 2, ..., with the same numbers.

- **Success** on a course: it reaches the finish without a fall, in 1.5 times what
  the speed asked for would need. The speed is 0.5 m/s, and 0.9 in `fast`; the friction is
  0.8, and 0.25 in `slippery`. In `commands` it must stay up for 34 s of walking in every
  direction and turning, within 15 cm/s and 0.3 rad/s of the command (root mean
  square).
- **Pushes** of 5, 10, 15... up to 40 N·s come from alternate sides every 3 s until it falls. The
  strongest one withstood is the result, and 15 N·s are a success.
- **Speed error** is the root mean square difference between the command and the
  true speed, averaged over about a stride. The command's ramps are in it.
- **Cost of transport** is the motors' positive mechanical work per weight and
  distance. The heat in the motors is not in it.
- Speed error and cost are means over the successful runs without pushes. Compare them only
  where both succeed as often.
- A program that fails in one run loses that run, and the next one starts with a
  new connection. When nothing answers there any more, the evaluation stops.

The two do not get the same: RNE's gait reads the body's true speed and lean,
your own gait only its sensors. `trot_gait.py` and RNE's, `--seeds 1,2,3,4,5`
(successes, speed error and cost of transport, or the push withstood):

| Task | trot_gait.py | RNE |
| --- | --- | --- |
| commands | 5/5 · 11.6 cm/s · 0.68 | 5/5 · 9.9 cm/s · 0.33 |
| fast | 5/5 · 10.4 cm/s · 0.41 | 5/5 · 7.5 cm/s · 0.19 |
| slippery | 5/5 · 7.7 cm/s · 0.43 | 5/5 · 3.6 cm/s · 0.16 |
| bumps-6 | 5/5 · 5.0 cm/s · 0.46 | 5/5 · 4.1 cm/s · 0.21 |
| bumps-14 | 5/5 · 5.1 cm/s · 0.49 | 4/5 · 11.4 cm/s · 0.33 |
| slope-12 | 5/5 · 4.9 cm/s · 0.52 | 4/5 · 6.9 cm/s · 0.27 |
| slope-16 | 5/5 · 4.9 cm/s · 0.56 | 0/5 · – · – |
| slope-20 | 5/5 · 5.0 cm/s · 0.59 | 0/5 · – · – |
| steps-4 | 5/5 · 5.1 cm/s · 0.49 | 5/5 · 5.9 cm/s · 0.24 |
| steps-6 | 5/5 · 5.2 cm/s · 0.54 | 5/5 · 9.2 cm/s · 0.29 |
| steps-8 | 3/5 · 5.7 cm/s · 0.59 | 4/5 · 17.9 cm/s · 0.43 |
| stairs-4 | 5/5 · 5.2 cm/s · 0.48 | 5/5 · 6.0 cm/s · 0.23 |
| stairs-6 | 5/5 · 5.2 cm/s · 0.52 | 2/5 · 17.1 cm/s · 0.38 |
| stairs-8 | 4/5 · 5.5 cm/s · 0.56 | 0/5 · – · – |
| push-standing | 4/5 · 14.0 N·s | 0/5 · 10.0 N·s |
| push-walking | 4/5 · 14.0 N·s | 4/5 · 14.0 N·s |
| **All** | 75/80 · 6.2 cm/s · 0.52 · 14.0 N·s | 53/80 · 8.4 cm/s · 0.27 · 12.0 N·s |

RNE's gait follows commands on easy ground more closely, at half the work. It does not
lean with a slope nor feel for the ground, and so falls or gets stuck on the
steeper courses. Five runs of a task are few: a difference of one or two there
says little.

## Limits

- The sensors have no delay, and the foot forces are the contacts', not a
  pressure sensor's.

- A foot feels a riser only once its centre is over it, a limit of
  `rne_locomotion`'s sphere contacts.
- The body touches the ground at points and spheres on its collision shapes.
- The robot does not touch itself.
- It gets back on its feet by being placed there, not by standing up.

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
