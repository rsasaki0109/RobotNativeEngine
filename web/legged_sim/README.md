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

These are single runs, at the levels 4, 6, 8, 10 and 14 cm for the bumps, 6, 8,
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
