# Humanoid Party and Humanoid Sports

Six small games for a simulated Unitree G1, all in physics at 1000 Hz or more and all with
the same interface, for learning, planning and hand-written control alike.

![Six games at once: a snowboard run, the turning bar, stepping stones, archery, bowling and an obstacle race](../../docs/media/showcase-humanoid-party.gif)

```bash
cargo run --release -p humanoid_party --example 179_humanoid_party                   # all games, by the coach
cargo run --release -p humanoid_party --example 179_humanoid_party -- --game bar --seeds 8
cargo run --release -p humanoid_party --example 179_humanoid_party -- --game snowboard --gif
```

| Game | Series | Skill | Score | Won | Lost |
|---|---|---|---|---|---|
| `snowboard` | Party | `steer`, `flip` | 10 a gate, 2 a coin, 10 each second in the air, 50 a flip, up to 30 for speed | at the finish on its board | falls, or hits a tree |
| `bar` | Party | `jump` | 10 a round | stands after ten rounds, each faster | falls, or leaves the deck |
| `stones` | Party | `step_ahead`, `step_aside` | 10 a meter, up to 50 for speed | both feet on the far deck | falls into the water |
| `race` | Party | `step_ahead`, `jump`, `jump_far`, `vault` | 25 an obstacle, up to 100 for speed | stands at the finish | falls |
| `bowling` | Sports | `aim_aside`, `speed`, `throw` | 1 a pin, 10 more for a strike, 5 for a spare | 24 points in three frames | falls |
| `archery` | Sports | `aim_aside`, `aim_up`, `loose` | 1 to 10 an arrow | 30 points with five arrows | falls |

The seed lays out the game: gates, stones, walls, pins, targets, wind.

To play it on a phone, see [web/g1_party](../../web/g1_party/README.md).

## Interface

- **Observation**: the robot first, the same in every game (attitude, velocity, 23
  joint angles and rates), and then the game. `Match::spec` names every number with
  its unit and range.
- **Action**, one of three, which can be mixed within a game: `Skill` (the numbers
  above, at 50 Hz; whole-body control does the rest), `Joints` (targets for 23
  joints from -1 to 1, at 50 Hz) or `Torques` (N m, at 500 Hz).
- **Reward**: the growth of the game's worth (its score, scaled, and in some games
  the way made), less 0.05 for a second of full effort, and 5 more for a win or
  less for a failure.
- **End**: `Won`, `Lost` with the reason, or `Over` when time or tries are up.

The same seed and the same actions give the same game, bit for bit.

Who can play:

- **Learning**: `Match` implements `rne_ai::Episode`. From Python,
  `python/humanoid_party.py` gives `reset` and `step` as Gymnasium has them, and
  `gymnasium_env("bar")` with Gymnasium installed.
- **World models**: implement `players::WorldModel` (see, and imagine a step on),
  and `players::Dreamer` plans in it. `humanoid_party.py GAME --record FILE` writes
  steps to learn one from. A test wins the bar with a model of a few lines.
- **Control**: implement `players::Player`. `players::Coach` has a hand-made rule
  for each game.

## How well the coach plays

Layouts 0 to 11:

| Game | Won | Mean points |
|---|---|---|
| `bar` | 12 of 12 | 100.0 |
| `archery` | 12 of 12 | 45.7 |
| `bowling` | 12 of 12 | 38.2 |
| `snowboard` | 12 of 12 | 130.8 |
| `race` | 11 of 12 | 139.5 |
| `stones` | 7 of 12 | 56.3 |

## What it is not

- No policy was trained here. The skills are controllers and motions tuned by hand
  or by search, partly from examples 167, 169, 170 and 177.
- The robot reads its own state and the layout from the simulator, without noise.
- A rubber hand cannot grip: a spring holds the bowling ball at the fingertips, and
  pulls on the hand as much as on the ball. The arrow flies by its own equations
  from where the hands point; the string does not pull on the arms.
- In the snowboard run a player steers from 6 m to 94 m. Then the board goes
  straight over both jumps. The second one the skill can only land with a flip.
- On some layouts of the stepping stones the coach finds no way on, or falls.
