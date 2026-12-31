"""Humanoid Party from Python: the six games of the Unitree G1.

    from humanoid_party import Party

    with Party("bar", seed=3) as game:
        seen, info = game.reset()
        while True:
            seen, reward, won_or_lost, time_up, info = game.step([0.0])
            if won_or_lost or time_up:
                break

`reset` and `step` give what Gymnasium's do. With Gymnasium installed,
`gymnasium_env(...)` wraps a game for the usual libraries. Only the standard
library is needed otherwise. Build the games first:

    cargo build --release -p humanoid_party --example 178_humanoid_party

Run as a program it plays at random and prints how that went, or, with
`--record FILE`, also writes every step as a line of JSON: data to learn a
world model from.
"""

import argparse
import json
import os
import random
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
KINDS = ("skill", "joints", "torques")


def program():
    """Where the games were built."""
    target = Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target"))
    return target / "release" / "examples" / "178_humanoid_party"


class Party:
    """One game. Actions are the numbers of `kind`: its skill, joint targets
    from -1 to 1, or torques in N m."""

    def __init__(self, game, kind="skill", seed=0, binary=None):
        if kind not in KINDS:
            raise ValueError(f"kind is one of {KINDS}")
        self.game, self.kind, self.seed = game, kind, seed
        self._process = subprocess.Popen(
            [str(binary or program()), "--serve"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
        )
        self.spec = self._start(seed)["spec"]

    def _ask(self, **question):
        self._process.stdin.write(json.dumps(question) + "\n")
        self._process.stdin.flush()
        line = self._process.stdout.readline()
        if not line:
            raise RuntimeError("the games have stopped")
        reply = json.loads(line)
        if "error" in reply:
            raise ValueError(reply["error"])
        return reply

    def _start(self, seed):
        self.seed = seed
        return self._ask(do="start", game=self.game, seed=seed)

    def games(self):
        """What every game is: seen numbers, skill, goal, scoring."""
        return self._ask(do="games")["games"]

    def bounds(self):
        """Lowest and highest value of each number of an action. The motors
        hold torques within their limits by themselves."""
        if self.kind == "skill":
            return [(part["low"], part["high"]) for part in self.spec["skill"]]
        reach = 1.0 if self.kind == "joints" else 150.0
        return [(-reach, reach)] * len(self.spec["joints"])

    def reset(self, seed=None):
        """Lays the game out anew: for `seed`, or as before."""
        return self._start(self.seed if seed is None else seed)["seen"], {}

    def step(self, action):
        """One action: 1/50 s, or 1/500 s for torques."""
        turn = self._ask(do="play", **{self.kind: [float(value) for value in action]})
        end = turn["outcome"]["end"]
        info = {name: turn[name] for name in ("score", "events", "time_s", "outcome")}
        return turn["seen"], turn["reward"], end in ("won", "lost"), end == "over", info

    def close(self):
        self._process.stdin.close()
        self._process.wait()
        self._process.stdout.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def gymnasium_env(game, kind="skill", seed=0, binary=None):
    """The game as a `gymnasium.Env` with box spaces. Every reset without a
    seed takes the next layout."""
    import gymnasium
    import numpy

    class PartyEnv(gymnasium.Env):
        metadata = {"render_modes": []}

        def __init__(self):
            self.party = Party(game, kind, seed, binary)
            self.next_seed = seed
            low, high = numpy.array(self.party.bounds(), dtype=numpy.float32).T
            self.action_space = gymnasium.spaces.Box(low, high)
            count = len(self.party.spec["observation"])
            self.observation_space = gymnasium.spaces.Box(-numpy.inf, numpy.inf, (count,))

        def reset(self, *, seed=None, options=None):
            super().reset(seed=seed)
            if seed is not None:
                self.next_seed = seed
            seen, info = self.party.reset(self.next_seed)
            self.next_seed += 1
            return numpy.array(seen, dtype=numpy.float32), info

        def step(self, action):
            seen, reward, ended, time_up, info = self.party.step(action)
            return numpy.array(seen, dtype=numpy.float32), reward, ended, time_up, info

        def close(self):
            self.party.close()

    return PartyEnv()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("game")
    parser.add_argument("--kind", choices=KINDS, default="skill")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--record", type=argparse.FileType("w"))
    args = parser.parse_args()
    dice = random.Random(args.seed)
    with Party(args.game, args.kind, args.seed) as game:
        for episode in range(args.seed, args.seed + args.episodes):
            seen, _ = game.reset(episode)
            total, over, action, steps = 0.0, False, None, 0
            while not over:
                if steps % 10 == 0:
                    action = [dice.uniform(low, high) for low, high in game.bounds()]
                then, reward, ended, time_up, info = game.step(action)
                if args.record:
                    line = {"episode": episode, "seen": seen, "action": action,
                            "reward": reward, "then": then, "ended": ended}
                    args.record.write(json.dumps(line) + "\n")
                seen, over = then, ended or time_up
                total += reward
                steps += 1
            print(f"{args.game} seed {episode}: {info['outcome']}, "
                  f"{info['score']:.0f} points, reward {total:.1f}, {steps} steps")


if __name__ == "__main__":
    main()
