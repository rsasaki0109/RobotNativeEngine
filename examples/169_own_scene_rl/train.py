#!/usr/bin/env python3
"""Train a policy on your own scene: drive a two-wheeled robot to a goal.

    rne-asset new my_sim
    python examples/169_own_scene_rl/train.py my_sim/main.rne.scene.toml

`ReachGoal` is the part to change for your robot and task. Its `reset` and `step`
return what Gymnasium's do, so it becomes a Gymnasium environment by inheriting
from `gymnasium.Env` and declaring its two spaces. The trainer is the
cross-entropy method in plain Python, so nothing else has to be installed.
"""

import argparse
import math
import random

import rne_py

WHEELS = ("left_wheel_joint", "right_wheel_joint")
MAX_WHEEL_RAD_S = 15.0
GOAL_RADIUS_M = 0.15


class ReachGoal:
    """Start at the origin, reach a random goal 0.8 to 1.6 m away in 6 seconds."""

    observation_size = 3
    action_size = 2

    def __init__(self, scene_path, robot="starter"):
        self.sim = rne_py.SceneSim(scene_path, hz=240)
        self.robot = robot
        missing = set(WHEELS) - set(self.sim.joint_names)
        if missing:
            raise SystemExit(
                f"this example drives {WHEELS}, but the scene has the joints "
                f"{self.sim.joint_names}; adapt WHEELS and ReachGoal to your robot"
            )

    def reset(self, seed=None):
        rng = random.Random(seed)
        self.sim.reset()
        distance_m = rng.uniform(0.8, 1.6)
        # To the left or right; the starter scene's box is straight ahead.
        angle_rad = rng.choice((-1, 1)) * rng.uniform(0.5, 2.0)
        self.goal = (distance_m * math.cos(angle_rad), distance_m * math.sin(angle_rad))
        self.distance_m, observation = self._observe()
        return observation, {}

    def step(self, action):
        targets = {
            wheel: MAX_WHEEL_RAD_S * max(-1.0, min(1.0, value))
            for wheel, value in zip(WHEELS, action)
        }
        # Hold each action for 12 physics steps: a 20 Hz policy.
        self.sim.step(velocities=targets, steps=12)
        before_m = self.distance_m
        self.distance_m, observation = self._observe()
        reached = self.distance_m < GOAL_RADIUS_M
        reward = before_m - self.distance_m + (1.0 if reached else -0.005)
        out_of_time = self.sim.time_s >= 6.0
        return observation, reward, reached, out_of_time, {}

    def _observe(self):
        """Distance to the goal, and its direction as the robot sees it."""
        (x, _, z), rotation = self.sim.body_pose(self.robot)
        # The robot's forward axis (its URDF's +X) on the floor.
        qx, qy, qz, qw = rotation
        forward_x = 1.0 - 2.0 * (qy * qy + qz * qz)
        forward_z = 2.0 * (qx * qz - qw * qy)
        dx, dz = self.goal[0] - x, self.goal[1] - z
        distance_m = math.hypot(dx, dz)
        ahead = (dx * forward_x + dz * forward_z) / distance_m
        right = (dz * forward_x - dx * forward_z) / distance_m
        # `self.sim.lidar_ranges_m()` would add what the LiDAR sees.
        return distance_m, [ahead, right, distance_m]


def act(weights, observation):
    """One linear layer with a bias, squashed to -1..1."""
    inputs = [*observation, 1.0]
    rows = (weights[i : i + len(inputs)] for i in range(0, len(weights), len(inputs)))
    return [math.tanh(sum(w * v for w, v in zip(row, inputs))) for row in rows]


def evaluate(env, weights, seeds):
    """Mean return, and the share of episodes that reached the goal."""
    total, successes = 0.0, 0
    for seed in seeds:
        observation, _ = env.reset(seed=seed)
        done = False
        while not done:
            observation, reward, reached, out_of_time, _ = env.step(act(weights, observation))
            total += reward
            done = reached or out_of_time
        successes += reached
    return total / len(seeds), successes / len(seeds)


def train(env, generations, population, rng):
    """Cross-entropy method: sample policies, keep the best quarter, repeat."""
    size = env.action_size * (env.observation_size + 1)
    mean, spread = [0.0] * size, [1.0] * size
    for generation in range(generations):
        seeds = [rng.randrange(2**32) for _ in range(4)]
        policies = [[rng.gauss(m, s) for m, s in zip(mean, spread)] for _ in range(population)]
        scores = [evaluate(env, policy, seeds)[0] for policy in policies]
        ranked = sorted(range(population), key=lambda i: scores[i], reverse=True)
        elite = [policies[i] for i in ranked[: population // 4]]
        mean = [sum(column) / len(elite) for column in zip(*elite)]
        spread = [
            0.05 + math.sqrt(sum((v - m) ** 2 for v in column) / len(elite))
            for column, m in zip(zip(*elite), mean)
        ]
        print(f"generation {generation + 1:2}: best return {scores[ranked[0]]:.2f}", flush=True)
    return mean


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("scene", help="a .rne.scene.toml, such as my_sim/main.rne.scene.toml")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--smoke", action="store_true", help="only check that training runs")
    args = parser.parse_args()

    env = ReachGoal(args.scene)
    held_out = range(20)
    generations, population = (2, 8) if args.smoke else (8, 32)
    untrained = [0.0] * (env.action_size * (env.observation_size + 1))
    print(f"before training: {evaluate(env, untrained, held_out)[1]:.0%} of goals reached")
    weights = train(env, generations, population, random.Random(args.seed))
    result = evaluate(env, weights, held_out)
    print(f"after training: {result[1]:.0%} of goals reached")
    if evaluate(env, weights, held_out) != result:
        raise SystemExit("the same policy and seeds gave a different result")
    if not args.smoke and result[1] < 0.9:
        raise SystemExit("training did not reach 90%")


if __name__ == "__main__":
    main()
