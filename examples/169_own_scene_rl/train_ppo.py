#!/usr/bin/env python3
"""Train the robot of `train.py` with Stable-Baselines3 PPO, scenes in parallel.

    pip install gymnasium stable-baselines3
    rne-asset new my_sim
    python examples/169_own_scene_rl/train_ppo.py my_sim/main.rne.scene.toml

`ReachGoalEnv` is an ordinary Gymnasium environment, so any library that takes
one can use it. `ThreadVecEnv` steps many of them at once in one process.
"""

import argparse
import os
import time
from concurrent.futures import ThreadPoolExecutor

import gymnasium
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.vec_env import DummyVecEnv, VecMonitor

from train import ReachGoal, save_episode


class ReachGoalEnv(gymnasium.Env):
    """`ReachGoal` with the two spaces and the array types Gymnasium wants."""

    metadata = {"render_modes": []}

    def __init__(self, scene_path):
        self.task = ReachGoal(scene_path)
        shape = (ReachGoal.observation_size,)
        self.observation_space = gymnasium.spaces.Box(-np.inf, np.inf, shape, np.float32)
        self.action_space = gymnasium.spaces.Box(-1.0, 1.0, (ReachGoal.action_size,), np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        # Episodes after a seeded one differ, but repeat with the same first seed.
        observation, info = self.task.reset(seed=int(self.np_random.integers(2**32)))
        return np.array(observation, np.float32), info

    def step(self, action):
        observation, reward, terminated, truncated, info = self.task.step(action.tolist())
        return np.array(observation, np.float32), reward, terminated, truncated, info


class ThreadVecEnv(DummyVecEnv):
    """`DummyVecEnv` that steps its environments on threads.

    Physics and LiDAR scans run in parallel because `SceneSim` lets other threads
    work meanwhile. Each environment has its own scene, so results do not depend on
    the number of threads.
    """

    def __init__(self, env_fns, threads=None):
        super().__init__(env_fns)
        self.pool = ThreadPoolExecutor(threads or os.cpu_count())

    def step_wait(self):
        results = self.pool.map(self._step_one, range(self.num_envs))
        for index, (observation, reward, done, info) in enumerate(results):
            self._save_obs(index, observation)
            self.buf_rews[index] = reward
            self.buf_dones[index] = done
            self.buf_infos[index] = info
        return (
            self._obs_from_buf(),
            self.buf_rews.copy(),
            self.buf_dones.copy(),
            list(self.buf_infos),
        )

    def _step_one(self, index):
        env = self.envs[index]
        observation, reward, terminated, truncated, info = env.step(self.actions[index])
        done = terminated or truncated
        info["TimeLimit.truncated"] = truncated and not terminated
        if done:
            info["terminal_observation"] = observation
            observation, self.reset_infos[index] = env.reset()
        return observation, reward, done, info

    def close(self):
        self.pool.shutdown()
        super().close()


def check_threads(scene_path):
    """Threads must give exactly what one environment after another gives."""
    runs = []
    for vec_env in (DummyVecEnv, ThreadVecEnv):
        envs = vec_env([lambda: ReachGoalEnv(scene_path)] * 4)
        envs.seed(0)
        envs.reset()
        rng = np.random.default_rng(0)
        # Longer than an episode, so resets are covered.
        steps = [envs.step(rng.uniform(-1.0, 1.0, (4, 2)))[:3] for _ in range(150)]
        runs.append([np.stack(values) for values in zip(*steps)])
        envs.close()
    if not all(np.array_equal(a, b) for a, b in zip(*runs)):
        raise SystemExit("threads changed the result")


def success_rate(model, env, episodes):
    """Share of goals that the policy, without exploration noise, reaches."""
    successes = 0
    for seed in range(episodes):
        observation, _ = env.reset(seed=seed)
        done = False
        while not done:
            action, _ = model.predict(observation, deterministic=True)
            observation, _, reached, out_of_time, _ = env.step(action)
            done = reached or out_of_time
        successes += reached
    return successes / episodes


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("scene", help="a .rne.scene.toml, such as my_sim/main.rne.scene.toml")
    parser.add_argument("--envs", type=int, default=16)
    parser.add_argument("--timesteps", type=int, default=100_000)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", help="save the policy here, as a Stable-Baselines3 .zip")
    parser.add_argument("--record", help="save an episode of the result as this .rne-recording")
    parser.add_argument("--smoke", action="store_true", help="only check that training runs")
    args = parser.parse_args()
    timesteps, rollout, episodes = (512, 32, 2) if args.smoke else (args.timesteps, 128, 20)

    single = ReachGoalEnv(args.scene)
    check_env(single)
    if args.smoke:
        check_threads(args.scene)
    envs = VecMonitor(ThreadVecEnv([lambda: ReachGoalEnv(args.scene)] * args.envs))
    model = PPO(
        "MlpPolicy", envs, n_steps=rollout, batch_size=256, gamma=0.98, seed=args.seed, device="cpu"
    )
    print(f"before training: {success_rate(model, single, episodes):.0%} of goals reached")
    started = time.perf_counter()
    model.learn(timesteps)
    elapsed_s = time.perf_counter() - started
    print(f"{model.num_timesteps} steps in {elapsed_s:.0f} s")
    rate = success_rate(model, single, episodes)
    print(f"after training: {rate:.0%} of goals reached")
    envs.close()
    if args.output:
        model.save(args.output)
    if args.record:

        def policy(observation):
            return model.predict(np.array(observation, np.float32), deterministic=True)[0].tolist()

        save_episode(single.task, policy, args.record)
    if not args.smoke and rate < 0.9:
        raise SystemExit("training did not reach 90%")


if __name__ == "__main__":
    main()
