"""Gymnasium steering task backed by the project's native CPU simulator."""

import os
from pathlib import Path

import gymnasium as gym
import numpy as np

from _vd_rl import Simulator, SteeringPolicy


class DrivingEnv(gym.Env):
    metadata = {"render_modes": ["rgb_array"], "render_fps": 10}

    def __init__(self, map_name="cedar", destination=2, traffic=True, sensor="ideal",
                 speed_policy="", max_steps=1500, render_mode=None, control="steering"):
        if sensor not in ("ideal", "stereo") or render_mode not in (None, "rgb_array"):
            raise ValueError("Expected ideal/stereo observations and optional rgb_array rendering")
        if type(max_steps) is not int or max_steps <= 0:
            raise ValueError("max_steps must be a positive integer")
        if control not in ("steering", "joint"):
            raise ValueError("Expected steering or joint control")
        self.joint = control == "joint"
        root = Path(os.environ.get("VSLAM_ROOT", "../Visual-SLAM"))
        python = os.environ.get("VSLAM_PYTHON") or str(root / ".venv/bin/python")
        self._sim = Simulator(map_name, traffic, str(speed_policy),
                              python if sensor == "stereo" else "", str(root), self.joint)
        self.destinations = self._sim.destinations
        self.destination = destination
        self.max_steps = max_steps
        self.render_mode = render_mode
        self.action_space = gym.spaces.Box(-1., 1., (2 if self.joint else 1,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-1., 1., (26 if self.joint else 7,), dtype=np.float32)
        self._done = True

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self._done = True
        if self._sim is None:
            raise RuntimeError("Environment is closed")
        options = options or {}
        if options.keys() - {"destination", "offset_m", "yaw_rad"}:
            raise ValueError("Unknown reset option")
        goal = options.get("destination", self.destination)
        if goal is None:
            goal = int(self.np_random.integers(len(self.destinations)))
        if not isinstance(goal, (int, np.integer)) or not 0 <= goal < len(self.destinations):
            raise ValueError("Destination index outside this map")
        episode_seed = int(self.np_random.integers(2**31)) if seed is None else int(seed) % 2**31
        x, _, _, info = self._sim.reset(episode_seed, int(goal), options.get("offset_m", 0.),
                                       options.get("yaw_rad", 0.))
        self._steps = 0
        self._done = False
        self._episode = {"seed": episode_seed, "destination": int(goal)}
        return np.asarray(x, dtype=np.float32), info | self._episode

    def _active(self):
        if self._done:
            raise gym.error.ResetNeeded("Call reset() before starting a new episode")

    def reference_action(self):
        """Explicit pure pursuit comparator for evaluation only."""
        self._active()
        return np.array(self._sim.reference(), dtype=np.float32)

    def step(self, action):
        self._active()
        action = np.asarray(action)
        if action.shape != self.action_space.shape or action.dtype.kind not in "iuf":
            raise ValueError(f"Expected numeric controls of shape {self.action_space.shape}")
        x, reward, terminated, info = self._sim.step(float(action[0]), float(action[1]) if self.joint else 0.)
        self._steps += 1
        truncated = not terminated and self._steps >= self.max_steps
        if truncated:
            info["outcome"] = "time_limit"
        self._done = terminated or truncated
        return np.asarray(x, dtype=np.float32), reward, terminated, truncated, info | self._episode

    def render(self):
        if self.render_mode == "rgb_array":
            if self._sim is None or not hasattr(self, "_episode"):
                raise gym.error.ResetNeeded("Reset before rendering")
            return self._sim.render()

    def close(self):
        self._done = True
        self._sim = None


gym.register("Vautonomous-Steering-v0", entry_point="learning.rl:DrivingEnv")
gym.register("Vautonomous-Drive-v0", entry_point="learning.rl:DrivingEnv", kwargs={"control": "joint"})
