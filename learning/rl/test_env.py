"""Exercise the real compiled module. No SLAM checkout is required for ideal tests."""

import math
import tempfile
import unittest
from pathlib import Path

import gymnasium as gym
from gymnasium.utils.env_checker import check_env
import numpy as np

from . import DrivingEnv, SteeringPolicy


class TestDrivingEnv(unittest.TestCase):
    def test_registered_environments(self):
        for task in ("Steering", "Drive"):
            with gym.make(f"Vautonomous-{task}-v0") as env:
                check_env(env.unwrapped)

    def test_deterministic_reset_and_isolation(self):
        with DrivingEnv(destination=None) as first, DrivingEnv(destination=None) as second:
            def run(env):
                x, meta = env.reset(seed=18, options={"offset_m": .25, "yaw_rad": -.1})
                self.assertTrue(env.observation_space.contains(x))
                path = [meta]
                for a in [.25, -.5, 0.] * 12:
                    path.append(env.step([a])[4])
                return path

            one = run(first)
            self.assertEqual(one, run(second))
            self.assertEqual(one, run(first))

    def test_joint_speed_braking_and_timeout(self):
        with DrivingEnv(control="joint", destination=0, max_steps=2) as env:
            with self.assertRaises(gym.error.ResetNeeded):
                env.step([0., 0.])
            x, _ = env.reset(seed=5)
            self.assertEqual(x.shape, (26,))
            _, reward, done, cut, info = env.step([0., 1.])
            self.assertFalse(done or cut)
            self.assertAlmostEqual(info["applied_mps"], x[-1] * 10, places=5)
            self.assertLess(info["applied_mps"], info["requested_mps"])
            self.assertGreater(info["speed_mps"], 0)
            self.assertAlmostEqual(reward, info["progress_m"] - .02 -
                                   .01 * (10 - info["applied_mps"]))
            _, _, done, cut, info = env.step([0., -1.])
            self.assertEqual((done, cut, info["outcome"]), (False, True, "time_limit"))
            self.assertEqual(info["speed_mps"], 0.)
            with self.assertRaises(gym.error.ResetNeeded):
                env.step([0., 1.])

    def test_invalid_inputs_and_departure(self):
        with DrivingEnv(destination=0, traffic=False) as env:
            for options in ({"destination": 5}, {"offset_m": math.inf}, {"yaw_rad": .31}, {"foo": 1}):
                with self.assertRaises(ValueError):
                    env.reset(options=options)
            env.reset(seed=5)
            for action in ([1.1], [-1.1], [np.nan], [np.inf], 1., [0., 0.]):
                with self.assertRaises(ValueError):
                    env.step(action)
            for _ in range(80):
                x, reward, done, cut, info = env.step([1.])
                if done or cut:
                    break
            self.assertTrue(done and not cut)
            self.assertEqual(info["outcome"], "departure")
            self.assertLess(reward, -39)
            self.assertTrue(env.observation_space.contains(x))
            with self.assertRaises(gym.error.ResetNeeded):
                env.step([0.])

    def test_reference_and_render(self):
        with DrivingEnv(map_name="circuit", render_mode="rgb_array") as env:
            env.reset(seed=12, options={"destination": 0})
            image = env.render()
            self.assertEqual(image.shape, (540, 960, 3))
            self.assertEqual(image.dtype, np.uint8)
            self.assertGreater(image.std(), 1)
            for _ in range(180):
                x, reward, done, cut, info = env.step(env.reference_action())
                if done or cut:
                    break
            self.assertTrue(info["is_success"] and done and not cut)
            self.assertGreater(reward, 24)
            self.assertLess(info["goal_distance_m"], 1.5)
            self.assertLess(info["speed_mps"], .05)

    def test_joint_agent_can_stop_at_goal(self):
        with DrivingEnv(destination=0, control="joint") as env:
            env.reset(seed=41)
            for _ in range(200):
                _, _, done, cut, info = env.step([0., 1.])
                if done or cut:
                    break
            self.assertTrue(done and info["is_success"])
            self.assertEqual(info["applied_mps"], 0.)

    def test_checkpoint_schema(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder) / "weights"
            for text in ("", "VD_STEER_1 1 2", "VD_STEER_1 nan 1 2 3 4", "VD_STEER_1 1 2 3 4 5 6"):
                p.write_text(text)
                with self.assertRaises(ValueError):
                    SteeringPolicy(str(p))
            p.write_text("VD_STEER_1 1 2 3 4 5")
            policy = SteeringPolicy(str(p))
            self.assertAlmostEqual(policy([0., .25, 0., 0., 0., 1., 1.]), .5)
            self.assertEqual(policy([-1.] * 7), -1.)
