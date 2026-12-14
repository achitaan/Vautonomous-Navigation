# Reinforcement learning in the driving simulator

Run commands from the project root. `./sim rl setup` creates an isolated Python environment in `build/rl-venv` and compiles the optional C++20 extension in `build/rl-native`. It requires Python 3.11 or newer with headers and venv, a C++ compiler and Make. Repeat setup after changing C++. The ideal sensor needs no ROS, Docker, GPU, model download or Visual-SLAM checkout.

```bash
./sim rl setup
./sim rl test
./sim rl train
./sim rl evaluate
```

Training saves a new `build/rl/steering.txt` and `training.csv`. Evaluation writes per-episode CSV files. Use `--out` for another directory. The archived checkpoint in [results/rl](../../results/rl/) stays fixed. Both tasks use the simulator's own road maps, traffic, car dynamics, directed route planner and collision checks.

## Gymnasium API

Use `build/rl-venv/bin/python` from the project root. Importing `learning.rl` registers both tasks.

```python
import gymnasium as gym
from learning.rl import SteeringPolicy

policy = SteeringPolicy("results/rl/steering.txt")
with gym.make("Vautonomous-Steering-v0", map_name="cedar", destination=2) as env:
    obs, info = env.reset(seed=41)
    total = 0.0
    while True:
        obs, reward, terminated, truncated, info = env.step([policy(obs)])
        total += reward
        if terminated or truncated:
            print(info["outcome"], total, info["goal_distance_m"])
            break
```

| Task | Normalized continuous action | Observation |
| --- | --- | --- |
| `Vautonomous-Steering-v0` | One steering target, positive left, scaled by 0.52 rad | 7 values |
| `Vautonomous-Drive-v0` | Steering followed by speed. Speed maps from [−1, 1] to [0, 10] m/s | 26 values |

The steering task uses the rules-based driver for speed by default. Pass `speed_policy="build/policy.bin"` to use imitation. In the joint task the second action requests speed directly. The existing supervisor limits it for bends, traffic, stopping distance, controls, tracking quality and arrival. Compare `requested_mps` and `applied_mps` in the returned info. Neither task learns the global route. The supplied trainer and checkpoint are for the steering task only.

The first seven float32 values are signed lateral correction divided by 2 m, signed heading correction in radians, lateral components of preview points 3, 6 and 12 m along the planned lane divided by each preview distance, estimated speed divided by 10 m/s and tracking confidence. Preview extends along the final tangent at a stop. The joint task appends the [18 driving features](../../core/driving/policy.hpp) divided in order by `10, 12, 1, 60, 60, 60, 10, 60, 10, 60, 60, 60, 60, 1.5, 60, 1, 5, 1`, then the supervised speed ceiling divided by 10 m/s. Values are clipped to [−1, 1]. The policy never receives expert labels. Keep evaluation fields in `info`, including the true position error, out of the policy input.

Use `map_name="cedar"`, `"circuit"`, `"highlands"` or a custom map. Destination indices come from `env.unwrapped.destinations`. Use `destination=None` for random goals, or override `destination`, `offset_m` (±1 m) and `yaw_rad` (±0.3 rad) through `reset(options=...)`. Set `traffic=False` to clear actors. With `render_mode="rgb_array"`, `render()` returns the left camera as a 540 × 960 RGB array. Each environment owns its simulation state.

## Reward and stopping

Each step advances 0.1 simulated seconds. Reward is signed progress along the route in metres minus 0.02 per step, 0.18 times squared rear-axle route error in metres, 0.015 times squared steering rate in radians per second, and 0.01 times the amount of speed clipped in m/s. The score uses the start route and a local projection window. Steering input uses the driver's current plan.

Arrival adds 25 and requires a declared destination stop, speed below 0.05 m/s and true goal distance at most 1.5 m. Collision, route error above 1.8 m, lost tracking, a missed stop or planner halt terminate with a 40-point penalty. The default 1,500-step budget truncates an unfinished episode. Reset after either flag. Contact covers sampled overlap with traffic and barriers. The scoring model does not check every roadside object or traffic rule.

## Training and evaluation

Cross-entropy policy search starts with five zero-mean unit-variance Gaussian coefficients. The steering action is the clipped dot product with the first five observations. Each generation tests the mean and 31 sampled candidates on the same three randomized starts. The best six returns update the mean and standard deviation with a weight of 0.75 and a standard deviation floor of 0.025. No pure pursuit targets enter the training loop. The built-in `reference_action()` is for comparison.

Fast training uses exact simulated localization, nearby actor states and facing traffic controls in a 40 m range. It excludes traffic during fitting and uses it during evaluation. For actual image feedback, run the ordinary `./sim setup` first, then select `sensor="stereo"`. This runs the CPU renderer and the existing Visual-SLAM worker with lane registration. If the worker fails, the episode cannot continue with ideal observations.

```bash
./sim rl evaluate --map highlands
./sim rl evaluate --map circuit
./sim rl evaluate --sensor stereo --seeds 41 --destinations 0 2 --centered \
    --speed-policy build/policy.bin --max-steps 700 --trace
./sim drive --cpu --destination 2 --rl-steering results/rl/steering.txt
```

The last command runs the separate native simulator with the archived checkpoint. Omit `--rl-steering` to restore pure pursuit. For a Gazebo experiment, use `./sim lab --destination 2 --rl-steering results/rl/steering.txt` after the Docker setup. Gym training and the archived RL tests use CPU dynamics. Gazebo steering transfer remains unverified.

In **Results → RL steering**, export the paired trials or choose **Inspect RL steering → Pathfinding**. The five displayed terms sum to the steering request before saturation. The map ring shows the pure pursuit reference. The native replay and Gymnasium stereo trials are separate drives with different step histories. Compare controllers within each experiment. See [page 14 of the paper](../../paper/Vautonomous-Driving.pdf#page=14) for the measured tradeoffs.
