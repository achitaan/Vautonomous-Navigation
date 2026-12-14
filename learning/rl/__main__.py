"""Reward-only policy search and paired evaluation for the steering environment."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from . import DrivingEnv, SteeringPolicy

DEFAULT = Path("build/rl")


def rollout(env, seed, goal, offset, yaw, policy, trace=None):
    x, _ = env.reset(seed=seed, options={"destination": goal, "offset_m": offset, "yaw_rad": yaw})
    total = peak = squared = travel = travel_last = 0.
    steps = 0
    while True:
        action = env.reference_action() if policy is None else [policy(x)]
        x, reward, terminated, truncated, info = env.step(action)
        steps += 1
        total += reward
        error = info["cross_track_m"]
        peak = max(peak, abs(error))
        squared += error * error
        travel += abs(info["steering_rad"] - travel_last)
        travel_last = info["steering_rad"]
        if trace is not None:
            trace.append(dict(**info, reward=reward, target=float(action[0])))
        if terminated or truncated:
            return dict(seed=seed, goal=goal, offset_m=offset, yaw_rad=yaw, steps=steps,
                        outcome=info["outcome"], final_mode=info["speed_mode"], reward=total, peak_m=peak,
                        rms_m=math.sqrt(squared / steps), wheel_travel_rad=travel,
                        miss_m=info["goal_distance_m"])


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def train(args):
    """Cross-entropy method. All candidates face the same starts within one generation."""
    rng = np.random.default_rng(args.seed)
    mean, std = np.zeros(5), np.ones(5)
    elite_count = max(2, args.population // 5)
    history = []
    steps = 0
    # Train on bends and straight approaches. Keep Lake Haven and North Lookout
    # out of policy search. No demonstrations, reference actions or vision required.
    with DrivingEnv(traffic=False) as env:
        for generation in range(args.generations):
            batch = [(100 + generation, goal, rng.uniform(-.65, .65), rng.uniform(-.12, .12))
                     for goal in (0, 1, 2)]
            pool = rng.normal(mean, std, (args.population, len(mean)))
            pool[0] = mean
            scores = []
            arrivals = 0
            for weights in pool:
                def policy(x):
                    return max(-1., min(1., float(weights @ x[:5])))

                trials = [rollout(env, *case, policy) for case in batch]
                steps += sum(t["steps"] for t in trials)
                arrivals += sum(t["outcome"] == "arrived" for t in trials)
                scores.append(sum(t["reward"] for t in trials) / len(batch))
            elite = pool[np.argsort(scores)[-elite_count:]]
            mean = .25 * mean + .75 * elite.mean(axis=0)
            std = np.maximum(.025, .25 * std + .75 * elite.std(axis=0))
            history.append(dict(generation=generation + 1, steps=steps, candidates=args.population,
                                arrivals=arrivals, trials=len(batch) * args.population,
                                mean_return=float(np.mean(scores)), best_return=max(scores)))
            print(f"{generation + 1:2}  mean return {np.mean(scores):7.2f}  "
                  f"arrivals {arrivals}/{history[-1]['trials']}  steps {steps}", flush=True)
    path = args.out / "steering.txt"
    path.write_text("VD_STEER_1\n" + " ".join(format(w, ".17g") for w in mean) + "\n")
    SteeringPolicy(str(path))
    write_csv(args.out / "training.csv", history)
    print(f"Saved {path}")


def evaluate(args):
    learned = SteeringPolicy(str(args.checkpoint))
    rows = []
    with DrivingEnv(map_name=args.map, sensor=args.sensor, traffic=not args.empty,
                    speed_policy=args.speed_policy, max_steps=args.max_steps) as env:
        goals = args.destinations or list(range(len(env.destinations)))
        for seed in args.seeds:
            rng = np.random.default_rng(seed)
            starts = {i: (rng.uniform(-.6, .6), rng.uniform(-.1, .1))
                      for i in range(len(env.destinations))}
            for goal in goals:
                if goal not in starts:
                    raise ValueError(f"No destination {goal} on {args.map}")
                offset, yaw = (0., 0.) if args.centered else starts[goal]
                for name, policy in [("zero", lambda x: 0.), ("reference", None), ("rl", learned)]:
                    if name == "zero" and args.sensor == "stereo":
                        continue
                    trace = [] if args.trace else None
                    trial = rollout(env, seed, goal, offset, yaw, policy, trace)
                    rows.append(dict(map=args.map, sensor=args.sensor, traffic=not args.empty,
                                     speed_policy=args.speed_policy or "expert", policy=name, **trial))
                    if trace:
                        write_csv(args.out / f"{args.map}-{args.sensor}-{seed}-{goal}-{name}.csv", trace)
                    print(f"{seed} {env.destinations[goal]:18} {name:10} {trial['outcome']:14} "
                          f"RMS {trial['rms_m']:.3f} m  return {trial['reward']:.2f}", flush=True)
    write_csv(args.out / f"{args.map}-{args.sensor}.csv", rows)
    summary = {}
    for name in sorted({r["policy"] for r in rows}):
        trials = [r for r in rows if r["policy"] == name]
        arrived = [r for r in trials if r["outcome"] == "arrived"]
        summary[name] = dict(episodes=len(trials), arrivals=len(arrived),
                             collisions=sum(r["outcome"] == "collision" for r in trials),
                             mean_return=sum(r["reward"] for r in trials) / len(trials),
                             mean_arrival_rms_m=(sum(r["rms_m"] for r in arrived) / len(arrived)
                                                 if arrived else None))
    print(json.dumps(summary, indent=2))


def positive(value):
    result = int(value)
    if result <= 0:
        raise argparse.ArgumentTypeError("Expected a positive integer")
    return result


def main():
    parser = argparse.ArgumentParser(prog="./sim rl")
    sub = parser.add_subparsers(required=True)
    fit = sub.add_parser("train", help="Train on three Cedar Valley routes using episodic returns")
    fit.add_argument("--generations", type=positive, default=16)
    fit.add_argument("--population", type=positive, default=32)
    fit.add_argument("--seed", type=int, default=17)
    fit.add_argument("--out", type=Path, default=DEFAULT)
    fit.set_defaults(run=train)
    test = sub.add_parser("evaluate", help="Compare checkpoint and pure pursuit on matched episodes")
    test.add_argument("--checkpoint", type=Path, default=DEFAULT / "steering.txt")
    test.add_argument("--map", default="cedar")
    test.add_argument("--sensor", choices=("ideal", "stereo"), default="ideal")
    test.add_argument("--seeds", type=int, nargs="+", default=[901, 902, 903])
    test.add_argument("--destinations", type=int, nargs="+")
    test.add_argument("--empty", action="store_true")
    test.add_argument("--centered", action="store_true")
    test.add_argument("--trace", action="store_true")
    test.add_argument("--speed-policy", default="", help="Optional imitation weights for speed")
    test.add_argument("--max-steps", type=positive, default=3000)
    test.add_argument("--out", type=Path, default=DEFAULT)
    test.set_defaults(run=evaluate)
    args = parser.parse_args()
    if args.run == train and args.population < 4:
        parser.error("Use at least four candidates")
    args.out.mkdir(parents=True, exist_ok=True)
    args.run(args)


if __name__ == "__main__":
    main()
