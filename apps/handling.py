"""Score a single drive against its logged route. Simulator poses are used only here."""

import argparse
import csv
import gzip
import json
import math
import os
from pathlib import Path
from statistics import fmean
from tempfile import mkdtemp
import subprocess


def segments(points):
    for a, b in zip(points, points[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length:
            yield a[0], a[1], dx / length, dy / length, length


def errors(pose, path):
    """Project onto the closest segment, separating lateral error from overshoot."""
    best = math.inf
    cross = 0
    for x, y, tx, ty, length in path:
        dx, dy = pose["x"] - x, pose["y"] - y
        along = max(0, min(length, tx * dx + ty * dy))
        d2 = (dx - along * tx) ** 2 + (dy - along * ty) ** 2
        if d2 < best:
            best = d2
            cross = tx * dy - ty * dx
    return math.sqrt(best), cross


def rms(xs):
    return math.sqrt(fmean(x * x for x in xs))


def score(key, source, folder):
    data = subprocess.check_output(
        ["build/vd_world", "41"], env=dict(os.environ, VD_MAP=key)
    )
    world = json.loads(data)
    with (gzip.open if source.suffix == ".gz" else open)(source, "rt") as stream:
        # Changing goal or pausing the lab can republish a camera exposure.
        frames = {}
        for line in stream:
            s = json.loads(line)
            if s["frame"] not in (len(frames), len(frames) + 1) or s["frame"] < 1:
                raise ValueError("Expected one continuous drive")
            if s["frame"] in frames and (
                s["camera_ns"] != frames[s["frame"]]["camera_ns"]
                or s["ego"] != frames[s["frame"]]["ego"]
            ):
                raise ValueError("Mismatched duplicate exposure")
            if s.get("path_frame") == 1:
                s["path"] = frames[1]["path"]
            frames[s["frame"]] = s
    if not frames:
        raise ValueError("Empty drive")
    first, last = frames[1], frames[len(frames)]
    goal = world["destinations"][first["goal"]]
    pavement = [s for road in world["roads"] for s in segments(road["points"])]
    rows = []
    path = previous = None
    for i, s in enumerate(frames.values()):
        if (
            s["frame"] != i + 1
            or abs(s["time"] - i / 10) > 0.001
            or s["goal"] != first["goal"]
            or s["source"] != first["source"]
            or s["manual"]
            or s["policy"] != first["policy"]
            or s.get("steering_policy") != first.get("steering_policy")
        ):
            raise ValueError("Expected one autonomous 10 Hz drive to one goal")
        if (
            s["source"] == "Gazebo"
            and s["camera_ns"] - first["camera_ns"] != i * 100_000_000
        ):
            raise ValueError("Missing Gazebo exposure")
        if s["path"] and previous != s["path"]:
            previous = s["path"]
            path = list(segments(previous))
        if not path:
            raise ValueError("Missing route")
        p, e = s["ego"], s["estimate"]
        error, cross = errors(p, path)
        road_error, _ = errors(p, pavement)
        rows.append(
            dict(
                frame=i + 1,
                time=s["time"],
                x=p["x"],
                y=p["y"],
                yaw=p["yaw"],
                speed=p["speed"],
                est_x=e["x"],
                est_y=e["y"],
                tracking=int(s["tracking"]),
                collision=int(s["collision"]),
                intervention=int(s["veto"]),
                mode=s["mode"],
                reason=s["reason"],
                wall_ms=s["latency"],
                camera_ns=s["camera_ns"],
                route_error_m=round(error, 5),
                cross_track_m=round(cross, 5),
                road_center_m=round(road_error, 5),
                steer_request_deg=round(math.degrees(s["command_steer"]), 5),
                lane_matched=int(s.get("lane", {}).get("matched", False)),
            )
        )
    end = rows[-1]
    miss = math.dist((end["x"], end["y"]), goal["point"][:2])
    contact = any(r["collision"] for r in rows)
    summary = dict(
        map=world["name"],
        destination=goal["name"],
        goal=first["goal"],
        simulator=first["source"],
        policy=first["policy"],
        frames=len(rows),
        sim_s=end["time"],
        tracking=sum(r["tracking"] for r in rows),
        lane_matches=sum(r["lane_matched"] for r in rows),
        peak_cross_track_m=max(abs(r["cross_track_m"]) for r in rows),
        rms_cross_track_m=rms(r["cross_track_m"] for r in rows),
        peak_road_center_m=max(r["road_center_m"] for r in rows),
        offroad_frames=sum(r["road_center_m"] > 3.65 for r in rows),
        peak_request_deg=max(abs(r["steer_request_deg"]) for r in rows),
        xy_rmse_m=rms(
            math.hypot(r["x"] - r["est_x"], r["y"] - r["est_y"]) for r in rows
        ),
        goal_error_m=miss,
        final_speed_mps=end["speed"],
        final_reason=last["reason"],
        contact=contact,
        success=not contact
        and last["reason"] == "at destination"
        and abs(end["speed"]) < 0.05
        and miss <= 1.5,
    )
    if "steering_policy" in first:
        summary["steering_policy"] = first["steering_policy"]
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / "trace.csv").open("w") as f:
        writer = csv.DictWriter(f, fieldnames=list(end), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    # Identical routes can be longer than the DEFLATE window. Retain the
    # exact coordinates once and explicitly reference the first exposure.
    for s in frames.values():
        if s is not first and s["path"] == first["path"]:
            del s["path"]
            s["path_frame"] = 1
    content = "".join(
        json.dumps(s, separators=(",", ":")) + "\n" for s in frames.values()
    )
    (folder / "snapshots.jsonl.gz").write_bytes(
        gzip.compress(content.encode(), mtime=0)
    )
    (folder / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def run(goals):
    """Repeat the closed-loop Cedar tests with the same per-goal budgets."""
    base = Path(mkdtemp(prefix="handling-", dir="build"))
    print("Saving recordings in", base, flush=True)
    passed = True
    for goal in goals:
        budget = (700, 700, 700, 1250, 1030)[goal]
        path = base / f"cedar-{goal}.jsonl"
        with path.open("w") as log:
            subprocess.run(
                [
                    "build/vd_drive",
                    "--runtime",
                    "",
                    "--policy",
                    "build/policy.bin",
                    "--map",
                    "cedar",
                    "--seed",
                    "41",
                    "--destination",
                    str(goal),
                    "--frames",
                    str(budget),
                ],
                stdout=log,
                check=True,
                env={**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"},
            )
        result = score("cedar", path, base / str(goal))
        passed &= result["success"]
        print(
            "{destination}   success={success}   peak lateral={peak_cross_track_m:.2f} m   "
            "goal error={goal_error_m:.2f} m   contact={contact}   "
            "over threshold={offroad_frames} frames".format(**result),
            flush=True,
        )
    return passed


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    batch = commands.add_parser(
        "run", help="Run the five Cedar drives or select goals by index"
    )
    batch.add_argument("goals", type=int, nargs="*", metavar="GOAL")
    single = commands.add_parser("score", help="Score a recorded drive")
    single.add_argument("map")
    single.add_argument("log", type=Path)
    single.add_argument("folder", type=Path)
    args = parser.parse_args()
    if args.action == "run":
        if any(i not in range(5) for i in args.goals):
            parser.error("Cedar Valley has destination indices 0 to 4")
        raise SystemExit(0 if run(args.goals or range(5)) else 1)
    print(json.dumps(score(args.map, args.log, args.folder), indent=2))
