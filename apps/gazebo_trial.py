"""Score a headless or desktop Gazebo drive, optionally keeping an independent ROS video."""

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import subprocess
import time

COLUMNS = (
    "frame",
    "time",
    "x",
    "y",
    "speed",
    "est_x",
    "est_y",
    "tracking",
    "collision",
    "intervention",
    "mode",
    "reason",
    "wall_ms",
    "camera_ns",
)


def score(path, folder, world, goal=0):
    rows = []
    with path.open() as stream:
        for line in stream:
            s = json.loads(line)
            p, e = s["ego"], s["estimate"]
            if s["source"] != "Gazebo" or s["goal"] != goal:
                raise ValueError(
                    "Expected one Gazebo drive to the specified destination"
                )
            if rows and rows[-1][0] == s["frame"] and rows[-1][-1] == s["camera_ns"]:
                # Pausing republishes the last exposure without stepping physics.
                rows.pop()
            rows.append(
                (
                    s["frame"],
                    s["time"],
                    p["x"],
                    p["y"],
                    p["speed"],
                    e["x"],
                    e["y"],
                    int(s["tracking"]),
                    int(s["collision"]),
                    int(s["veto"]),
                    s["mode"],
                    s["reason"],
                    s["latency"],
                    s.get("camera_ns", 0),
                )
            )
    if not rows or any(
        i != row[0] - 1 or abs(row[1] - i / 10) > 0.001 for i, row in enumerate(rows)
    ):
        raise ValueError("missing frames or inconsistent timestamps")
    target = world["destinations"][goal]
    dest = target["point"][:2]
    if any(b[-1] - a[-1] != 100_000_000 for a, b in zip(rows, rows[1:])):
        raise ValueError("Missing or unsynchronized stereo exposures")
    end = rows[-1]
    goal_error = math.dist(dest, end[2:4])
    hits = sum(row[8] for row in rows)
    summary = dict(
        map=world["name"],
        destination=target["name"],
        goal=goal,
        frames=len(rows),
        tracking=sum(row[7] for row in rows),
        sim_s=end[1],
        wall_mean_ms=statistics.mean(row[12] for row in rows),
        xy_rmse_m=math.sqrt(
            statistics.mean(math.dist(row[2:4], row[5:7]) ** 2 for row in rows)
        ),
        goal_error_m=goal_error,
        final_speed_mps=end[4],
        contact=bool(hits),
        success=bool(
            not hits
            and end[11] == "at destination"
            and abs(end[4]) < 0.05
            and goal_error <= 1.5
        ),
    )
    with (folder / "trace.csv").open("w") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(COLUMNS)
        out.writerows(rows)
    (folder / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(summary)
    return rows


def record(folder):
    # The chase camera observes the experiment. Its images are never delivered
    # to the car. Timestamps, not process or file order, associate the video.
    name = folder.name
    cmd = [
        "docker",
        "exec",
        "-i",
        "vautonomous-cedar",
        "bash",
        "-ec",
        'source /opt/ros/humble/setup.bash; exec python3 -Bu - "$1"',
        "recorder",
        "/ws/" + name,
    ]
    with Path("apps/spectator.py").open() as src:
        recorder = subprocess.Popen(cmd, stdin=src)
    for _ in range(200):
        if (folder / "ready").exists():
            return recorder
        if recorder.poll() is not None:
            raise RuntimeError("ROS recorder exited")
        time.sleep(0.1)
    recorder.terminate()
    raise TimeoutError(
        "No spectator stream. Start with VD_SPECTATOR=1 ./docker/drive.sh start"
    )


def video(folder, rows):
    for i, row in enumerate(rows):
        path = folder / f"{row[-1]}.jpg"
        if not path.is_file():
            raise RuntimeError(f"No matching ROS video frame for timestamp {row[-1]}")
        (folder / f"view{i:04d}.jpg").symlink_to(path.name)
    subprocess.run(
        [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-framerate",
            "10",
            "-i",
            str(folder / "view%04d.jpg"),
            "-c:v",
            "libx264",
            "-preset",
            "medium",
            "-pix_fmt",
            "yuv420p",
            "-crf",
            "16",
            "-movflags",
            "+faststart",
            str(folder / "Cedar-Valley.mp4"),
        ],
        check=True,
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--destination", type=int, default=0)
    ap.add_argument("--frames", type=int, default=200)
    ap.add_argument("--exe", default="build/vd_drive")
    ap.add_argument("--from-log", type=Path)
    args = ap.parse_args()
    if args.video and args.from_log:
        ap.error("--video requires a new capture")
    world_path = Path("build/gazebo/active-world.json")
    world = json.loads(world_path.read_text())
    if not 0 <= args.destination < len(world["destinations"]) or args.frames < 1:
        ap.error("Invalid destination or frame budget")
    folder = Path("build/gazebo") / ("trial-" + str(time.time_ns()))
    folder.mkdir(parents=True)
    print("Saving trial to", folder, flush=True)
    path = args.from_log or folder / "drive.jsonl"
    (folder / "drive.jsonl.world").write_bytes(world_path.read_bytes())
    if not args.from_log:
        recorder = record(folder) if args.video else None
        try:
            with path.open("w") as out:
                subprocess.run(
                    [
                        args.exe,
                        "--gazebo",
                        "build/gazebo/drive.sock",
                        "--frames",
                        str(args.frames),
                        "--destination",
                        str(args.destination),
                        "--runtime",
                        str(folder / "previews"),
                        "--policy",
                        "build/policy.bin",
                    ],
                    check=True,
                    stdout=out,
                )
        finally:
            if recorder:
                (folder / "finish").touch()
                if recorder.wait(timeout=20) != 0:
                    raise RuntimeError("ROS capture failed")
    rows = score(path, folder, world, args.destination)
    if args.video:
        video(folder, rows)
