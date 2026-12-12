"""Pack a scored Gazebo drive and optional timestamp-matched chase video for offline use."""

import argparse
import csv
import gzip
import json
from pathlib import Path
import subprocess
import tempfile
import zipfile


def archive(folder, source, video=None, width=800, quality=76):
    # Commands issued while paused may repeat the same exposure.
    frames = {}
    for line in source.read_text().splitlines():
        s = json.loads(line)
        frames[s["frame"], s["camera_ns"]] = s
    with (folder / "trace.csv").open() as stream:
        trace = list(csv.DictReader(stream))
    for s, r in zip(frames.values(), trace, strict=True):
        if (
            s["source"] != "Gazebo"
            or s["frame"] != int(r["frame"])
            or s["time"] != float(r["time"])
            or s["ego"]["x"] != float(r["x"])
            or s["estimate"]["y"] != float(r["est_y"])
            or (int(r["camera_ns"]) and int(r["camera_ns"]) != s["camera_ns"])
        ):
            raise ValueError("Snapshots do not match scored trace")
    data = "".join(json.dumps(s, separators=(",", ":")) + "\n" for s in frames.values())
    (folder / "snapshots.jsonl.gz").write_bytes(gzip.compress(data.encode(), mtime=0))
    if video:
        with tempfile.TemporaryDirectory() as tmp:
            subprocess.run(
                [
                    "ffmpeg",
                    "-loglevel",
                    "error",
                    "-i",
                    str(video),
                    "-vf",
                    f"scale={width}:-2",
                    "-c:v",
                    "libwebp",
                    "-quality",
                    str(quality),
                    "-start_number",
                    "1",
                    tmp + "/%05d.webp",
                ],
                check=True,
            )
            images = sorted(Path(tmp).glob("*.webp"))
            if len(images) != len(trace):
                raise ValueError("Expected one video frame per exposure")
            with zipfile.ZipFile(folder / "chase.zip", "w") as z:
                for i, image in enumerate(images, 1):
                    z.writestr(zipfile.ZipInfo(f"{i:04}.webp"), image.read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "folder", type=Path, help="Directory containing the scored trace.csv"
    )
    parser.add_argument("source", type=Path, help="One drive.jsonl")
    parser.add_argument("--video", type=Path)
    parser.add_argument("--width", type=int, default=800)
    parser.add_argument("--quality", type=int, default=76)
    archive(**vars(parser.parse_args()))
