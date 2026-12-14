"""Build a self-contained telemetry viewer from the versioned experiment records."""

import base64
import csv
import gzip
import json
import html
import os
from pathlib import Path
import subprocess
import zipfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
os.chdir(ROOT)
DATA = ROOT / "results"
WEB = HERE.parent
STORE = ROOT / "build/telemetry"
STORE.mkdir(parents=True, exist_ok=True)


def number(x):
    if x == "":
        return None
    try:
        return int(x)
    except ValueError:
        try:
            return float(x)
        except ValueError:
            return x


def table(file):
    with (DATA / file).open() as f:
        return [{k: number(v) for k, v in row.items()} for row in csv.DictReader(f)]


def read(file):
    return json.loads((DATA / file).read_text())


def world(key):
    obj = json.loads(
        subprocess.check_output(["build/vd_world"], env={**os.environ, "VD_MAP": key})
    )
    obj["props"] = [
        p
        for p in obj["props"]
        if p["kind"] in ("barn", "house", "pine", "signal", "stop")
    ]
    return obj


def build():
    runs = []
    images = {}

    def add(group, label, source, summary, key="cedar", dest=0, **kwargs):
        rows = table(source)
        if summary.get("frames") is not None and len(rows) != summary["frames"]:
            raise ValueError(source)
        uid = source.removesuffix(".csv").replace("/", "-")
        runs.append(
            dict(
                id=uid,
                group=group,
                label=label,
                key=key,
                dest=dest,
                summary=summary,
                rows=rows,
                source=source,
                **kwargs,
            )
        )

    def attach_camera(base, code, detail):
        video = DATA / base / "chase.zip"
        if not video.exists():
            return None
        with zipfile.ZipFile(video) as media:
            names = sorted(media.namelist())
            assert names == ["%04d.webp" % i for i in range(1, len(detail) + 1)]
            images[code] = [base64.b64encode(media.read(k)).decode() for k in names]
        return code

    for code, label, key in [
        ("recorded", "Recorded drive", "cedar"),
        ("highlands_fuel", "Signal trial", "highlands"),
        ("highlands_inspector", "Decision trace", "highlands"),
        ("highlands_lab", "Live console", "highlands"),
        ("initial", "Initial scene", "cedar"),
        ("detailed", "Detailed scene A", "cedar"),
        ("highlands_drive", "Regional drive", "highlands"),
        ("highlands", "Startup check", "highlands"),
        ("circuit", "Startup check", "circuit"),
    ]:
        base = "gazebo/" + code + "/"
        test = code in ("highlands", "circuit")
        detail = []
        if not test:
            with gzip.open(DATA / base / "snapshots.jsonl.gz", "rt") as f:
                detail = [json.loads(line) for line in f]
            rows = table(base + "trace.csv")
            assert len(rows) == len(detail) and all(
                int(r["frame"]) == s["frame"]
                and r["x"] == s["ego"]["x"]
                and r["est_x"] == s["estimate"]["x"]
                for r, s in zip(rows, detail)
            )
        summary = {} if test else read(base + "summary.json")
        if code == "highlands_inspector":
            summary.update(read("handling/farm_before.json"))
        add(
            "Gazebo",
            label,
            base + "trace.csv",
            summary,
            key,
            dest=summary.get("goal", 0),
            detail=detail,
            video=attach_camera(base, code, detail),
            check=test,
        )
    for code, key, label in [
        ("farm", "highlands", "Steering update"),
        ("farm_early", "highlands", "Early steering test"),
        ("alder", "cedar", "Turn update"),
        ("alder_rl", "cedar", "RL steering"),
        ("alder_before", "cedar", "Before turn update"),
        ("farm_cpu", "cedar", "Lane alignment"),
        ("fuel_cpu", "cedar", "Signal approach"),
        ("lake_cpu", "cedar", "Junction update"),
        ("lake_blocked", "cedar", "Before junction update"),
        ("north_cpu", "cedar", "Lookout approach"),
        ("alder_gazebo", "highlands", "Village drive"),
        ("alder_gazebo_before", "highlands", "Before travel correction"),
    ]:
        base = "handling/" + code + "/"
        summary = read(base + "summary.json")
        with gzip.open(DATA / base / "snapshots.jsonl.gz", "rt") as f:
            detail = [json.loads(line) for line in f]
        # A repeated, 500-point route need only be embedded once in the viewer.
        for s, r in zip(detail, table(base + "trace.csv"), strict=True):
            assert s["frame"] == r["frame"] and s["ego"]["x"] == r["x"]
            assert "path" in s or (s is not detail[0] and s.get("path_frame") == 1)
        add(
            summary["simulator"],
            label,
            base + "trace.csv",
            summary,
            key,
            dest=summary["goal"],
            detail=detail,
            handling=code,
            video=attach_camera(base, code, detail),
        )
    for path, label in [
        ("release/", "Map update"),
        ("", "Original renderer"),
        ("pole_trial/", "Lamp repair"),
        ("association/", "Range gate"),
        ("arc_trial/", "Longer turn tangent"),
        ("turn_trial/", "Shorter turn trim"),
        ("quarry/", "Independent circuit"),
    ]:
        folder = "routes/" + path
        for r in table(folder + "summary.csv"):
            i = str(r["id"])
            add(
                "Route tests",
                label,
                folder + "route-" + i + ".csv",
                r,
                "circuit" if path == "quarry/" else "cedar",
                r["id"],
                lights=read(folder + "lights-" + i + ".json"),
            )
    for row in table("closed_loop/episodes.csv"):
        profile = row["profile"]
        label = {
            "low_res": "640 px",
            "learned": "Imitation",
            "expert": "Expert",
            "single_frame": "Single-exposure grid",
            "no_prediction": "No forecast",
        }[profile]
        add(
            "Short drives",
            label + " · " + str(row["seed"]),
            "closed_loop/" + profile + "-" + str(row["seed"]) + ".csv",
            row,
        )
    for r in table("vision/summary.csv"):
        label = {
            "clear960": "Clear · 960 px",
            "clear640": "Clear · 640 px",
            "traffic960": "Oncoming traffic",
            "dropout960": "Blank stereo pair",
        }[r["run"]]
        add("Vision", label, "vision/" + r["run"] + ".csv", r)
    updated = table("vision/association/summary.csv")[0]
    add("Vision", "Oncoming · updated", "vision/association/traffic960.csv", updated)
    policy = []
    for p, label in [("", "5 s forecast"), ("no_prediction/", "Current only")]:
        policy.extend(
            dict(forecast=label, **r) for r in table("policy/" + p + "episodes.csv")
        )
    return dict(
        runs=runs,
        images=images,
        worlds={m: world(m) for m in ["cedar", "circuit", "highlands"]},
        fixtures=table("vision/controls.csv"),
        policy=policy,
        training=read("policy/training.json"),
        rl=dict(
            history=table("rl/training.csv"),
            ideal=[row for key in ("cedar", "circuit", "highlands")
                   for row in table("rl/" + key + "-ideal.csv")],
            stereo=table("rl/cedar-stereo.csv"),
        ),
    )


def generate():
    db = build()
    parts = WEB / "node_modules"
    app = STORE / "app.js"
    subprocess.run(
        [
            str(parts / ".bin/esbuild"),
            str(HERE / "app.jsx"),
            "--bundle",
            "--minify",
            "--legal-comments=none",
            '--define:process.env.NODE_ENV="production"',
            "--loader:.woff2=dataurl",
            "--outfile=" + str(app),
        ],
        check=True,
    )
    licenses = "\n\n".join(
        p + "\n" + (parts / p / "LICENSE").read_text()
        for p in [
            "react",
            "react-dom",
            "scheduler",
            "lucide-react",
            "@fontsource/ibm-plex-mono",
            "@fontsource-variable/manrope",
        ]
    )
    data = json.dumps(db, separators=(",", ":"), allow_nan=False).replace(
        "<", r"\u003c"
    )
    page = (
        """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; font-src data:; img-src data: blob: 'self'; connect-src 'self' ws://127.0.0.1:* ws://localhost:*">
<link rel="icon" href="data:,"><title>Drive telemetry · Vautonomous</title><style>"""
        + app.with_suffix(".css").read_text()
        + """</style></head>
<body><div id="root"></div><noscript>Enable JavaScript to explore this local dataset.</noscript>
<script type="application/json" id="dataset">"""
        + data
        + """</script>
<pre hidden id="licenses">"""
        + html.escape(licenses)
        + """</pre><script>"""
        + app.read_text().replace("</script", r"<\/script")
        + """</script></body></html>"""
    )
    output = STORE / "Vautonomous-Telemetry.html"
    output.write_text(page)
    print(
        output,
        len(db["runs"]),
        "runs,",
        sum(len(r["rows"]) for r in db["runs"]),
        "frames,",
        len(db["policy"]),
        "policy trials",
    )


if __name__ == "__main__":
    generate()
