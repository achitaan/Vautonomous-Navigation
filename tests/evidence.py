"""Check all archived driving summaries against the compact per-frame traces."""
import csv
import gzip
import json
import math
import zipfile
from pathlib import Path
from statistics import mean

root=Path(__file__).resolve().parents[1]/'results'


def read(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def verify(trace, summary):
    assert len(trace)==int(summary['frames'])>0
    assert all(abs(float(r['time'])-i/10)<.0001 for i,r in enumerate(trace))
    rmse=math.sqrt(mean((float(r['est_x'])-float(r['x']))**2+
                        (float(r['est_y'])-float(r['y']))**2 for r in trace))
    assert abs(rmse-float(summary.get('rmse_xy_m',summary.get('xy_rmse_m'))))<.0001
    assert any(int(r['collision']) for r in trace)==bool(int(summary.get('collision',summary.get('contact'))))
    valid=sum(int(r['tracking']) for r in trace)
    if 'valid_ratio' in summary:
        assert abs(valid/len(trace)-float(summary['valid_ratio']))<.00001
    else:
        assert valid==summary['tracking']


closed=root/'closed_loop'
episodes=read(closed/'episodes.csv')
assert len(episodes)==50
for row in episodes:
    verify(read(closed/(row['profile']+'-'+row['seed']+'.csv')),row)
assert sum(int(row['arrived']) for row in episodes if row['profile']=='learned')==30
count=0
for path in sorted((root/'routes').rglob('summary.csv')):
    rows=read(path)
    assert rows
    for row in rows:
        trace=read(path.with_name('route-'+row['id']+'.csv'))
        verify(trace,row)
        assert sum(float(r['road_center_m'])>3.65 for r in trace)==int(row['offroad_frames'])
        assert int(row['arrived'])==int(trace[-1]['reason']=='at destination'
            and abs(float(trace[-1]['speed']))<.05 and float(row['goal_error_m'])<=1.5
            and not int(row['collision']))
        count+=1
for path in sorted((root/'gazebo').glob('*/summary.json')):
    summary=json.loads(path.read_text())
    verify(read(path.with_name('trace.csv')),summary)
print(f'Verified {len(episodes)} short camera drives, {count} route trials and native Gazebo summaries.')

# One scripted oncoming car. A second simultaneous track is a duplicate.
for prefix,duplicates in [('',19),('association/',0)]:
    replay=read(root/'vision'/prefix/'traffic960.csv')
    assert len(replay)==164
    assert sum(int(r['tracks'])>1 for r in replay)==duplicates
    assert sum(float(r['car_error'])>=0 for r in replay)==140

with gzip.open(root/'gazebo/highlands_inspector/snapshots.jsonl.gz','rt') as f:
    frames=[json.loads(line) for line in f]
assert len(frames)==117 and sum(s['veto'] for s in frames)==12
for frame in frames:
    d=frame['decision']
    assert sum(d['votes'].values())==13
    assert d['votes'][d['proposal']]==max(d['votes'].values())
    assert len(d['inputs'])==len(d['splits'])==18
    assert frame['target']<=d['requested']+.0001
    assert len(d['candidates'])==5
    selected=max((c for c in d['candidates'] if c['allowed']),key=lambda c:c['score'])
    assert selected['offset']==d['shift']
print('Verified updated track association and 117 recorded decisions.')

# Score the steering runs independently from their compact traces, and
# ensure each row has the matching camera exposure in the full recording.
handling = root / "handling"
runs = sorted(handling.glob("*/summary.json"))
assert runs
for path in runs:
    summary = json.loads(path.read_text())
    rows = read(path.with_name("trace.csv"))
    verify(rows, summary)
    lateral = [float(r["cross_track_m"]) for r in rows]
    assert max(map(abs, lateral)) == summary["peak_cross_track_m"]
    assert math.isclose(math.sqrt(mean(e * e for e in lateral)), summary["rms_cross_track_m"])
    assert max(abs(float(r["steer_request_deg"])) for r in rows) == summary["peak_request_deg"]
    assert sum(float(r["road_center_m"]) > 3.65 for r in rows) == summary["offroad_frames"]
    assert sum(int(r["lane_matched"]) for r in rows) == summary["lane_matches"]
    assert summary["success"] == (
        not summary["contact"] and rows[-1]["reason"] == "at destination"
        and abs(float(rows[-1]["speed"])) < .05 and summary["goal_error_m"] <= 1.5
    )
    if summary["simulator"] == "Gazebo":
        start_ns = int(rows[0]["camera_ns"])
        assert all(int(r["camera_ns"]) == start_ns + i * 100_000_000 for i, r in enumerate(rows))
    video = path.with_name("chase.zip")
    if video.exists():
        with zipfile.ZipFile(video) as media:
            assert sorted(media.namelist()) == [f"{i:04d}.webp" for i in range(1,len(rows)+1)]
            assert media.testzip() is None
    with gzip.open(path.with_name("snapshots.jsonl.gz"), "rt") as stream:
        for r, line in zip(rows, stream, strict=True):
            snap = json.loads(line)
            assert int(r["frame"]) == snap["frame"]
            assert "path" in snap or (snap["frame"] > 1 and snap["path_frame"] == 1)
            assert int(r["camera_ns"]) == snap["camera_ns"]
            assert snap["goal"] == summary["goal"] and snap["source"] == summary["simulator"]
            assert all(float(r[k]) == snap["ego"][k] for k in ("x", "y", "speed"))
            assert not snap["manual"]
            assert abs(snap.get("lane", {}).get("travel_correction", 0)) <= .06
            assert int(r["collision"]) == snap["collision"]
            assert round(math.degrees(snap["command_steer"]), 5) == float(r["steer_request_deg"])
print(f"Verified {len(runs)} handling tests against their saved frames.")

# Reproduce the worked example in learning/README.md from the archived
# observation. The controller logged positions and headings to four decimals.
with gzip.open(root / "handling/alder_gazebo/snapshots.jsonl.gz", "rt") as stream:
    sample = next(s for s in map(json.loads, stream) if s["frame"] == 241)
decision = sample["decision"]
assert sample["time"] == 24 and any(s["kind"] == "green" for s in sample["signs"])
assert decision["votes"]["CRUISE"] == 9 and decision["votes"]["CAUTION"] == 4
assert decision["splits"]["curvature_inv_m"] == 0 and decision["requested"] == 8
assert sample["veto"] and sample["reason"] == "corner speed"
cap = math.sqrt(3 / decision["inputs"]["curvature_inv_m"])
assert math.isclose(sample["target"], cap, abs_tol=.002)
pose = sample["estimate"]
dx, dy = decision["aim"][0] - pose["x"], decision["aim"][1] - pose["y"]
offset = dy * math.cos(pose["yaw"]) - dx * math.sin(pose["yaw"])
angle = math.atan2(2 * 2.4 * offset, dx * dx + dy * dy)
assert math.isclose(angle, sample["command_steer"], abs_tol=.00025)
print("Verified the speed cap and steering request in the green-light example.")

# Verify the reward-based controller comparisons and the replay independently.
rl = root / "rl"
history = read(rl / "training.csv")
assert len(history) == 16 and int(history[-1]["steps"]) == 490084
assert sum(int(r["trials"]) for r in history) == 1536
paired = {}
for file in rl.glob("*-ideal.csv"):
    for row in read(file):
        key = tuple(row[k] for k in ("map", "seed", "goal", "offset_m", "yaw_rad"))
        group = paired.setdefault(key, {})
        assert row["policy"] not in group
        group[row["policy"]] = row
assert len(paired) == 54
for group in paired.values():
    assert set(group) == {"reference", "rl", "zero"}
    assert group["zero"]["outcome"] != "arrived"
    assert group["rl"]["outcome"] == group["reference"]["outcome"]
for label, expected in (("reference", 8.8), ("rl", 5.6)):
    drives = [group[label] for group in paired.values()]
    arrived = [r for r in drives if r["outcome"] == "arrived"]
    assert len(arrived) == 51 and sum(r["outcome"] == "collision" for r in drives) == 1
    assert sum(r["outcome"] == "time_limit" for r in drives) == 2
    assert round(100 * mean(float(r["rms_m"]) for r in arrived), 1) == expected
stereo = read(rl / "cedar-stereo.csv")
assert len(stereo) == 4
for row in stereo:
    trace = read(rl / f"cedar-stereo-{row['seed']}-{row['goal']}-{row['policy']}.csv")
    assert len(trace) == int(row["steps"]) and trace[-1]["outcome"] == row["outcome"] == "arrived"
    assert math.isclose(float(row["reward"]), sum(float(t["reward"]) for t in trace))
    assert math.isclose(float(row["rms_m"]), math.sqrt(mean(float(t["cross_track_m"])**2 for t in trace)))
with gzip.open(root / "handling/alder_rl/snapshots.jsonl.gz", "rt") as stream:
    frames = [json.loads(line) for line in stream]
assert len(frames) == 579 and all(s["steering_policy"] == "VD_STEER_1" for s in frames)
for s in frames:
    if s["reason"] == "at destination":
        assert "steering_terms" not in s
        continue
    assert len(s["steering_terms"]) == 5
    request = max(-.52, min(.52, sum(s["steering_terms"])))
    assert abs(request - s["command_steer"]) < .00031  # angles logged to four decimals
print("Verified 54 paired starts, four stereo episodes and the native RL steering trace.")
