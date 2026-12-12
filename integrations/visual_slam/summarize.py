"""Reduce the four deterministic camera replays without fitting an alignment."""
import csv
import math
from pathlib import Path
import statistics
import sys

root = Path(sys.argv[1]) if len(sys.argv)>1 else Path("results/vision")
columns = ["run", "frames", "valid", "rmse_m", "end_m", "max_m", "max_yaw_deg",
           "lane_frames", "vision_med_ms", "vision_p95_ms", "render_med_ms",
           "cold_vision_ms", "car_median_m", "premature_halts"]
summary = []
for name in sys.argv[2:] or ("clear960", "clear640", "traffic960", "dropout960"):
    with (root/(name+".csv")).open() as stream:
        rows = list(csv.DictReader(stream))
    valid = [r for r in rows if r["valid"]=="1"]
    err = [math.hypot(float(r["truth_x"])-float(r["x"]),float(r["truth_y"])-float(r["y"]))
           for r in valid]
    yaw = [math.degrees(abs(float(r["yaw"]))) for r in valid]
    vision = sorted(float(r["vision_ms"]) for r in rows[1:])
    render = [float(r["render_ms"]) for r in rows[1:]]
    car = [float(r["car_error"]) for r in valid if float(r["car_error"])>=0]
    summary.append([name,len(rows),len(valid),math.sqrt(statistics.mean(e*e for e in err)),
                    err[-1],max(err),max(yaw),sum(int(r["lane_cells"])>0 for r in valid),
                    statistics.median(vision),vision[math.ceil(.95*len(vision))-1],
                    statistics.median(render),float(rows[0]["vision_ms"]),
                    statistics.median(car) if car else "",
                    sum(float(r["shadow_speed"])==0 and int(r["i"])<155 for r in valid)])
with (root/"summary.csv").open("w") as stream:
    out=csv.writer(stream,lineterminator="\n")
    out.writerow(columns)
    for row in summary:
        out.writerow([round(v,4) if isinstance(v,float) else v for v in row])
print((root/"summary.csv").read_text())
