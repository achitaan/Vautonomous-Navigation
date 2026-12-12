"""Check all archived driving summaries against the compact per-frame traces."""
import csv
import json
import math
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
