"""Generate manuscript figures using logged measurements and map exports."""
import csv
import json
import math
import os
from pathlib import Path
import statistics
import subprocess

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

os.chdir(Path(__file__).resolve().parents[1])
out = Path('paper/figures')
out.mkdir(exist_ok=True)
green, teal, amber, ink = '#047665','#21AC99','#D26733','#19353E'
plt.rcParams.update({'font.size':8,'font.family':'DejaVu Sans','axes.spines.right':False,
    'axes.spines.top':False,'axes.labelcolor':ink,'text.color':ink,'axes.edgecolor':'#bacbc6',
    'xtick.color':'#385658','ytick.color':'#385658','pdf.fonttype':42})


def read(name):
    with (Path('results')/name).open() as data:
        return list(csv.DictReader(data))


def col(data,key):
    return [float(d[key]) for d in data]


def finish(f,name):
    f.tight_layout(pad=.5)
    f.savefig(out/(name+'.pdf'),bbox_inches='tight',metadata={'CreationDate':None})
    if name=='maps':
        f.savefig('docs/maps.png',dpi=230,bbox_inches='tight')
    plt.close(f)


def map_panel():
    fig,axes=plt.subplots(1,3,figsize=(8,2.54),gridspec_kw={'width_ratios':[1,1.45,1]})
    for key,ax in zip(['cedar','highlands','circuit'],axes):
        data=json.loads(subprocess.check_output(['build/vd_world'],env={**os.environ,'VD_MAP':key}))
        length=0
        for road in data['roads']:
            pts=road['points']
            ax.plot(*list(zip(*pts))[:2],c=ink,lw=1.6,solid_capstyle='round')
            length+=sum(math.dist(a[:2],b[:2]) for a,b in zip(pts,pts[1:]))
        for goal in data['destinations']:
            ax.scatter(*goal['point'][:2],s=25,c=amber,zorder=4,edgecolors='white',lw=.5)
        ax.scatter(*data['spawn'][:2],s=60,c=teal,marker='>',edgecolors='white',zorder=5)
        ax.set_aspect('equal')
        ax.axis('off')
        ax.margins(.09)
        ax.set_title(data['name'],fontweight='bold',fontsize=10)
        ax.text(.5,-.056,f'{length/1000:.2f} km   /   {len(data["destinations"])} goals',
                transform=ax.transAxes,ha='center')
    finish(fig,'maps')


def short_routes():
    data=read('closed_loop/episodes.csv')
    fig,(left,right)=plt.subplots(1,2,figsize=(7.65,2.32),width_ratios=[1.5,1])
    lines=[]
    for seed in range(8000,8030):
        trace=read(f'closed_loop/learned-{seed}.csv')
        errors=[math.hypot(float(r['x'])-float(r['est_x']),float(r['y'])-float(r['est_y'])) for r in trace]
        lines.append(errors)
        left.plot(col(trace,'time'),errors,color=teal,lw=.82,alpha=.27)
    mid=[statistics.median(v) for v in zip(*lines)]
    left.plot([i*.1 for i in range(len(mid))],mid,c=green,lw=2,label='Across-drive median')
    left.legend(loc='upper left',frameon=False)
    left.set(xlabel='Simulated time (s)',ylabel='Horizontal pose error (m)',ylim=(0,None))
    for seed in range(8000,8005):
        pair=[next(float(row['rmse_xy_m']) for row in data if row['profile']==profile and int(row['seed'])==seed)
              for profile in ['learned','low_res']]
        right.plot([0,1],pair,lw=1.2,c='#9aadaf')
        right.scatter([0,1],pair,s=24,c=[green,amber],zorder=2)
    right.set(xticks=[0,1],xticklabels=['960 × 540','640 × 360'],ylabel='Trajectory RMSE (m)',
              xlabel='Stereo resolution per eye',xlim=(-.39,1.39),ylim=(0,None))
    for ax in (left,right):
        ax.grid(axis='y',color='#d2e3e0',lw=.45)
        ax.set_axisbelow(True)
    finish(fig,'stereo')


def native():
    fig,(a,b)=plt.subplots(1,2,figsize=(7.6,2.3))
    for name,color,label in [('initial',ink,'Initial'),('detailed',amber,'Detailed A'),('recorded',green,'Detailed B')]:
        d=read('gazebo/'+name+'/trace.csv')
        t=col(d,'time')
        a.plot(t,col(d,'speed'),c=color,label=label,lw=1.45)
        b.plot(t,[math.hypot(float(r['x'])-float(r['est_x']),float(r['y'])-float(r['est_y'])) for r in d],c=color,lw=1.35)
    a.legend(frameon=False,loc='lower center')
    for ax,label in [(a,'Rear-axle speed (m/s)'),(b,'Horizontal pose error (m)')]:
        ax.set(xlabel='Simulated time (s)',ylabel=label,ylim=(0,None))
        ax.grid(axis='y',color='#d2e3e0',lw=.45)
    finish(fig,'gazebo')


def progress():
    fig,ax=plt.subplots(figsize=(7.6,1.7))
    for name, label, color in [('routes/route-1.csv','Obscured light',amber),
                               ('routes/pole_trial/route-1.csv','Visible light',green)]:
        d=read(name)
        ax.plot(col(d,'time'),col(d,'station_m'),lw=2,label=label,c=color)
    ax.axvspan(12,24,color='#fcdbd4',alpha=.7,lw=0)
    ax.text(18,10,'Red',ha='center',color='#ac4533')
    ax.legend(frameon=False,loc='upper left')
    ax.set(ylim=(0,201),xlim=(0,65),ylabel='Progress (m)',xlabel='Simulated time (s)')
    finish(fig,'progress')


map_panel()
short_routes()
native()
progress()


def signal_trial():
    rows = read('gazebo/highlands_fuel/trace.csv')
    times = col(rows, 'time')
    errors = [math.hypot(float(r['x']) - float(r['est_x']),
                         float(r['y']) - float(r['est_y'])) for r in rows]
    fig, (speed, error) = plt.subplots(2, 1, sharex=True, figsize=(7.6, 3.05))
    speed.plot(times, col(rows, 'speed'), color=green, lw=1.7)
    error.plot(times, errors, color=amber, lw=1.6)
    for ax, label in [(speed, 'Speed (m/s)'), (error, 'Pose error (m)')]:
        for start, end, color in [(10,12,'#fff0c3'),(12,24,'#f8dfd6'),(24,34,'#dcf2ee')]:
            ax.axvspan(start, end, color=color, lw=0)
        ax.axvline(28.2, color=ink, ls=':', lw=1)
        ax.set(ylabel=label, xlim=(0,44.9), ylim=(0,None))
        ax.grid(axis='y', color='#d2e3e0', lw=.45)
    speed.text(18, 6.6, 'Red', ha='center')
    speed.text(28.7, 6.6, 'Crossing', ha='left')
    error.set(xlabel='Simulated time (s)')
    finish(fig, 'signal-trial')


signal_trial()


def inspect_decisions():
    import gzip
    with gzip.open('results/gazebo/highlands_inspector/snapshots.jsonl.gz', 'rt') as log:
        frames = [s for s in map(json.loads, log) if s['time'] >= 9]
    fig, (a, b) = plt.subplots(1, 2, figsize=(7.6, 2.15))
    t = [s['time'] for s in frames]
    a.plot(t, [s['decision']['requested'] for s in frames], color=amber, lw=2.2, label='Requested')
    a.plot(t, [s['target'] for s in frames], color=green, lw=1.6, ls='--', label='Final target')
    a.set(xlabel='Simulated time (s)',ylabel='Speed target (m/s)')
    for version, label, color in [('', 'Original', amber), ('association/', 'Updated', green)]:
        rows = read('vision/' + version + 'traffic960.csv')
        b.step([i/10 for i in range(len(rows))], col(rows, 'tracks'), color=color,
               lw=1.5, label=label, where='post')
    b.set(xlabel='Simulated time (s)',ylabel='Track count',ylim=(-.1,2.8),yticks=[0,1,2])
    for ax in (a,b):
        ax.legend(frameon=False,loc='upper right')
        ax.grid(axis='y',color='#d2e3e0',lw=.45)
    finish(fig, 'inspection')


inspect_decisions()


def handling():
    import gzip
    with gzip.open('results/gazebo/highlands_inspector/snapshots.jsonl.gz', 'rt') as log:
        farm = list(map(json.loads, log))
    current = read('handling/farm/trace.csv')
    fig, (left, right) = plt.subplots(1, 2, figsize=(7.65, 2.2))
    left.plot([q['time'] for q in farm], [math.degrees(q['command_steer']) for q in farm],
              color=amber, lw=1.5, label='Previous')
    left.plot(col(current, 'time'), col(current, 'steer_request_deg'), color=green, lw=1.8,
              label='Updated')
    left.set(title='Farm approach · Gazebo', ylabel='Steering request (degrees)')
    for key, color in [('alder_before', amber), ('alder', green)]:
        data = read('handling/' + key + '/trace.csv')
        right.plot(col(data, 'time'), col(data, 'cross_track_m'), color=color, lw=1.5)
    right.set(title='Alder Village · CPU', ylabel='Signed lateral error (m)')
    for panel in (left, right):
        panel.set_xlabel('Simulated time (s)')
        panel.grid(axis='y', color='#d2e3e0', lw=.5)
        panel.margins(x=.02)
    left.legend(frameon=False, loc='lower left')
    finish(fig, 'handling')


handling()


def development_drives():
    import gzip
    folder = Path('results/handling')

    def metrics(name):
        record = folder / name / 'summary.json' if name != 'farm_before' else folder / 'farm_before.json'
        return json.loads(record.read_text())

    def write_table(filename, rows):
        (out / filename).write_text((' \\\\\n').join(' & '.join(r) for r in rows) + '\n')

    rows = []
    for name, label in [('farm_before','Farm, previous'),('farm','Farm, updated'),
                        ('alder_before','Village, previous'),('alder','Village, updated')]:
        d = metrics(name)
        rows.append([label, f"{d['peak_cross_track_m']:.2f} m", f"{d['rms_cross_track_m']:.2f} m",
                     f"{d['goal_error_m']:.2f} m", f"{d['sim_s']:.1f} s"])
    write_table('comparisons.tex', rows)

    rows = []
    for name in ['farm_cpu','fuel_cpu','alder','lake_cpu','north_cpu','alder_gazebo_before','alder_gazebo']:
        d = metrics(name)
        label = {'alder_gazebo_before':'Village, Gazebo A','alder_gazebo':'Village, Gazebo B'}.get(name,d['destination'])
        rows.append([label, f"{d['sim_s']:.1f}", f"{d['peak_cross_track_m']:.2f}",
                     f"{d['goal_error_m']:.2f}", str(d['offroad_frames']), 'Pass' if d['success'] else 'Fail'])
    write_table('drives.tex', rows)

    fig,(left,right) = plt.subplots(1,2,figsize=(7.65,2.25))
    for name, label, color in [('lake_blocked','Earlier',amber), ('lake_cpu','Updated',green)]:
        drive = read('handling/'+name+'/trace.csv')
        # Keep just the north exit of the circle on the initial approach.
        north = [r for r in drive if 0 < float(r['x']) < 16 and 3 <= float(r['y']) <= 27]
        left.plot(col(north,'y'), col(north,'road_center_m'),color=color,label=label,lw=1.65)
    left.axhline(3.65,ls='--',color=ink,lw=.9,label='3.65 m')
    left.set(title='Lake Haven · roundabout exit', xlabel='Northing (m)',ylabel='Distance to road center (m)')
    with gzip.open(folder/'alder_gazebo/snapshots.jsonl.gz','rt') as f:
        frames = list(map(json.loads,f))
    for field,label,color in [('raw_estimate','Raw stereo',amber),('estimate','Corrected',green)]:
        error = [math.hypot(d['ego']['x']-d[field]['x'], d['ego']['y']-d[field]['y']) for d in frames]
        right.plot([d['time'] for d in frames], error,color=color,label=label,lw=1.5)
    right.set(title='Alder Village · Gazebo B', xlabel='Simulated time (s)', ylabel='Horizontal pose error (m)')
    for ax in (left,right):
        ax.grid(axis='y', color='#d2e3e0', lw=.45)
        ax.legend(frameon=False,loc='upper left',fontsize=7)
        ax.margins(x=.02)
    finish(fig,'drives')


development_drives()


def steering_experiment():
    history = read('rl/training.csv')
    fig, (left, right) = plt.subplots(1, 2, figsize=(7.65, 2.12))
    left.plot(col(history, 'generation'), col(history, 'mean_return'), 'o-', ms=3, color=green)
    left.set(title='Training · 32 candidates per generation', xlabel='Generation',
             ylabel='Mean return', xticks=[1, 4, 8, 12, 16])
    for policy, color, label in [('reference', amber, 'Pure pursuit'), ('rl', green, 'Learned')]:
        trace = read('rl/cedar-stereo-41-2-' + policy + '.csv')
        right.plot(col(trace, 'time_s'), col(trace, 'cross_track_m'), color=color,
                   label=label, lw=1.25)
    right.set(title='Alder Village · Gymnasium stereo test',
              xlabel='Simulated time (s)', ylabel='Lateral error (m)')
    right.legend(frameon=False, loc='upper left', fontsize=7)
    for ax in (left, right):
        ax.grid(axis='y', color='#d2e3e0', lw=.45)
        ax.margins(x=.02)
    finish(fig, 'rl')


steering_experiment()
