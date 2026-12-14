import React, { useState } from 'react'
import {
  ArrowUpRight,
  ChevronRight,
  Download,
  Search,
  Flag,
  Activity,
  Route,
  Camera,
} from 'lucide-react'
import { fmt, mean, runs, policy, training, fixtures, mapTests, csv, rl } from './data'

export function Library({ all, opened, open, comparing, cancel }) {
  const [group, setGroup] = useState('All runs'),
    [query, setQuery] = useState(''),
    [outcome, setOutcome] = useState('All outcomes'),
    [sort, setSort] = useState('Default')
  const match = all.filter(
    (r) =>
      (group === 'All runs' || r.group === group) &&
      (outcome === 'All outcomes' || r.outcome === outcome) &&
      [r.title, r.label, r.world?.name, r.source, r.group]
        .join(' ')
        .toLowerCase()
        .includes(query.trim().toLowerCase()),
  )
  if (sort === 'Largest error') match.sort((a, b) => b.rmse - a.rmse)
  if (sort === 'Longest drive') match.sort((a, b) => b.travel - a.travel)
  if (sort === 'Most frames') match.sort((a, b) => b.frames.length - a.frames.length)
  const exportRows = () =>
    csv(
      'runs',
      match.map((r) => ({
        group: r.group,
        map: r.world?.name,
        goal: r.title,
        version: r.label,
        outcome: r.outcome,
        frames: r.frames.length,
        tracked: r.tracked,
        rmse_xy_m: r.rmse,
        travel_m: r.travel,
        source: r.source,
        ...r.summary,
      })),
    )
  return (
    <>
      <div className="heading">
        <div>
          <h1>{comparing ? 'Compare with ' + opened.title : 'Run library'}</h1>
          <p>
            {comparing
              ? 'Select a second recording. Dashed lines will align with the first drive by elapsed simulation time.'
              : 'Choose a run to replay its measurements and inspect the individual frames.'}
          </p>
        </div>
        {comparing ? (
          <button className="btn" onClick={cancel}>
            Cancel comparison
          </button>
        ) : (
          <button disabled={!match.length} className="btn" onClick={exportRows}>
            <Download />
            Export summary
          </button>
        )}
      </div>
      <div className="filters">
        {['All runs', ...new Set(all.map((r) => r.group))].map((g) => (
          <button key={g} className={group === g ? 'active' : ''} onClick={() => setGroup(g)}>
            {g}{' '}
            <span>{g === 'All runs' ? all.length : all.filter((r) => r.group === g).length}</span>
          </button>
        ))}
      </div>
      <div className="panel">
        <div className="tools">
          <label>
            <Search />
            <input
              type="search"
              value={query}
              placeholder="Search by route, seed or map"
              aria-label="Search runs"
              onChange={(e) => setQuery(e.target.value)}
            />
          </label>
          <select aria-label="Outcome" value={outcome} onChange={(e) => setOutcome(e.target.value)}>
            {['All outcomes', ...new Set(all.map((r) => r.outcome))].map((o) => (
              <option key={o}>{o}</option>
            ))}
          </select>
          <select value={sort} aria-label="Sort runs" onChange={(e) => setSort(e.target.value)}>
            {['Default', 'Largest error', 'Longest drive', 'Most frames'].map((o) => (
              <option key={o}>{o}</option>
            ))}
          </select>
        </div>
        <div className="tablewrap">
          <table>
            <thead>
              <tr>
                {[
                  'Destination',
                  'Source / version',
                  'Outcome',
                  'Distance',
                  'Duration',
                  'Pose RMSE',
                  'Goal error',
                  'Tracked',
                  '',
                ].map((s) => (
                  <th key={s}>{s}</th>
                ))}
              </tr>
            </thead>
            <tbody>
              {match.map((r) => (
                <tr
                  key={r.id}
                  className={comparing && r.id === opened.id ? 'disabled' : ''}
                  onClick={() => {
                    if (!comparing || r.id !== opened.id) open(r)
                  }}
                >
                  <td>
                    <button disabled={comparing && r.id === opened.id}>{r.title}</button>
                    <small>{r.world?.name || 'Local coordinates'}</small>
                  </td>
                  <td>
                    {r.group}
                    <small>{r.label}</small>
                  </td>
                  <td>
                    <span className={'pill ' + r.color}>{r.outcome}</span>
                  </td>
                  <td>{fmt(r.travel, 1)} m</td>
                  <td>{fmt(r.time, 1)} s</td>
                  <td>{fmt(r.rmse)} m</td>
                  <td>{r.miss != null ? fmt(r.miss) + ' m' : '—'}</td>
                  <td>
                    {r.tracked} / {r.frames.length}
                  </td>
                  <td>
                    <ChevronRight />
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
        {!match.length && <div className="empty">No matching runs. Try clearing a filter.</div>}
      </div>
      <p className="note">
        Arrival requires a declared stop, speed under 0.05 m/s, no recorded contact and a true
        position within 1.5 m of the goal. A missed goal is a declared stop outside tolerance.
        Stereo replays and startup checks have no driving score.
      </p>
    </>
  )
}

function Group({ title, desc, children, action }) {
  return (
    <section className="panel report">
      <div className="reportHead">
        <h2>{title}</h2>
        {action}
      </div>
      <p>{desc}</p>
      {children}
    </section>
  )
}
const passed = (group) => group.filter((r) => r.outcome === 'Arrived').length
const policyTrials = policy.filter((p) => p.forecast === '5 s forecast' && p.policy === 'learned')
const nat = runs.filter((r) => r.group === 'Gazebo' && !r.check && r.dest === 0)
const current = runs
  .filter((r) => ['farm_cpu', 'fuel_cpu', 'alder', 'lake_cpu', 'north_cpu'].includes(r.handling))
  .sort((a, b) => a.dest - b.dest)
const baseline = runs.filter((r) => r.summary.profile === 'learned')
const drop = runs.find((r) => r.label === 'Blank stereo pair')
const vision = runs.filter((r) => r.group === 'Vision')
const association = runs.find((r) => r.label === 'Range gate')
const original = mapTests.find((r) => r.dest === 1)
const audited = runs.find((r) => r.label === 'Decision trace')
const signal = runs.find((r) => r.video === 'highlands_fuel')
function Handling({ open, code, before, time, title, action }) {
  const drive = runs.find((r) => r.handling === code)
  const a = before.summary,
    b = drive.summary
  return (
    <Group
      title={title}
      desc={
        drive.group +
        ' · Seed 41 · ' +
        before.outcome +
        ' → ' +
        drive.outcome +
        (code === 'alder_rl'
          ? '. Native stereo runs with imitation speed control. Solid lines show learned steering. Dashed lines show pure pursuit'
          : '') +
        (code === 'alder_gazebo'
          ? '. At 24 s the light turns green. Open Decisions to see how the controller limits the voted speed for the bend'
          : '') +
        (code === 'lake_cpu'
          ? '. Both traffic yielding and the driver’s memory of stopped cars changed'
          : '') +
        (code === 'alder_rl' ? '.' : '. Solid lines show the update. Dashed lines show the previous drive at the same elapsed time.')
      }
      action={
        <button className="btn primary" onClick={() => open(drive, time, before)}>
          {action}
          <ArrowUpRight />
        </button>
      }
    >
      <div className="tablewrap">
        <table>
          <thead>
            <tr>
              <th>Run</th>
              <th>Peak lateral error</th>
              <th>RMS lateral error</th>
              <th>Peak steering request</th>
              <th>Goal error</th>
            </tr>
          </thead>
          <tbody>
            {[a, b].map((s, i) => (
              <tr key={i}>
                <td>{code === 'alder_rl' ? (i ? 'RL steering' : 'Pure pursuit') : (i ? 'Updated' : 'Previous')}</td>
                <td>{fmt(s.peak_cross_track_m)} m</td>
                <td>{fmt(s.rms_cross_track_m)} m</td>
                <td>{fmt(s.peak_request_deg, 1)}°</td>
                <td>{fmt(s.goal_error_m)} m</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </Group>
  )
}
export function Reports({ open, pair }) {
  const [type, setType] = useState('Route tests')
  const [scenario, setScenario] = useState('All scenarios')
  const subset = policy.filter((p) => scenario === 'All scenarios' || scenario === p.scenario)
  const pages = ['Route tests', 'Stereo vision', 'Policy trials', 'Short drives', 'RL steering']
  const scores = [
    [Flag, 'Current Cedar tests', passed(current), current.length, 0],
    [Route, 'Native farm drives', passed(nat), nat.length, 0],
    [Camera, 'Short camera drives', passed(baseline), baseline.length, 3],
    [
      Activity,
      'Synthetic imitation',
      policyTrials.reduce((v, x) => v + x.success, 0),
      policyTrials.length,
      2,
    ],
  ]
  return (
    <>
      <div className="heading">
        <div>
          <h1>Experiment results</h1>
          <p>Each group uses a different protocol. Success rates are shown separately.</p>
        </div>
      </div>
      <div className="scores">
        {scores.map(([Icon, title, ok, n, i]) => (
          <button key={title} className="panel" onClick={() => setType(pages[i])}>
            <span>
              <Icon />
              {title}
            </span>
            <strong>
              {ok} <small>/ {n}</small>
            </strong>
            <div className="bar">
              <i style={{ width: (ok / n) * 100 + '%', background: ok < n ? '#feb274' : '' }} />
            </div>
          </button>
        ))}
      </div>
      <div className="filters">
        {pages.map((t) => (
          <button key={t} className={type === t ? 'active' : ''} onClick={() => setType(t)}>
            {t}
          </button>
        ))}
      </div>
      {type === pages[4] && <SteeringResults open={open} />}
      {type === pages[0] && (
        <>
          <Handling
            open={open}
            code="farm"
            before={audited}
            time={102}
            title="Foxglove Farm · straight-line steering"
            action="Compare steering"
          />
          <Handling
            open={open}
            code="alder"
            before={runs.find((r) => r.handling === 'alder_before')}
            time={425}
            title="Alder Village · turns and roundabout"
            action="Compare turns"
          />
          <Group
            title="Cedar Valley · camera drives"
            desc="CPU simulator with traffic, seed 41. Select a trip to inspect the route. The road threshold counts frames more than 3.65 m from the nearest road centerline, including at junctions."
          >
            <div className="tablewrap">
              <table>
                <thead>
                  <tr>
                    {[
                      'Destination',
                      'Outcome',
                      'Peak lateral error',
                      'Goal error',
                      'Contact',
                      'Over threshold',
                      'Duration',
                    ].map((s) => (
                      <th key={s}>{s}</th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {current.map((r) => (
                    <tr key={r.id} onClick={() => open(r, 0)}>
                      <td>
                        <button>{r.title}</button>
                      </td>
                      <td>
                        <span className={'pill ' + r.color}>{r.outcome}</span>
                      </td>
                      <td>{fmt(r.summary.peak_cross_track_m)} m</td>
                      <td>{fmt(r.miss)} m</td>
                      <td>{r.summary.contact ? 'Yes' : 'No'}</td>
                      <td>{r.summary.offroad_frames} frames</td>
                      <td>{fmt(r.time, 1)} s</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Group>
          <Handling
            open={open}
            code="alder_gazebo"
            before={runs.find((r) => r.handling === 'alder_gazebo_before')}
            time={240}
            title="Alder Village · Highlands in Gazebo"
            action="Inspect Gazebo drive"
          />
          <Handling
            open={open}
            code="lake_cpu"
            before={runs.find((r) => r.handling === 'lake_blocked')}
            time={656}
            title="Lake Haven · junction traffic"
            action="Compare junctions"
          />
          <Group
            title="Foxglove Farm · previous controller"
            desc="The supervisor reduced the speed proposal on 12 frames near the goal. Follow the votes, estimated position and steering target through the final stop. Gazebo measured a 1.46 m miss, within the 1.5 m tolerance."
            action={
              <button className="btn primary" onClick={() => open(audited, 103)}>
                Inspect braking
                <ArrowUpRight />
              </button>
            }
          />
          <Group
            title="Highlands · a stop at the lights"
            desc={
              'The Gazebo car waited at red and resumed at 24.0 s on green. The 450-frame test ended ' +
              fmt(signal.miss, 1) +
              ' m from Valley Fuel with the car still moving. No contact was recorded.'
            }
            action={
              <button className="btn primary" onClick={() => open(signal, 220)}>
                Watch signal test
                <ArrowUpRight />
              </button>
            }
          />
          <Group
            title="How far did the earlier build get?"
            desc="CPU camera simulation · map update · seed 41 · 100 s budget. Bars show the furthest projection along the planned route. Select a row to replay."
            action={
              <button
                className="btn"
                onClick={() =>
                  csv(
                    'configurable-routes',
                    mapTests.map((r) => r.summary),
                  )
                }
              >
                <Download />
                CSV
              </button>
            }
          >
            <div className="tablewrap">
              <table>
                <thead>
                  <tr>
                    {[
                      'Destination',
                      'Planned',
                      'Route progress',
                      'Outcome',
                      'Goal error',
                      'Off-road frames',
                      '',
                    ].map((l) => (
                      <th key={l}>{l}</th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {mapTests.map((r) => (
                    <tr key={r.id} onClick={() => open(r)}>
                      <td>
                        <button>{r.title}</button>
                      </td>
                      <td>{fmt(r.summary.route_m, 1)} m</td>
                      <td>
                        <div className="progress">
                          <div className="bar">
                            <i style={{ width: r.summary.max_progress_pct + '%' }} />
                          </div>
                          {fmt(r.summary.max_progress_pct, 1)}%
                        </div>
                      </td>
                      <td>
                        <span className={'pill ' + r.color}>{r.outcome}</span>
                      </td>
                      <td>{fmt(r.miss)} m</td>
                      <td>{r.summary.offroad_frames}</td>
                      <td>
                        <ArrowUpRight />
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Group>
          <Group
            title="Valley Fuel · a stale signal"
            desc="A distant sighting created a duplicate lamp record. Ignoring signals beyond 40 m let the vehicle cross on green. It later stopped 4.16 m short when the planner marked the corridor occupied. Both trials failed the arrival check."
            action={
              <button className="btn primary" onClick={() => pair(original, association)}>
                Compare drives
                <ArrowUpRight />
              </button>
            }
          >
            <div className="two">
              {[original, association].map((r) => (
                <button className="comparecard" key={r.id} onClick={() => open(r)}>
                  {r.label}
                  <strong>{fmt(r.summary.max_progress_pct, 1)}% progress</strong>
                  <span>
                    {fmt(r.travel, 1)} m driven · {r.summary.signal_crossings} signal crossings
                  </span>
                </button>
              ))}
            </div>
          </Group>
          <Group
            title="Native Gazebo drives"
            desc="Eight recordings of one 65 m approach. These drives share the same farm destination. All stopped within tolerance."
          >
            <div className="tablewrap">
              <table>
                <thead>
                  <tr>
                    {[
                      'Map',
                      'Recording',
                      'Time',
                      'Goal error',
                      'Pose RMSE',
                      'Mean frame time',
                      '',
                    ].map((t) => (
                      <th key={t}>{t}</th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {nat.map((r) => (
                    <tr key={r.id} onClick={() => open(r)}>
                      <td>
                        <button>{r.world.name}</button>
                      </td>
                      <td>{r.label}</td>
                      <td>{fmt(r.time, 1)} s</td>
                      <td>{fmt(r.miss)} m</td>
                      <td>{fmt(r.rmse)} m</td>
                      <td>{fmt(r.summary.wall_mean_ms, 0)} ms</td>
                      <td>
                        <ArrowUpRight />
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Group>
        </>
      )}
      {type === pages[1] && (
        <>
          <Group
            title="Tracking a fixed trajectory"
            desc="Five replays of the same 65 m scripted motion. The deliberately blank stereo pair at 8.0 s triggered a stop request. Tracking recovered at the next exposure."
            action={
              <button className="btn primary" onClick={() => open(drop, 80)}>
                Inspect dropout
                <ArrowUpRight />
              </button>
            }
          >
            <div className="tablewrap">
              <table>
                <thead>
                  <tr>
                    {[
                      'Replay',
                      'Tracked',
                      'Pose RMSE',
                      'Max error',
                      'Median latency',
                      '95th percentile',
                      '',
                    ].map((t) => (
                      <th key={t}>{t}</th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {vision.map((r) => (
                    <tr key={r.id} onClick={() => open(r)}>
                      <td>
                        <button>{r.label}</button>
                      </td>
                      <td>
                        {r.tracked} / {r.frames.length}
                      </td>
                      <td>{fmt(r.rmse, 3)} m</td>
                      <td>{fmt(r.peak, 3)} m</td>
                      <td>{fmt(r.summary.vision_med_ms, 1)} ms</td>
                      <td>{fmt(r.summary.vision_p95_ms, 1)} ms</td>
                      <td>
                        <ArrowUpRight />
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
          </Group>
          <Group
            title="Oncoming car · track association"
            desc="The same single vehicle approached in both replays. Duplicates count frames with more than one track. Position error is the median distance to the closest car track on frames with a detection."
            action={
              <button
                className="btn primary"
                onClick={() =>
                  pair(
                    vision.find((r) => r.label === 'Oncoming · updated'),
                    vision.find((r) => r.label === 'Oncoming traffic'),
                  )
                }
              >
                Compare tracks
                <ArrowUpRight />
              </button>
            }
          >
            <div className="two">
              {vision
                .filter((r) => r.label.startsWith('Oncoming'))
                .map((r) => (
                  <button key={r.id} className="comparecard" onClick={() => open(r)}>
                    {r.label}
                    <strong>{r.frames.filter((f) => f.tracks > 1).length} duplicate frames</strong>
                    <span>
                      {r.rows.filter((row) => row.car_error >= 0).length} / {r.frames.length} with a
                      car · {fmt(r.summary.car_median_m, 3)} m median error
                    </span>
                  </button>
                ))}
            </div>
          </Group>
          <Group
            title="Isolated perception checks"
            desc="Classification matches at six ranges, from 6 to 24 m. Fixed materials, colors and lighting limit what these checks establish."
            action={
              <button className="btn" onClick={() => csv('fixtures', fixtures)}>
                <Download />
                60 checks
              </button>
            }
          >
            <div className="fixtureGrid">
              {[...new Set(fixtures.map((f) => f.fixture))].map((key) => {
                const subset = fixtures.filter((f) => f.fixture === key)
                return (
                  <div key={key}>
                    {key}
                    <strong>
                      {subset.filter((f) => f.fixture === f.classification).length} /{' '}
                      {subset.length}
                    </strong>
                  </div>
                )
              })}
            </div>
          </Group>
        </>
      )}
      {type === pages[2] && (
        <>
          <Group
            title="Forecasting and decisions"
            desc="Held-out synthetic observations with accurate poses, across ten scenario families. Removing prediction led to a pedestrian collision for both drivers on seed 3025 and a yield timeout for imitation on seed 3016."
            action={
              <button className="btn" onClick={() => csv('policy-trials', subset)}>
                <Download />
                {subset.length} trials
              </button>
            }
          >
            <div className="tools">
              <select
                aria-label="Scenario"
                value={scenario}
                onChange={(e) => setScenario(e.target.value)}
              >
                {['All scenarios', ...new Set(policy.map((p) => p.scenario))].map((s) => (
                  <option key={s} value={s}>
                    {s.replaceAll('_', ' ')}
                  </option>
                ))}
              </select>
            </div>
            <div className="tablewrap">
              <table>
                <thead>
                  <tr>
                    {[
                      'Policy',
                      'Forecast',
                      'Passed',
                      'Contacts',
                      'Mean duration',
                      'Override frames',
                      'Speed MAE',
                    ].map((t) => (
                      <th key={t}>{t}</th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {['5 s forecast', 'Current only'].flatMap((f) =>
                    ['expert', 'learned'].map((k) => {
                      const rows = subset.filter((p) => p.policy === k && p.forecast === f)
                      const sum = (col) => rows.reduce((a, r) => a + r[col], 0)
                      return (
                        <tr key={f + k}>
                          <td>{k === 'expert' ? 'Expert' : 'Imitation'}</td>
                          <td>{f}</td>
                          <td>
                            {sum('success')} / {rows.length}
                          </td>
                          <td>{sum('collision')}</td>
                          <td>{fmt(sum('seconds') / rows.length, 1)} s</td>
                          <td>{sum('veto_frames')}</td>
                          <td>{fmt(sum('speed_mae_mps') / rows.length, 3)} m/s</td>
                        </tr>
                      )
                    }),
                  )}
                </tbody>
              </table>
            </div>
          </Group>
          <Group
            title="Training labels"
            desc="13,086 expert samples and 3,705 additional labels from a single round of dataset aggregation."
          >
            <div className="labelBars">
              {Object.entries(training.label_counts).map(([k, n]) => (
                <div className="progress" key={k}>
                  <label>{k}</label>
                  <div className="bar">
                    <i style={{ width: (n / training.training_samples) * 100 + '%' }} />
                  </div>
                  {n.toLocaleString('en-US')}
                </div>
              ))}
            </div>
          </Group>
        </>
      )}
      {type === pages[3] && (
        <Group
          title="Matched camera runs"
          desc="The full imitation group contains 30 seeds. The other rows use only seeds 8000–8004 for a paired comparison. All stop before the first signal. Each column is averaged per drive."
          action={
            <button
              className="btn"
              onClick={() =>
                csv(
                  'short-drives',
                  runs.filter((r) => r.summary.profile).map((r) => r.summary),
                )
              }
            >
              <Download />
              50 trials
            </button>
          }
        >
          <div className="tablewrap">
            <table>
              <thead>
                <tr>
                  {['Profile', 'Passed', 'Pose RMSE', 'Goal error', 'Overrides', 'Frame time'].map(
                    (v) => (
                      <th key={v}>{v}</th>
                    ),
                  )}
                </tr>
              </thead>
              <tbody>
                {[
                  [null, 'Imitation · full set'],
                  ['learned', 'Imitation · matched'],
                  ['expert', 'Expert'],
                  ['single_frame', 'Single-exposure grid'],
                  ['no_prediction', 'No forecast'],
                  ['low_res', '640 px'],
                ].map(([k, title]) => {
                  const group = k
                    ? runs.filter((r) => r.summary.profile === k && r.summary.seed < 8005)
                    : baseline
                  const avg = (key) => mean(group.map((r) => r.summary[key]))
                  return (
                    <tr key={title}>
                      <td>{title}</td>
                      <td>
                        {passed(group)} / {group.length}
                      </td>
                      <td>{fmt(avg('rmse_xy_m'), 3)} m</td>
                      <td>{fmt(avg('goal_error_m'), 3)} m</td>
                      <td>{fmt(avg('veto_frames'), 1)} frames</td>
                      <td>{fmt(avg('mean_ms'), 1)} ms</td>
                    </tr>
                  )
                })}
              </tbody>
            </table>
          </div>
        </Group>
      )}
    </>
  )
}

function SteeringResults({ open }) {
  const series = [
    ['Ideal sensors · all maps', rl.ideal],
    ['Stereo · Foxglove Farm', rl.stereo.filter((r) => r.goal === 0)],
    ['Stereo · Alder Village', rl.stereo.filter((r) => r.goal === 2)],
  ]
  return (
    <>
      <Group
        title="Steering policy · paired Gymnasium trials"
        desc="Three maps, three traffic seeds and varied starts for ideal sensors. The two stereo pairs used seed 41 and a centred start. Errors and total wheel motion are averages over arrivals only."
        action={<button className="btn" onClick={() => csv('rl-trials', [...rl.ideal, ...rl.stereo])}>
          <Download />Export trials
        </button>}
      >
        <div className="tablewrap">
          <table>
            <thead>
              <tr>{['Test', 'Controller', 'Arrivals', 'Contacts', 'Timeouts', 'RMS lateral error', 'Wheel travel']
                .map((k) => <th key={k}>{k}</th>)}</tr>
            </thead>
            <tbody>
              {series.flatMap(([label, data]) => ['reference', 'rl'].map((key) => {
                const group = data.filter((r) => r.policy === key)
                const count = (outcome) => group.filter((r) => r.outcome === outcome).length
                const arrived = group.filter((r) => r.outcome === 'arrived')
                return (
                  <tr key={label + key}>
                    <td>{label}</td>
                    <td>{key === 'rl' ? 'RL steering' : 'Pure pursuit'}</td>
                    <td>{arrived.length} / {group.length}</td>
                    <td>{count('collision')}</td>
                    <td>{count('time_limit')}</td>
                    <td>{fmt(mean(arrived.map((r) => r.rms_m)) * 100, 1)} cm</td>
                    <td>{fmt(mean(arrived.map((r) => r.wheel_travel_rad)))} rad</td>
                  </tr>
                )
              }))}
            </tbody>
          </table>
        </div>
        <p>Both controllers timed out twice at Lake Haven and made contact once at Alder Village in Highlands. The CSV includes the zero-steering control.</p>
      </Group>
      <Handling
        open={open}
        code="alder_rl"
        before={runs.find((r) => r.handling === 'alder')}
        time={278}
        title="Alder Village · native simulator replay"
        action="Inspect RL steering"
      />
      <Group
        title="Training · arrivals per generation"
        desc="32 candidate policies per generation. Each drove three routes without traffic. Bar height shows the fraction that reached a stop at the destination."
        action={<button className="btn" onClick={() => csv('rl-training', rl.history)}>
          <Download />Training CSV
        </button>}
      >
        <div className="rlHistory">
          {rl.history.map((r) => (
            <div key={r.generation} title={'Mean return ' + fmt(r.mean_return)}>
              <b>{r.arrivals}</b>
              <i style={{height: (r.arrivals / r.trials) * 76 + 'px'}} />
              <small>{r.generation}</small>
            </div>
          ))}
        </div>
      </Group>
    </>
  )
}
