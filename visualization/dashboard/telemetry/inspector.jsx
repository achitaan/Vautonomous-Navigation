import React from 'react'
import { BrainCircuit, Boxes, ScanEye, Route, ChevronRight } from 'lucide-react'
import { fmt, timeLabel } from './data'

const tabs = [
  ['Decisions', BrainCircuit],
  ['Perception', Boxes],
  ['Visual SLAM', ScanEye],
  ['Pathfinding', Route],
]
const name = (text) => text?.charAt(0) + text?.slice(1).toLowerCase()
const speed = (v) => (Number.isFinite(v) ? fmt(v * 3.6, 1) + ' km/h' : '—')
const metres = (v) => (Number.isFinite(v) ? fmt(v, 1) + ' m' : '—')
const degrees = (v) => (Number.isFinite(v) ? fmt((v * 180) / Math.PI, 1) + '°' : '—')
const labels = {
  speed_mps: 'Estimated speed',
  limit_mps: 'Speed limit',
  curvature_inv_m: 'Route curvature',
  visible_m: 'Visible road',
  goal_m: 'Goal distance',
  lead_m: 'Lead clearance',
  lead_mps: 'Lead speed',
  conflict_m: 'Conflict clearance',
  conflict_s: 'Conflict time',
  red_m: 'Signal stop line',
  stop_m: 'Stop sign',
  yield_m: 'Yield sign',
  blocked_m: 'Obstacle clearance',
  stop_held_s: 'Stop held',
  junction_m: 'Next junction',
  signal_uncertain: 'Stale light',
  offset_m: 'Route offset',
  confidence: 'Tracking score',
}
function read(k, v) {
  if (!Number.isFinite(v)) return '—'
  if (k === 'signal_uncertain') return v ? 'Yes' : 'No'
  if (k === 'confidence') return fmt(100 * v, 0) + '%'
  if (k === 'curvature_inv_m') return fmt(v, 3) + ' /m'
  if (k === 'goal_m' && v >= 60) return '≥ 60 m'
  if ((k.endsWith('_m') && v >= 60 && k !== 'visible_m') || (k === 'conflict_s' && v === 10))
    return 'None in range'
  if (k.endsWith('_mps')) return speed(v)
  if (k.endsWith('_s')) return fmt(v, 2) + ' s'
  return metres(v)
}
function Rows({ rows }) {
  return (
    <dl className="values">
      {rows.map(([k, v]) => (
        <div key={k}>
          <dt>{k}</dt>
          <dd>{v}</dd>
        </div>
      ))}
    </dl>
  )
}
function Block({ title, children }) {
  return (
    <section>
      <h3>{title}</h3>
      {children}
    </section>
  )
}
function Decision({ f }) {
  const q = f.q,
    d = q?.decision,
    x = d?.inputs
  const votes = Object.entries(d?.votes || {})
    .filter(([, v]) => v > 0)
    .sort((a, b) => b[1] - a[1])
  const n = votes.reduce((v, [, k]) => v + k, 0)
  const inputs = Object.entries(x || {}).sort(([a], [b]) => d.splits[b] - d.splits[a])
  const proposal = d ? name(d.proposal) + ' at ' + speed(d.requested) : name(f.mode)
  const output = f.veto
    ? 'Override · ' + f.reason
    : q?.manual
      ? 'Manual control'
      : f.reason === 'at destination'
        ? 'Goal reached by estimate'
        : d?.shift && d.requested > 3.5
          ? 'In-lane offset speed cap'
          : f.reason === 'imitation' || f.reason === 'expert'
            ? 'Policy accepted'
            : f.reason
  return (
    <>
      <div className="inspectionGrid">
        <Block title="Policy proposal">
          <strong>{proposal}</strong>
          {n > 0 ? (
            <>
              <div className="ballot">
                {votes.map(([k, count]) => (
                  <span key={k}>
                    {name(k)}{' '}
                    <b>
                      {count}/{n}
                    </b>
                  </span>
                ))}
              </div>
              <p>Each tree votes for one maneuver. The winning trees supply the speed estimate.</p>
            </>
          ) : (
            <p>
              {q?.manual
                ? 'Keyboard control is active.'
                : !f.valid
                  ? 'The current camera estimate is invalid.'
                  : d
                    ? 'Rules-based controller selected.'
                    : 'Only the final maneuver was recorded.'}
            </p>
          )}
        </Block>
        <Block title="Evidence at this frame">
          {x ? (
            <Rows
              rows={inputs
                .filter(
                  ([k, v]) =>
                    [
                      'lead_m',
                      'blocked_m',
                      'red_m',
                      'stop_m',
                      'yield_m',
                      'conflict_m',
                      'junction_m',
                    ].includes(k) && v < 60,
                )
                .concat(
                  inputs.filter(([k]) =>
                    ['visible_m', 'limit_mps', 'offset_m', 'goal_m'].includes(k),
                  ),
                )
                .slice(0, 4)
                .map(([k, v]) => [labels[k], read(k, v)])}
            />
          ) : (
            <Rows
              rows={[
                ['Signal readings', f.signs || '—'],
                ['Visible range', metres(f.visible)],
                ['Tracking', f.valid ? 'Valid' : 'Lost'],
                ['Pose error', metres(f.error)],
              ]}
            />
          )}
        </Block>
        <Block title="Final command">
          <strong className={f.veto ? 'orange' : ''}>{output}</strong>
          {f.veto && d && (
            <p>
              The supervisor reduced the target by {speed(Math.max(0, d.requested - q.target))} for{' '}
              {f.reason === 'destination' ? 'the final approach' : f.reason}.
            </p>
          )}
          <Rows
            rows={[
              [
                q?.decision ? 'Commanded speed' : 'Speed target',
                Number.isFinite(f.target) ? fmt(f.target, 1) + ' km/h' : '—',
              ],
              [
                q?.steering_terms ? 'RL steering' : q?.command_steer != null ? 'Steer command' : 'Steering angle',
                degrees(q?.command_steer ?? q?.steering),
              ],
              ...(d ? [['Expert reference', name(d.expert) + ' · ' + speed(d.expertSpeed)]] : []),
            ]}
          />
        </Block>
      </div>
      {x && (
        <details className="trace">
          <summary>
            <ChevronRight />
            All {inputs.length} policy inputs and tree decisions
          </summary>
          <p>
            Counts show how often winning trees tested each input along their selected branches. A
            tree can test the same input more than once. Counts do not measure causal importance.
            The expert reference is logged for comparison.
          </p>
          <div className="tracelist">
            {inputs.map(([k, v]) => (
              <div key={k}>
                <span>{labels[k] || k}</span>
                <b>{read(k, v)}</b>
                <small>{d.splits[k]} tests</small>
              </div>
            ))}
          </div>
        </details>
      )}
    </>
  )
}
function Localization({ f }) {
  const q = f.q,
    est = q?.raw_estimate || q?.estimate,
    lane = q?.lane
  return (
    <div className="inspectionGrid">
      <Block title="Stereo matching">
        <strong>{f.valid ? 'Tracking' : 'Lost tracking'}</strong>
        <Rows
          rows={[
            ['Keypoints', q?.slam?.keypoints ?? '—'],
            ['Valid stereo depths', q?.slam?.depth ?? '—'],
            ['Pose inliers', q?.slam?.inliers ?? '—'],
          ]}
        />
      </Block>
      <Block title="Pose from Visual SLAM">
        <Rows
          rows={[
            [
              'Position',
              f.valid ? fmt(est?.x ?? f.X) + ' / ' + fmt(est?.y ?? f.Y) + ' m' : 'Invalid',
            ],
            ['Heading', f.valid ? degrees(est?.yaw) : '—'],
            ['Estimated speed', f.valid ? speed(est?.speed) : '—'],
            ['Tracking score', read('confidence', q?.confidence ?? f.confidence / 100)],
          ]}
        />
      </Block>
      {lane ? (
        <Block title="Lane correction">
          <Rows
            rows={[
              [
                'Paint match',
                lane.edge_matched
                  ? 'Outer edge'
                  : lane.matched
                    ? 'Lane pair'
                    : lane.valid
                      ? 'Rejected'
                      : 'Unavailable',
              ],
              ['Lane center at 7 m', lane.valid ? fmt(lane.offset) + ' m' : '—'],
              ...(lane.travel_correction != null
                ? [['Travel correction', fmt(lane.travel_correction * 100, 1) + ' cm']]
                : []),
              ...(lane.lamp_matched != null
                ? [['Stopped lamp', lane.lamp_matched ? 'Applied' : 'Inactive']]
                : []),
              ...(lane.dyaw != null ? [['Heading correction', degrees(lane.dyaw)]] : []),
              ['Map shift X / Y', fmt(lane.dx) + ' / ' + fmt(lane.dy) + ' m'],
              ['Driver position', f.valid ? fmt(f.X) + ' / ' + fmt(f.Y) + ' m' : 'Invalid'],
              [
                'Raw / corrected error',
                f.valid ? fmt(f.rawError) + ' / ' + fmt(f.error) + ' m' : '—',
              ],
            ]}
          />
          <p>Positive offset is left. Actual position is used only to score errors.</p>
        </Block>
      ) : (
        <Block title="Evaluation">
          <Rows
            rows={[
              ['Horizontal error', Number.isFinite(f.error) ? fmt(f.error, 3) + ' m' : '—'],
              ['Landmark sample', f.features ?? '—'],
            ]}
          />
          <p>
            Green circles in the live left camera mark inliers. The first exposure initializes
            depth. Gazebo position is used for evaluation only.
          </p>
        </Block>
      )}
    </div>
  )
}
function Planning({ f }) {
  const q = f.q,
    d = q?.decision
  const dist = (pts) =>
    pts?.length > 0
      ? pts.slice(1).reduce((s, p, i) => s + Math.hypot(p[0] - pts[i][0], p[1] - pts[i][1]), 0)
      : null
  return (
    <div className="inspectionGrid planGrid">
      <Block title="Global route">
        <strong>
          {d?.detoured
            ? 'Detour selected'
            : q?.path?.length
              ? 'Dijkstra · directed lanes'
              : 'Route unavailable'}
        </strong>
        <Rows
          rows={[
            ['Path length', metres(d?.length ?? dist(q?.path))],
            ['Along route', metres(d?.station)],
            ['Remaining', metres(d && d.length - d.station)],
          ]}
        />
        {d && (
          <div className="bar">
            <i style={{ width: Math.min(100, (d.station / d.length) * 100) + '%' }} />
          </div>
        )}
      </Block>
      <Block title={q?.steering_policy ? 'RL steering' : 'Local steering'}>
        <Rows
          rows={[
            ['Local plan', metres(dist(q?.plan))],
            [q?.steering_policy ? 'Preview distances' : 'Lookahead',
             q?.steering_policy ? '3, 6, 12 m' : metres(d?.look)],
            ['Offset chosen', metres(d?.shift)],
            ['Steering request', degrees(q?.command_steer)],
            ...(q?.lane
              ? [
                  [
                    q.source === 'Gazebo' ? 'Modeled rack angle' : 'Wheel angle',
                    degrees(q.steering),
                  ],
                ]
              : []),
            ...(Number.isFinite(f.cross) ? [['Cross-track error', fmt(f.cross) + ' m']] : []),
          ]}
        />
        {q?.steering_terms ? (
          <p>The ring marks the reference target. The learned controller combines five inputs.</p>
        ) : q?.steering_policy ? (
          <p>Steering returns to the stop controller at the destination.</p>
        ) : (
          <p>The ring marks the path target. Near the stop, steering follows the final tangent.</p>
        )}
      </Block>
      {q?.steering_terms ? (
        <Block title="Steering contributions">
          <Rows rows={['Lateral error', 'Heading error', '3 m preview', '6 m preview', '12 m preview']
            .map((label, i) => [label, degrees(q.steering_terms[i])])} />
          <p>Positive angles turn left. The sum is limited to ±29.8°.</p>
        </Block>
      ) : <Block title="In-lane alternatives">
        {d?.candidates?.length ? (
          <>
            <div className="choices">
              <div>
                <span>Offset</span>
                <span>Clearance</span>
                <span>Score</span>
              </div>
              {d.candidates.map((c) => (
                <div key={c.offset} className={c.offset === d.shift ? 'best' : ''}>
                  <span>{fmt(c.offset)} m</span>
                  <span>
                    {!c.allowed ? 'Excluded' : c.clearance >= 60 ? 'No hit' : metres(c.clearance)}
                  </span>
                  <span>{c.allowed ? fmt(c.score) : '—'}</span>
                </div>
              ))}
            </div>
            <p>
              {d.candidates.some((c) => !c.allowed)
                ? 'Only the center path is allowed here. ' +
                  (d.inputs.goal_m < 14
                    ? 'The goal is under 14 m away.'
                    : d.inputs.junction_m < 17
                      ? 'A junction is under 17 m away.'
                      : d.inputs.curvature_inv_m > 0.045
                        ? 'Route curvature exceeds the offset limit.'
                        : 'The planner is tracking another road user.')
                : 'The highest score wins. Clearance is capped at 24 m for scoring. Offset changes cost points.'}
            </p>
          </>
        ) : (
          <p>Candidate scores were unavailable at this frame.</p>
        )}
      </Block>}
    </div>
  )
}
function Objects({ f }) {
  const q = f.q,
    d = q?.decision
  return (
    <div className="inspectionGrid">
      <Block title="Stereo occupancy">
        <Rows
          rows={[
            ['Visible range', metres(f.visible)],
            ['Occupied samples', f.occupied ?? '—'],
            ['Planner cells', d?.cells ?? '—'],
            ['Camera tracks', f.tracks ?? '—'],
          ]}
        />
      </Block>
      <Block title="Road users and signs">
        <div className="objectRows">
          {q?.tracks?.map((v, i) => (
            <div key={i}>
              <b>
                {v.kind} #{v.id}
              </b>
              <span>{speed(Math.hypot(v.vx, v.vy))}</span>
              <small>
                {v.age == null ? '' : v.age > 0 ? fmt(v.age, 1) + ' s old' : 'Seen now'}{' '}
                {v.hits > 0 ? ' · ' + v.hits + ' hits' : ''}
              </small>
            </div>
          ))}
          {q?.signs?.map((v, i) => (
            <div key={'s' + i}>
              <b>{v.kind}</b>
              <span>{metres(Math.hypot(v.x - f.X, v.y - f.Y))} away</span>
            </div>
          ))}
          {!(q?.tracks?.length || q?.signs?.length) && (
            <p>No object or sign records at this frame.</p>
          )}
        </div>
      </Block>
      <Block title="Projected motion">
        <Rows
          rows={[
            ['Lead clearance', read('lead_m', d?.inputs.lead_m)],
            ['Conflict time', read('conflict_s', d?.inputs.conflict_s)],
            ['Obstacle clearance', read('blocked_m', d?.inputs.blocked_m)],
          ]}
        />
        <p>
          Purple dashes project observed velocity for 5 s. Orange samples show occupied space. Blank
          space can be unobserved.
        </p>
      </Block>
    </div>
  )
}
export function Inspector({ f, tab, change }) {
  return (
    <section className="panel inspector">
      <div className="inspectHead">
        {tabs.map(([title, Icon]) => (
          <button
            key={title}
            aria-pressed={tab === title}
            className={tab === title ? 'active' : ''}
            onClick={() => change(title)}
          >
            <Icon />
            {title}
          </button>
        ))}
        <time>{timeLabel(f.t)}</time>
      </div>
      {tab === 'Decisions' ? (
        <Decision f={f} />
      ) : tab === 'Perception' ? (
        <Objects f={f} />
      ) : tab === 'Visual SLAM' ? (
        <Localization f={f} />
      ) : (
        <Planning f={f} />
      )}
    </section>
  )
}
