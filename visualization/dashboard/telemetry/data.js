const el = document.getElementById('dataset')
export const { runs, images, worlds, policy, fixtures, training, rl } = JSON.parse(el.textContent)
el.remove()

export const fmt = (x, n = 2) => (Number.isFinite(x) ? x.toFixed(n) : '—')
export const mean = (xs) => (xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : null)
export const timeLabel = (t) =>
  String(Math.floor(t / 60)).padStart(2, '0') + ':' + (t % 60).toFixed(1).padStart(4, '0')
export const last = (arr) => arr[arr.length - 1]
export function events(run) {
  const list = []
  const add = (i, title, tone = '') => list.push({ i, title, tone })
  let streak = 0
  run.frames.forEach((f, i, a) => {
    const p = a[i - 1]
    if (
      f.q &&
      f.signs !== p?.signs &&
      ['red', 'yellow', 'green'].includes(f.signs) &&
      i > 0 &&
      (f.mode === 'WAIT' || f.mode === 'STOP' || p.mode === 'WAIT')
    )
      add(i, 'Camera detected ' + f.signs, f.signs === 'green' ? 'good' : 'warn')
    if (f.mode !== p?.mode) add(i, f.mode.replaceAll('_', ' ').toLowerCase() + ' · ' + f.reason)
    if (!f.valid && p?.valid !== false) add(i, 'Tracking lost', 'bad')
    if (f.valid && p && !p.valid) add(i, 'Tracking recovered', 'good')
    if (f.collision && !p?.collision) add(i, 'Contact detected', 'bad')
    if (f.off && !p?.off) add(i, 'Left road threshold', 'bad')
    if (!f.off && p?.off) add(i, 'Back within road threshold', 'good')
    if (f.veto && !p?.veto) add(i, 'Supervisor · ' + f.reason, 'warn')
    if (f.valid && f.error > 1 && !(p?.error > 1)) add(i, 'Pose error above 1 m', 'warn')
    streak = f.v != null && Math.abs(f.v) < 0.18 ? streak + 1 : 0
    if (streak === 31) add(i, 'Stationary for 3 seconds', 'warn')
  })
  for (const l of run.lights || [])
    add(
      Math.min(Math.round(l.time * 10), run.frames.length - 1),
      'Signal crossing · ' + l.colour,
      l.colour === 'green' ? 'good' : 'bad',
    )
  if (run.outcome && !run.live) add(run.frames.length - 1, run.outcome, run.color)
  return list.sort((a, b) => a.i - b.i)
}

// Signed distance normal to the closest route segment, using the simulator
// pose only for display. The live view reuses previous immutable snapshots.
const crossTrack = new WeakMap()
function measuredOffset(q) {
  if (!q?.path?.length) return null
  if (crossTrack.has(q)) return crossTrack.get(q)
  let best = Infinity,
    lateral = null
  for (let i = 1; i < q.path.length; i++) {
    const [x, y] = q.path[i - 1],
      dx = q.path[i][0] - x,
      dy = q.path[i][1] - y
    const length = Math.hypot(dx, dy)
    if (length < 1e-8) continue
    const tx = dx / length,
      ty = dy / length,
      a = q.ego.x - x,
      b = q.ego.y - y
    const t = Math.max(0, Math.min(length, a * tx + b * ty))
    const d2 = (a - t * tx) ** 2 + (b - t * ty) ** 2
    if (d2 < best) {
      best = d2
      lateral = tx * b - ty * a
    }
  }
  crossTrack.set(q, lateral)
  return lateral
}

// Schema conversion is isolated from rendering. Preserve original source columns on export.
export function enrich(run) {
  const vision = run.group === 'Vision',
    s = run.summary
  run.world = run.world || worlds[run.key]
  run.title = vision
    ? 'Stereo replay'
    : run.check
      ? 'Spawn check'
      : run.world?.destinations[run.dest]?.name || run.customTitle || 'Imported drive'
  if (run.handling) for (const q of run.detail) if (q.path_frame === 1) q.path = run.detail[0].path
  run.frames = run.rows.map((r, i) => {
    const q = run.detail?.[i]
    const [x, y, X, Y] = vision ? [r.truth_x, r.truth_y, r.x, r.y] : [r.x, r.y, r.est_x, r.est_y]
    const valid = !!(r.valid ?? r.tracking)
    return {
      i,
      t: r.time ?? r.i / 10,
      x,
      y,
      X,
      Y,
      valid,
      error: valid ? Math.hypot(X - x, Y - y) : null,
      v: vision ? null : r.speed * 3.6,
      estV:
        (vision ? r.speed : q?.estimate?.speed) != null
          ? (vision ? r.speed : q.estimate.speed) * 3.6
          : null,
      yaw: r.yaw ?? q?.ego.yaw,
      mode: r.mode ?? r.action ?? r.shadow_mode ?? 'OBSERVE',
      reason: r.reason ?? 'shadow controller',
      veto: !!(r.veto ?? r.intervention),
      collision: !!r.collision,
      off: r.road_center_m > 3.65,
      road: r.road_center_m,
      route: r.route_error_m,
      ms: r.ms ?? r.wall_ms ?? r.vision_ms,
      request: q?.command_steer != null ? (q.command_steer * 180) / Math.PI : null,
      cross: r.cross_track_m ?? measuredOffset(q),
      rawError:
        valid && q?.raw_estimate ? Math.hypot(q.raw_estimate.x - x, q.raw_estimate.y - y) : null,
      paint: q?.lane?.valid ? q.lane.offset : null,
      steer: q?.steering != null ? (q.steering * 180) / Math.PI : null,
      features: q?.features,
      inliers: q?.slam?.inliers,
      depth: q?.slam?.depth,
      keypoints: q?.slam?.keypoints,
      remaining: q?.decision ? q.decision.length - q.decision.station : null,
      lateral: q?.decision?.inputs?.offset_m,
      proposed: q?.decision ? q.decision.requested * 3.6 : null,
      occupied: r.occupied ?? q?.occupied?.length,
      tracks: r.tracks ?? q?.tracks?.length,
      visible: r.visible ?? q?.visible,
      confidence:
        (r.confidence ?? q?.confidence) != null ? (r.confidence ?? q.confidence) * 100 : null,
      target: (r.shadow_speed ?? q?.target) != null ? (r.shadow_speed ?? q.target) * 3.6 : null,
      signs: r.signal_readings ?? r.signs ?? q?.signs?.map((k) => k.kind).join(', '),
      q,
    }
  })
  const a = run.frames,
    end = last(a)
  run.time = end.t
  run.tracked = a.filter((f) => f.valid).length
  const errors = a.filter((f) => f.valid).map((f) => f.error)
  run.rmse = errors.length ? Math.sqrt(mean(errors.map((v) => v * v))) : null
  run.peak = errors.length ? errors.reduce((m, x) => Math.max(m, x), 0) : null
  run.travel = a.slice(1).reduce((s, f, i) => s + Math.hypot(f.x - a[i].x, f.y - a[i].y), 0)
  run.miss = s.goal_error_m
  run.hit = a.some((f) => f.collision)
  const success = s.success ?? s.arrived
  run.outcome = run.customTitle
    ? 'Imported'
    : run.check
      ? 'Startup'
      : vision
        ? 'Replay'
        : run.hit
          ? 'Contact'
          : success
            ? 'Arrived'
            : end.reason === 'at destination'
              ? 'Goal missed'
              : 'Timed out'
  run.color =
    run.outcome === 'Arrived'
      ? 'good'
      : run.outcome === 'Timed out' || run.outcome === 'Goal missed'
        ? 'warn'
        : run.hit
          ? 'bad'
          : 'neutral'
  run.signals = Object.keys(metrics).filter((k) => run.frames.some((p) => Number.isFinite(p[k])))
  run.events = events(run)
  return run
}

export const recorded = runs[0]
export const mapTests = runs.filter((r) => r.label === 'Map update')
export const metrics = {
  inliers: ['Pose inliers', 'pts', '#8bc2ff', 0],
  depth: ['Stereo depths', 'pts', '#7adade', 0],
  keypoints: ['Keypoints', 'pts', '#bb9aff', 0],
  remaining: ['Route remaining', 'm', '#a7e09d', 1],
  lateral: ['Lane offset', 'm', '#ffb49c', 2],
  proposed: ['Proposed speed', 'km/h', '#95cbfb', 1],
  v: ['Speed', 'km/h', '#57dec7', 1],
  error: ['Pose error', 'm', '#ffb271', 2],
  features: ['Landmarks', 'pts', '#a792ff', 0],
  ms: ['Frame time', 'ms', '#60baff', 0],
  request: ['Steering request', '°', '#ad9af7', 1],
  cross: ['Cross-track error', 'm', '#5be2c2', 2],
  rawError: ['Raw SLAM error', 'm', '#fc8ea5', 2],
  paint: ['Lane center at 7 m', 'm', '#e7c374', 2],
  steer: ['Steering', '°', '#85d5ff', 1],
  target: ['Target speed', 'km/h', '#79ccae', 1],
  confidence: ['Confidence', '%', '#61e1ae', 0],
  visible: ['Visible range', 'm', '#79a9ff', 1],
  occupied: ['Occupied cells', 'pts', '#f4a473', 0],
  tracks: ['Tracked objects', '', '#b6a4fd', 0],
  road: ['Road center offset', 'm', '#f58c86', 2],
  route: ['Route error', 'm', '#bc98f9', 2],
  estV: ['Estimated speed', 'km/h', '#6ac4f3', 1],
}
runs.forEach(enrich)
export function csv(name, rows) {
  const cols = Array.from(new Set(rows.flatMap((r) => Object.keys(r))))
  const escape = (v) => {
    const s = v == null ? '' : typeof v === 'object' ? JSON.stringify(v) : String(v)
    const prefix = typeof v === 'string' && /^[\s]*[=+@-]/.test(s) ? "'" : ''
    return '"' + prefix + s.replaceAll('"', '""') + '"'
  }
  const url = URL.createObjectURL(
    new Blob(
      [
        [
          cols.map(escape).join(','),
          ...rows.map((row) => cols.map((c) => escape(row[c])).join(',')),
        ].join('\r\n'),
      ],
      { type: 'text/csv;charset=utf-8' },
    ),
  )
  const anchor = document.createElement('a')
  anchor.href = url
  anchor.download = name + '.csv'
  anchor.click()
  setTimeout(() => URL.revokeObjectURL(url), 3000)
}
export function exportRun(run) {
  if (!run.detail?.length) return csv(run.id, run.rows)
  csv(
    run.id,
    run.frames.map((f, i) => ({
      ...run.rows[i],
      pose_error_m: f.error,
      steering_rad: f.q.steering,
      steering_policy: f.q.steering_policy,
      steering_terms_rad: f.q.steering_terms,
      cross_track_m: f.cross,
      raw_est_x: f.q.raw_estimate?.x,
      raw_est_y: f.q.raw_estimate?.y,
      raw_heading_rad: f.q.raw_estimate?.yaw,
      map_heading_shift_rad: f.q.lane?.dyaw,
      stopped_lamp_match: f.q.lane?.lamp_matched,
      edge_matched: f.q.lane?.edge_matched,
      travel_correction_m: f.q.lane?.travel_correction,
      raw_error_m: f.rawError,
      lane_offset_m: f.paint,
      lane_heading_rad: f.q.lane?.valid ? f.q.lane.heading : null,
      lane_matched: f.q.lane?.matched,
      map_shift_x_m: f.q.lane?.dx,
      map_shift_y_m: f.q.lane?.dy,
      target_mps: f.q.target,
      features: f.features,
      confidence: f.q.confidence,
      visible_m: f.visible,
      occupied_samples: f.occupied,
      tracks: f.tracks,
      signs: f.signs,
      camera_ns: f.q.camera_ns,
      pose_inliers: f.inliers,
      keypoints: f.keypoints,
      valid_depth: f.depth,
      decision: f.q.decision,
      command_steer_rad: f.q.command_steer,
      tracked_objects: f.q.tracks,
    })),
  )
}
export function importText(text, name, world) {
  const snapshots = []
  for (const line of text.split(/\r?\n/)) {
    if (!line.trim()) continue
    const s = JSON.parse(line)
    if (
      !Number.isInteger(s.frame) ||
      s.frame < 1 ||
      ![s.time, s.ego?.x, s.ego?.y, s.ego?.speed, s.estimate?.x, s.estimate?.y].every(
        Number.isFinite,
      ) ||
      ['features', 'latency', 'target', 'confidence', 'visible', 'steering'].some(
        (k) => s[k] != null && !Number.isFinite(s[k]),
      ) ||
      (s.steering_terms != null && (!Array.isArray(s.steering_terms) ||
        s.steering_terms.length !== 5 || !s.steering_terms.every(Number.isFinite))) ||
      typeof s.tracking !== 'boolean' ||
      typeof s.mode !== 'string' ||
      typeof s.reason !== 'string' ||
      !Number.isInteger(s.goal)
    )
      throw Error('Choose a JSONL file written by vd_drive.')
    for (const k of ['path', 'plan', 'occupied', 'landmarks'])
      if (
        s[k] != null &&
        (!Array.isArray(s[k]) ||
          s[k].some((v) => !Array.isArray(v) || !Number.isFinite(v[0]) || !Number.isFinite(v[1])))
      )
        throw Error('Invalid point data in ' + k)
    for (const k of ['tracks', 'actors', 'signs'])
      if (
        s[k] != null &&
        (!Array.isArray(s[k]) ||
          s[k].some(
            (v) => !Number.isFinite(v?.x) || !Number.isFinite(v?.y) || typeof v?.kind !== 'string',
          ))
      )
        throw Error('Invalid object data in ' + k)
    const d = s.decision
    const numeric = (o) => o && typeof o === 'object' && Object.values(o).every(Number.isFinite)
    if (
      (s.slam && !numeric(s.slam)) ||
      (s.raw_estimate && ![s.raw_estimate.x, s.raw_estimate.y].every(Number.isFinite)) ||
      (s.lane &&
        (![s.lane.offset, s.lane.heading, s.lane.confidence, s.lane.dx, s.lane.dy].every(
          Number.isFinite,
        ) ||
          typeof s.lane.valid !== 'boolean' ||
          (s.lane.travel_correction != null && !Number.isFinite(s.lane.travel_correction)) ||
          (s.lane.dyaw != null && !Number.isFinite(s.lane.dyaw)) ||
          (s.lane.edge_matched != null && typeof s.lane.edge_matched !== 'boolean') ||
          (s.lane.lamp_matched != null && typeof s.lane.lamp_matched !== 'boolean') ||
          typeof s.lane.matched !== 'boolean')) ||
      s.tracks?.some(
        (t) =>
          (t.id != null && !Number.isInteger(t.id)) ||
          (t.radius != null && (!Number.isFinite(t.radius) || t.radius <= 0 || t.radius > 8)) ||
          (t.hits != null && !Number.isInteger(t.hits)),
      ) ||
      (d &&
        (typeof d.proposal !== 'string' ||
          typeof d.expert !== 'string' ||
          !numeric(d.inputs) ||
          !numeric(d.votes) ||
          !numeric(d.splits) ||
          !Array.isArray(d.aim) ||
          d.aim.length !== 2 ||
          !numeric(d.aim) ||
          !Array.isArray(d.candidates) ||
          d.candidates.some((c) => !Number.isFinite(c?.offset))))
    )
      throw Error('Invalid driving diagnostics.')
    if (s.frame === 1 || s.frame < last(snapshots)?.frame) snapshots.length = 0
    if (s.frame === last(snapshots)?.frame) snapshots.pop()
    if (snapshots.length && s.time <= last(snapshots).time)
      throw Error('Inconsistent clock in this file.')
    if (s.path_frame === 1) {
      if (!snapshots[0]?.path || snapshots[0].frame !== 1) throw Error('Missing initial route.')
      s.path = snapshots[0].path
    }
    snapshots.push(s)
  }
  if (!snapshots.length) throw Error('No frames in the log.')
  if (
    world &&
    (!Array.isArray(world.roads) ||
      !Array.isArray(world.destinations) ||
      typeof world.name !== 'string' ||
      !Array.isArray(world.bounds) ||
      world.bounds[2] <= world.bounds[0] ||
      world.bounds[3] <= world.bounds[1] ||
      !world.bounds.every(Number.isFinite) ||
      world.bounds.length !== 4 ||
      !Array.isArray(world.props) ||
      !Array.isArray(world.spawn) ||
      world.destinations.some(
        (d) =>
          typeof d?.name !== 'string' ||
          !Array.isArray(d.point) ||
          d.point.length < 2 ||
          !d.point.every(Number.isFinite),
      ) ||
      world.roads.some(
        (r) =>
          !Array.isArray(r?.points) ||
          r.points.some((p) => !Array.isArray(p) || p.length < 2 || !p.every(Number.isFinite)),
      ) ||
      world.props.some(
        (p) =>
          !Number.isFinite(p?.x) || !Number.isFinite(p?.y) || !Number.isFinite(p?.w) || p.w < 0,
      ))
  )
    throw Error('Invalid .world file.')
  return fromSnapshots(snapshots, name, world)
}
export function fromSnapshots(snapshots, name, world, live = false) {
  const rows = snapshots.map((s) => ({
    frame: s.frame,
    time: s.time,
    x: s.ego.x,
    y: s.ego.y,
    speed: s.ego.speed,
    est_x: s.estimate.x,
    est_y: s.estimate.y,
    tracking: s.tracking,
    collision: !!s.collision,
    intervention: !!s.veto,
    mode: s.mode,
    reason: s.reason,
    wall_ms: s.latency,
  }))
  const q = last(snapshots)
  const run = enrich({
    rows,
    detail: snapshots,
    world,
    live,
    group: live ? q.source : 'Imported',
    label: name,
    dest: q.goal,
    summary: {},
    customTitle: 'Local recording',
    id: 'recording-' + Date.now(),
    source: name,
  })
  if (live) {
    const goal = world.destinations[q.goal].point
    run.miss = Math.hypot(goal[0] - q.ego.x, goal[1] - q.ego.y)
    const stopped = q.reason === 'at destination' && Math.abs(q.ego.speed) < 0.05
    run.outcome = run.hit
      ? 'Contact'
      : q.emergency
        ? 'Braking'
        : stopped
          ? run.miss <= 1.5
            ? 'Arrived'
            : 'Goal missed'
          : q.paused
            ? 'Paused'
            : 'Driving'
    run.color = run.hit
      ? 'bad'
      : q.emergency || run.outcome === 'Goal missed'
        ? 'warn'
        : stopped || !q.paused
          ? 'good'
          : 'neutral'
    run.id = 'live'
  }
  return run
}
