// Evaluation only. No simulation truth is published to the driving process.
// Run from the project root with node apps/routes.mjs [output_directory].
import { spawn, execFileSync } from 'node:child_process'
import { createInterface } from 'node:readline'
import { createHash } from 'node:crypto'
import { mkdir, writeFile, readFile } from 'node:fs/promises'
import { join } from 'node:path'

const folder = process.argv[2] || 'build/routes'
const seed = 41,
  budget = Number(process.env.VD_FRAMES || 650)
if (!Number.isInteger(budget) || budget < 1) throw Error('Invalid frame limit')
const weights = 'build/policy.bin',
  exe = process.env.VD_DRIVE_BINARY || 'build/vd_drive'
const worldData = execFileSync('build/vd_world', [String(seed)])
const world = JSON.parse(worldData)
const signals = world.props.filter((p) => p.kind === 'signal')
const sha = (data) => createHash('sha256').update(data).digest('hex')
const frozen = async () => ({
  executable_sha256: sha(await readFile(exe)),
  weights_sha256: sha(await readFile(weights)),
  world_sha256: sha(worldData),
  worker_sha256: sha(await readFile('integrations/visual_slam/worker.py')),
  stereo_sha256: sha(await readFile('integrations/visual_slam/stereo.py')),
})
const initial = await frozen()
const env = { ...process.env }
for (const k of ['VD_NO_PREDICTION', 'VD_NO_MEMORY', 'VD_SLAM_WORKER']) delete env[k]

function polyline(points) {
  const segments = []
  let length = 0
  for (let i = 1; i < points.length; i++) {
    const [x, y] = points[i - 1],
      dx = points[i][0] - x,
      dy = points[i][1] - y
    const size = Math.hypot(dx, dy)
    if (size > 0) segments.push({ x, y, size, ux: dx / size, uy: dy / size, s: length })
    length += size
  }
  return { segments, length }
}
const roads = world.roads.flatMap((r) => polyline(r.points).segments)
function nearest(p, segments) {
  let d2 = Infinity,
    s = 0
  for (const e of segments) {
    const x = p.x - e.x,
      y = p.y - e.y,
      a = Math.max(0, Math.min(e.size, x * e.ux + y * e.uy))
    const dd = (x - e.ux * a) ** 2 + (y - e.uy * a) ** 2
    if (dd < d2) {
      d2 = dd
      s = e.s + a
    }
  }
  return { error: Math.sqrt(d2), s }
}
// The front bumper crosses the transverse line through a signal mast.
// The mast stands 2.8 m to the right of its lane. Require the matching
// direction and a crossing in that lane, then interpolate the phase time.
function crossing(signal, before, after) {
  const c = Math.cos(signal.yaw),
    s = Math.sin(signal.yaw)
  function local(p) {
    const x = p.x + 3.25 * Math.cos(p.yaw) - signal.x,
      y = p.y + 3.25 * Math.sin(p.yaw) - signal.y
    return { along: x * c + y * s, left: y * c - x * s }
  }
  const a = local(before.ego),
    b = local(after.ego)
  if (a.along >= 0 || b.along < 0 || Math.cos(after.ego.yaw - signal.yaw) < 0.7) return
  const k = -a.along / (b.along - a.along)
  if (Math.abs(a.left + k * (b.left - a.left) - 2.8) > 1.8) return
  const time = before.time + k * (after.time - before.time)
  const phase = (time + (Math.abs(s) > 0.7 ? 12 : 0)) % 24
  return { time, colour: phase < 10 ? 'green' : phase < 12 ? 'yellow' : 'red', x: signal.x, y: signal.y }
}
const round = (n) => (typeof n === 'number' ? +n.toFixed(5) : n)
const csv = (rows) =>
  [Object.keys(rows[0]).join(','), ...rows.map((row) => Object.values(row).map(round).join(','))].join(
    '\n',
  ) + '\n'

async function evaluate(index, dest) {
  const begin = Date.now()
  const args = [
    '--destination',
    String(index),
    '--seed',
    String(seed),
    '--policy',
    weights,
    '--frames',
    String(budget),
    '--runtime',
    '',
  ]
  const child = spawn(exe, args, { env, stdio: ['ignore', 'pipe', 'inherit'] })
  const closed = new Promise((resolve, reject) => {
    child.once('error', reject)
    child.once('close', (code) => resolve(code))
  })
  const frames = [],
    lights = []
  let route,
    previous,
    distance = 0
  console.log('Evaluating', dest.name)
  for await (const line of createInterface({ input: child.stdout })) {
    const q = JSON.parse(line)
    if (
      q.frame !== frames.length + 1 ||
      q.goal !== index ||
      q.source !== 'CPU' ||
      q.policy !== 'Imitation' ||
      q.manual
    )
      throw Error('Unexpected snapshot for ' + dest.name)
    if (!route && q.path.length > 1) route = polyline(q.path)
    if (previous) {
      distance += Math.hypot(q.ego.x - previous.ego.x, q.ego.y - previous.ego.y)
      for (const lamp of signals) {
        const event = crossing(lamp, previous, q)
        if (event) lights.push(event)
      }
    }
    const routePos = route ? nearest(q.ego, route.segments) : null
    frames.push({
      frame: q.frame,
      time: q.time,
      x: q.ego.x,
      y: q.ego.y,
      yaw: q.ego.yaw,
      speed: q.ego.speed,
      est_x: q.estimate.x,
      est_y: q.estimate.y,
      tracking: +q.tracking,
      pose_error_m: Math.hypot(q.ego.x - q.estimate.x, q.ego.y - q.estimate.y),
      station_m: routePos?.s,
      route_error_m: routePos?.error,
      road_center_m: nearest(q.ego, roads).error,
      collision: +q.collision,
      veto: +q.veto,
      mode: q.mode,
      reason: q.reason,
      signal_readings: q.signs
        .filter((s) => ['red', 'yellow', 'green'].includes(s.kind))
        .map((s) => s.kind)
        .join('|'),
    })
    previous = q
    if (q.frame % 150 === 0) console.log(index, q.frame, q.time, q.ego.x, q.ego.y, q.reason)
  }
  const code = await closed
  const last = frames.at(-1),
    n = frames.length
  if (code !== 0 || !route || !last || (n < budget && last.reason !== 'at destination'))
    throw Error('Incomplete drive ' + index)
  if (JSON.stringify(initial) !== JSON.stringify(await frozen())) throw Error('Frozen artifacts changed')
  const count = (fn) => frames.filter(fn).length,
    max = (fn) => Math.max(...frames.map(fn))
  const collision = +frames.some((f) => f.collision),
    offroad = count((f) => f.road_center_m > 3.65)
  const error = Math.hypot(last.x - dest.point[0], last.y - dest.point[1])
  const arrived = +(
    last.reason === 'at destination' &&
    error <= 1.5 &&
    Math.abs(last.speed) < 0.05 &&
    !collision
  )
  const red = lights.filter((l) => l.colour === 'red').length
  const errors = frames.map((f) => f.pose_error_m).sort((a, b) => a - b)
  const row = {
    id: index,
    destination: dest.name,
    seed,
    frames: n,
    sim_s: last.time,
    route_m: route.length,
    travel_m: distance,
    max_progress_pct: (100 * max((f) => f.station_m)) / route.length,
    goal_error_m: error,
    arrived,
    collision,
    signal_crossings: lights.length,
    red_crossings: red,
    offroad_frames: offroad,
    clean_arrival: +(arrived && !red && !offroad),
    valid_ratio: count((f) => f.tracking) / n,
    rmse_xy_m: Math.sqrt(errors.reduce((s, e) => s + e * e, 0) / n),
    p95_xy_m: errors[Math.ceil(0.95 * n) - 1],
    max_xy_m: errors.at(-1),
    pose_gt_1m_frames: count((f) => f.pose_error_m > 1),
    pose_gt_2m_frames: count((f) => f.pose_error_m > 2),
    max_route_error_m: max((f) => f.route_error_m),
    route_gt_09m_frames: count((f) => f.route_error_m > 0.9),
    max_road_center_m: max((f) => f.road_center_m),
    veto_frames: count((f) => f.veto),
    stationary_s: count((f) => Math.abs(f.speed) < 0.05) * 0.1,
    final_reason: last.reason,
    wall_s: (Date.now() - begin) / 1000,
  }
  await writeFile(join(folder, 'route-' + index + '.csv'), csv(frames))
  await writeFile(join(folder, 'lights-' + index + '.json'), JSON.stringify(lights, null, 2) + '\n')
  console.log(csv([row]).trim())
  return row
}
await mkdir(folder, { recursive: true })
await writeFile(
  join(folder, 'artifacts.json'),
  JSON.stringify({ seed, budget, ...initial }, null, 2) + '\n',
)
const jobs = Array.from(world.destinations.entries()).filter(([id]) =>
  process.env.VD_DESTINATION === undefined || id===Number(process.env.VD_DESTINATION))
if (!jobs.length) throw Error('Unknown VD_DESTINATION')
const rows = []
async function worker() {
  while (jobs.length) {
    const [index, dest] = jobs.shift()
    rows.push(await evaluate(index, dest))
  }
}
const count=Number(process.env.VD_JOBS || 2)
if(!Number.isInteger(count)||count<1||count>16)throw Error('Choose VD_JOBS between 1 and 16')
await Promise.all(Array.from({length:count},worker))
await writeFile(join(folder, 'summary.csv'), csv(rows.sort((a,b)=>a.id-b.id)))
