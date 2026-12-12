// Independent scoring process. No truth fields are fed back to the driver.
import { createInterface } from 'node:readline'
import { spawn } from 'node:child_process'
import { mkdir, writeFile, readFile } from 'node:fs/promises'
import { createHash } from 'node:crypto'
const out = process.argv[2] || 'build/closed-loop'
await mkdir(out, { recursive: true })
const jobs = []
for (let i = 0; i < 30; i++) jobs.push(['learned', 8000 + i])
for (let i = 0; i < 5; i++)
  for (const policy of ['expert', 'single_frame', 'no_prediction', 'low_res'])
    jobs.push([policy, 8000 + i])
const headers = [
  'profile',
  'seed',
  'frames',
  'sim_s',
  'arrived',
  'collision',
  'goal_error_m',
  'valid_ratio',
  'rmse_xy_m',
  'peak_speed_mps',
  'veto_frames',
  'mean_ms',
  'p95_ms',
  'wall_s',
]
async function episode([profile, seed]) {
  const args = [
    '--frames',
    '240',
    '--seed',
    String(seed),
    '--runtime',
    '',
    '--width',
    profile === 'low_res' ? '640' : '960',
  ]
  if (profile !== 'expert') args.push('--policy', 'build/policy.bin')
  const start = Date.now()
  const child = spawn('build/vd_drive', args, {
    env: {
      ...process.env,
      ...(profile === 'single_frame' ? { VD_NO_MEMORY: '1' } : {}),
      ...(profile === 'no_prediction' ? { VD_NO_PREDICTION: '1' } : {}),
    },
    stdio: ['ignore', 'pipe', 'inherit'],
  })
  const finish = new Promise((resolve, reject) =>
    child.on('close', (code) => (code === 0 ? resolve() : reject(Error('drive failed ' + code)))),
  )
  const frames = []
  for await (const line of createInterface({ input: child.stdout })) {
    const q = JSON.parse(line)
    frames.push([
      q.frame,
      q.time,
      q.ego.x,
      q.ego.y,
      q.ego.speed,
      q.estimate.x,
      q.estimate.y,
      +q.tracking,
      +q.collision,
      +q.veto,
      q.mode,
      q.reason,
      q.latency,
    ])
  }
  await finish
  const last = frames.at(-1),
    n = frames.length
  if (!last || last[0] !== n || (n < 240 && last[11] !== 'at destination')) throw Error('incomplete run')
  const distance = Math.hypot(last[2] + 35, last[3] + 81.8)
  const hit = frames.some((f) => f[8])
  const ok = distance <= 1.5 && Math.abs(last[4]) < 0.05 && !hit && last[11] === 'at destination'
  const avg = (fn) => frames.reduce((a, f) => a + fn(f), 0) / n
  const row = [
    profile,
    seed,
    n,
    last[1],
    +ok,
    +hit,
    distance,
    avg((f) => f[7]),
    Math.sqrt(avg((f) => (f[2] - f[5]) ** 2 + (f[3] - f[6]) ** 2)),
    Math.max(...frames.map((f) => f[4])),
    frames.filter((f) => f[9]).length,
    avg((f) => f[12]),
    frames.map((f) => f[12]).sort((a, b) => a - b)[Math.ceil(0.95 * n) - 1],
    (Date.now() - start) / 1000,
  ].map((x) => (typeof x === 'number' ? +x.toFixed(5) : x))
  console.log(row.join(','))
  await writeFile(
    out + '/' + profile + '-' + seed + '.csv',
    'frame,time,x,y,speed,est_x,est_y,tracking,collision,veto,action,reason,ms\n' +
      frames.map((f) => f.join(',')).join('\n') +
      '\n',
  )
  return row
}
const rows = []
async function worker() {
  while (jobs.length) rows.push(await episode(jobs.shift()))
}
await Promise.all(Array.from({ length: Number(process.env.VD_JOBS || 2) }, worker))
await writeFile(
  out + '/episodes.csv',
  [headers, ...rows.sort((a, b) => a[0].localeCompare(b[0]) || a[1] - b[1])]
    .map((x) => x.join(','))
    .join('\n') + '\n',
)
const sha = async (p) =>
  createHash('sha256')
    .update(await readFile(p))
    .digest('hex')
await writeFile(
  out + '/artifacts.json',
  JSON.stringify(
    { weights_sha256: await sha('build/policy.bin'), executable_sha256: await sha('build/vd_drive') },
    null,
    2,
  ) + '\n',
)
