// Exercise the native camera pipeline and the same stdin protocol as the UI.
import assert from 'node:assert/strict'
import { spawn } from 'node:child_process'
import { createInterface } from 'node:readline'
import { once } from 'node:events'

const child = spawn(process.env.VD_TEST_EXE || 'build/vd_drive', ['--policy', 'build/policy.bin', '--runtime', ''], {
  stdio: ['pipe', 'pipe', 'inherit'],
})
const timer = setTimeout(() => {
  console.error('drive test timed out')
  child.kill()
}, 45000)
const lines = createInterface({ input: child.stdout })[Symbol.asyncIterator]()
async function next(cmd = '') {
  if (cmd) child.stdin.write(cmd + '\n')
  const result = await lines.next()
  assert(!result.done, 'missing snapshot after ' + cmd)
  return JSON.parse(result.value)
}
try {
  const first = await next()
  assert(first.tracking && first.features > 0 && first.paused && first.path.length > 10)
  const reroute = await next('goal 1')
  assert.equal(reroute.frame, 1)
  assert.equal(reroute.goal, 1)
  assert(reroute.path.at(-1)[0] > 70)
  assert((await next('manual')).manual)
  const forward = await next('keys 1 1\nstep')
  assert(forward.ego.speed > 0 && forward.ego.x > first.ego.x && forward.steering > 0 && forward.paused)
  let stop = await next('stop')
  while (!stop.paused) stop = await next()
  assert(stop.emergency && Math.abs(stop.ego.speed) < 0.05)
  const reset = await next('auto\ngoal 0\nreset')
  assert(!reset.emergency && !reset.manual && reset.paused && reset.tracking)
  assert.deepEqual(reset.ego, first.ego)
  const step = await next('step')
  assert.equal(step.frame, 2)
  assert(step.ego.speed > 0 && step.tracking && !step.collision)
  console.log(
    'Passed camera, routing, manual takeover, emergency braking, reset and single-step checks.',
  )
} finally {
  const exited = once(child, 'exit')
  child.stdin.end('quit\n')
  if (child.exitCode === null && child.signalCode === null) await exited
  clearTimeout(timer)
}
