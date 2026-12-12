// Loopback only. The process owns one native simulation and publishes immutable
// snapshots. Browsers can only issue a small set of driving commands.
import { createServer } from 'node:http'
import { readFile, mkdir, writeFile, unlink } from 'node:fs/promises'
import { createWriteStream } from 'node:fs'
import { spawn, execFileSync } from 'node:child_process'
import { createInterface } from 'node:readline'
import { WebSocketServer } from 'ws'
import { setTimeout as delay } from 'node:timers/promises'
import { resolve, extname } from 'node:path'
import { fileURLToPath } from 'node:url'
process.chdir(fileURLToPath(new URL('../../', import.meta.url)))
const args = process.argv.slice(2)
const port = Number(process.env.PORT || 3000)
const dist = resolve('visualization/dashboard/dist')
const replay = args[0] === '--replay'
const runtime = 'build/live'
await mkdir(runtime, { recursive: true })
const seed = args.includes('--seed') ? String(Number(args[args.indexOf('--seed') + 1])) : '41'
const replayPath = args[1] || 'build/last.jsonl'
const world =
  (replay && (await readFile(replayPath + '.world').catch(() => null))) ||
  execFileSync('build/vd_world', [seed, ...(args.includes('--closure') ? ['closure'] : [])])
let latest = '',
  failure = '',
  child,
  log,
  ending = false,
  owner
const valid = /^(?:start|pause|step|reset|stop|auto|manual|goal [0-9]{1,2}|keys (?:0|1|-1) (?:0|1|-1))$/
const server = createServer(async (req, res) => {
  const file = req.url.split('?')[0]
  res.setHeader('Cache-Control', 'no-store')
  res.setHeader('X-Content-Type-Options', 'nosniff')
  if (!['GET', 'HEAD'].includes(req.method)) return res.writeHead(405).end()
  try {
    if (file === '/world.json')
      return res.writeHead(200, { 'Content-Type': 'application/json' }).end(world)
    if (file === '/health')
      return res
        .writeHead(latest && !failure ? 200 : 503, { 'Content-Type': 'application/json' })
        .end(JSON.stringify({ ready: !!latest, error: failure, replay }))
    if (file === '/state')
      return res
        .writeHead(latest ? 200 : 503, { 'Content-Type': 'application/json' })
        .end(latest || '{}')
    if (!replay && /^\/(left|right|depth|rear|port|starboard)\.jpg$/.test(file)) {
      const image = await readFile(runtime + file)
      return res.writeHead(200, { 'Content-Type': 'image/jpeg' }).end(image)
    }
    const filename = resolve(dist, '.' + (file === '/' ? '/index.html' : file))
    if (!filename.startsWith(dist + '/')) throw Error()
    const bytes = await readFile(filename)
    const type = {
      '.js': 'text/javascript',
      '.css': 'text/css',
      '.html': 'text/html',
      '.woff2': 'font/woff2',
      '.svg': 'image/svg+xml',
    }[extname(filename)]
    res.writeHead(200, { 'Content-Type': type || 'application/octet-stream' }).end(bytes)
  } catch {
    res.writeHead(404).end()
  }
})
const sockets = new WebSocketServer({
  server,
  path: '/stream',
  maxPayload: 128,
  verifyClient: ({ origin, req }) =>
    origin === 'http://' + req.headers.host &&
    ['localhost:' + port, '127.0.0.1:' + port].includes(req.headers.host),
})
function publish(line) {
  for (const ws of sockets.clients) if (ws.readyState === 1 && ws.bufferedAmount < 256000) ws.send(line)
}
sockets.on('connection', (ws) => {
  ws.send(JSON.stringify({ session: replay ? 'replay' : 'live' }))
  if (latest) ws.send(latest)
  if (failure) ws.send(JSON.stringify({ error: failure }))
  ws.on('message', (raw) => {
    const cmd = String(raw)
    if (!child || !valid.test(cmd)) return
    owner = ws
    child.stdin.write(cmd + '\n')
  })
  ws.on('close', () => {
    if (ws === owner && child) child.stdin.write('pause\n')
  })
  ws.on('error', () => ws.terminate())
})
function stop() {
  if (ending) return
  ending = true
  child?.stdin.end('quit\n')
  for (const s of sockets.clients) s.terminate()
  server.close()
  unlink('build/server.pid').catch(() => {})
  setTimeout(() => {
    child?.kill()
    process.exit(0)
  }, 2000).unref()
}
process.on('SIGTERM', stop)
process.on('SIGINT', stop)
server.listen(port, '127.0.0.1', async () => {
  await writeFile('build/server.pid', String(process.pid))
  console.log('Vautonomous Driving · http://127.0.0.1:' + port)
  if (replay) {
    const frames = (await readFile(replayPath, 'utf8')).trim().split('\n')
    if (!frames.length || frames.some((line) => !Number.isInteger(JSON.parse(line).frame)))
      throw Error('No valid replay frames')
    while (!ending)
      for (const line of frames) {
        if (ending) break
        latest = line
        publish(line)
        await delay(100)
      }
    return
  }
  await writeFile('build/last.jsonl.world', world)
  log = createWriteStream('build/last.jsonl')
  child = spawn('build/vd_drive', ['--runtime', runtime, ...args], {
    stdio: ['pipe', 'pipe', 'inherit'],
  })
  child.stdin.on('error', () => {})
  createInterface({ input: child.stdout }).on('line', (line) => {
    latest = line
    publish(line)
    log.write(line + '\n')
  })
  child.on('exit', (code) => {
    child = null
    log.end()
    if (!ending) {
      failure = 'Driving runtime stopped (' + code + '). Check the terminal.'
      publish(JSON.stringify({ error: failure }))
    }
  })
})
