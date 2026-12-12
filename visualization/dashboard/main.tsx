import React, { useState, useEffect, useRef } from 'react'
import { createRoot } from 'react-dom/client'
import {
  Activity,
  ArrowUpRight,
  CarFront,
  Check,
  ChevronDown,
  ChevronRight,
  Focus,
  Glasses,
  Hand,
  Keyboard,
  MapPin,
  Monitor,
  Navigation,
  Orbit,
  Pause,
  Play,
  RotateCcw,
  Route,
  Scan,
  StepForward,
  TrafficCone,
  Waypoints,
  X,
  Octagon,
  ShieldCheck,
  Layers,
  Expand,
  Camera,
} from 'lucide-react'
import '@fontsource-variable/manrope'
import '@fontsource/ibm-plex-mono/500.css'
import './style.css'
import { createScene } from './scene'
import type { Mode, State, World, Vec } from './types'

const views: [Mode, typeof Orbit, string][] = [
  ['Chase', CarFront, 'Follow the car'],
  ['Cockpit', Glasses, 'Driver view'],
  ['Orbit', Orbit, 'Drag to rotate'],
  ['Aerial', Scan, 'Overhead'],
  ['Model', Waypoints, 'Camera-derived world model'],
]
const fmt = (n: number) => String(n).padStart(2, '0')
const clock = (t: number) => fmt(Math.floor(t / 60)) + ':' + fmt(Math.floor(t % 60))
function MiniMap({
  w,
  s,
  goal,
  select,
  large = false,
}: {
  w: World
  s?: State
  goal: number
  select: (i: number) => void
  large?: boolean
}) {
  const path = (points: Vec[]) => points.map(([x, y]) => x + ',' + -y).join(' ')
  const [x0, y0, x1, y1] = w.bounds
  const [sx, sy, yaw] = w.spawn
  const p = s?.estimate ?? { x: sx, y: sy, yaw }
  const scale = Math.max(1, (x1 - x0) / 410)
  return (
    <svg
      className="mini"
      viewBox={w.name === 'Cedar Valley' ? '-171 -115 342 228' : [x0, -y1, x1 - x0, y1 - y0].join(' ')}
      aria-label={w.name + ' route map'}
      role="img"
    >
      <defs>
        <pattern id="grain" width="18" height="18" patternUnits="userSpaceOnUse">
          <path d="M18 0H0V18" fill="none" stroke="#b8cac0" strokeWidth=".35" />
        </pattern>
      </defs>
      <rect x={x0} y={-y1} width={x1 - x0} height={y1 - y0} fill="#dbe6d7" />
      {w.theme === 'cedar' && (
        <>
          <path
            fill="#c5dabc"
            d="M-400-130H-41Q-19-59-77-45T-151 18T-307 130H-360ZM171 10Q89 2 38 66T162 144H450V-180H126Z"
          />
          <path fill="#93cacf" d="M-101-64Q-56-85-50-58T-66-16Q-98-1-99-38Z" />
          <path fill="#f0ead4" d="M-113 15L-30 5L-23 68H-100ZM14-70L86-79L99-23L24-20Z" />
        </>
      )}
      <rect x={x0} y={-y1} width={x1 - x0} height={y1 - y0} fill="url(#grain)" />
      {w.props
        .filter((p) => ['house', 'barn'].includes(p.kind))
        .map((p, i) => (
          <rect key={i} x={p.x - p.w / 2} y={-p.y - p.d / 2} width={p.w} height={p.d} fill="#bcbeb1" />
        ))}
      {[7, 4.7].map((k) => (
        <g
          key={k}
          stroke={k === 7 ? '#bbc5b5' : '#fffffb'}
          strokeWidth={k}
          strokeLinejoin="round"
          strokeLinecap="round"
          fill="none"
        >
          {w.roads.map((r, i) => (
            <polyline key={i} points={path(r.points)} />
          ))}
        </g>
      ))}
      {s && s.goal === goal && (
        <polyline
          stroke="#0e997d"
          strokeWidth="4.2"
          strokeLinejoin="round"
          strokeLinecap="round"
          fill="none"
          points={path(s.path)}
        />
      )}
      {w.destinations.map(({ name, point: [x, y] }, i) => (
        <g
          className="pin"
          key={i}
          onClick={() => select(i)}
          transform={`translate(${x} ${-y}) scale(${scale})`}
        >
          <title>{name}</title>
          <circle r="12" fill="transparent" />
          <circle
            r={goal === i ? 8 : 5.7}
            fill={goal === i ? '#ed632c' : '#38554d'}
            stroke="white"
            strokeWidth="2"
          />
          {goal === i && <circle r="2.5" fill="white" />}
          {large && (
            <text
              textAnchor="middle"
              y={y < 0 ? 20 : -13}
              fontSize="8.8"
              fill="#203730"
              stroke="#e9eee3"
              strokeWidth="2.8"
              paintOrder="stroke"
              fontWeight="800"
            >
              {name}
            </text>
          )}
        </g>
      ))}
      <g transform={`translate(${p.x} ${-p.y}) scale(${scale}) rotate(${(-p.yaw * 180) / Math.PI})`}>
        <circle r="13" fill="#2b887b" opacity=".28" />
        <path
          d="M10 0L-7-7L-4 0L-7 7Z"
          fill="#076f64"
          stroke="#fff"
          strokeWidth="2"
          strokeLinejoin="round"
        />
      </g>
    </svg>
  )
}
function App({ world }: { world: World }) {
  const el = useRef<HTMLDivElement>(null),
    scene = useRef<ReturnType<typeof createScene> | null>(null)
  const socket = useRef<WebSocket | null>(null)
  const [s, setS] = useState<State>(),
    [mode, setMode] = useState<Mode>('Chase'),
    [connected, setConnected] = useState(false),
    [error, setError] = useState(''),
    [map, setMap] = useState(false),
    [modal, setModal] = useState(''),
    [replay, setReplay] = useState(false),
    [noGL, setNoGL] = useState(false)
  const [goal, setGoal] = useState(0),
    [events, setEvents] = useState<string[]>([]),
    [sensor, setSensor] = useState('left')
  const send = (line: string) => {
    if (socket.current?.readyState === 1) socket.current.send(line)
  }
  const choose = (i: number) => {
    if (replay) return
    setGoal(i)
    send('goal ' + i)
    setMap(false)
  }
  useEffect(() => {
    let disposed = false,
      prev = '',
      previousFrame = -1
    try {
      scene.current = createScene(el.current!, world)
    } catch (e) {
      console.error(e)
      setNoGL(true)
    }
    function connect() {
      const ws = new WebSocket(
        (location.protocol === 'https:' ? 'wss:' : 'ws:') + '//' + location.host + '/stream',
      )
      socket.current = ws
      ws.onopen = () => setConnected(true)
      ws.onclose = () => {
        setConnected(false)
        if (!disposed)
          setTimeout(() => {
            if (!disposed) connect()
          }, 1400)
      }
      ws.onmessage = (e) => {
        const q = JSON.parse(e.data)
        if (q.session) return setReplay(q.session === 'replay')
        if (q.error) return setError(q.error)
        setS(q)
        setGoal(q.goal)
        scene.current?.update(q)
        if (q.frame < previousFrame) {
          setEvents([])
          prev = ''
        }
        previousFrame = q.frame
        const key = q.mode + ' · ' + q.reason
        if (key !== prev) {
          prev = key
          setEvents((before) => [clock(q.time) + '   ' + key, ...before].slice(0, 40))
        }
      }
    }
    connect()
    return () => {
      disposed = true
      socket.current?.close()
      scene.current?.destroy()
    }
  }, [world])
  const change = (m: Mode) => {
    scene.current?.setMode(m)
    setMode(m)
  }
  useEffect(() => {
    const keys = new Set<string>()
    function move() {
      if (!s?.manual || !keys.size) return
      const down = (a: string, b: string) => Number(keys.has(a) || keys.has(b))
      send(
        'keys ' +
          (down('w', 'arrowup') - down('s', 'arrowdown')) +
          ' ' +
          (down('a', 'arrowleft') - down('d', 'arrowright')),
      )
    }
    function key(e: KeyboardEvent) {
      const k = e.key.toLowerCase()
      if (e.repeat) return
      if (k === 'escape') {
        setModal('')
        setMap(false)
      }
      if (k === ' ' && !modal && !map && !(e.target instanceof HTMLButtonElement)) {
        e.preventDefault()
        send(s?.paused ? 'start' : 'pause')
      }
      if (
        s?.manual &&
        ['w', 's', 'a', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'].includes(k)
      ) {
        e.preventDefault()
        keys.add(k)
        move()
      }
    }
    function up(e: KeyboardEvent) {
      if (keys.delete(e.key.toLowerCase())) {
        if (!keys.size) send('keys 0 0')
        else move()
      }
    }
    function blur() {
      keys.clear()
      if (s?.manual) send('keys 0 0')
    }
    const timer = setInterval(move, 140)
    window.addEventListener('keydown', key)
    window.addEventListener('keyup', up)
    window.addEventListener('blur', blur)
    return () => {
      clearInterval(timer)
      window.removeEventListener('keydown', key)
      window.removeEventListener('keyup', up)
      window.removeEventListener('blur', blur)
    }
  }, [s?.manual, s?.paused, modal, map])
  const dest = world.destinations[goal]
  const dist = s ? Math.hypot(dest.point[0] - s.estimate.x, dest.point[1] - s.estimate.y) : 0
  const status = s?.emergency
    ? 'Emergency stop'
    : s?.collision
      ? 'Contact detected'
      : s?.reason === 'at destination'
        ? 'Arrived'
        : s?.paused
          ? 'Paused'
          : s?.manual
            ? 'Manual control'
            : s?.mode.replaceAll('_', ' ').toLowerCase()
  const url = (t: string) => '/' + t + '.jpg?v=' + (s?.frame || 0)
  const kmh = Math.round(Math.abs(s?.ego.speed || 0) * 3.6)
  return (
    <main>
      <header>
        <div className="brand">
          <svg width="36" height="28" viewBox="0 0 38 28" fill="none">
            <path d="M1 2H9L20 20L31 2H37L22 27H16Z" fill="#64e9bf" />
            <path d="M13 2H26L19.5 13Z" fill="#e6fff6" />
          </svg>
          Vautonomous<span>Driving</span>
        </div>
        <div className="location">
          <MapPin size={15} />
          {world.name} <span>/</span> Ontario
        </div>
        <div className="session">
          <i className={connected && s && !error ? 'dot' : 'dot off'} />
          {error
            ? 'Offline'
            : !connected
              ? 'Connecting'
              : replay
                ? 'Replay'
                : s
                  ? 'Connected'
                  : 'Initializing'}
          <span className="divider" />
          <Monitor size={15} />
          {s?.source || 'CPU'}
          <button
            aria-label="Shortcuts"
            className="icon"
            title="Keyboard shortcuts"
            onClick={() => setModal('Controls')}
          >
            <Keyboard size={20} />
          </button>
        </div>
      </header>
      <div className="workspace">
        <section className="viewport">
          <div className="scene" ref={el} />
          {noGL && (
            <div className="fallback">
              {!replay && s && <img src={url('left')} />}
              <small>Camera view · WebGL unavailable</small>
            </div>
          )}
          <div className="topline">
            <div className="views">
              {views.map(([name, Icon, hint]) => (
                <button
                  title={name + ' · ' + hint}
                  key={name}
                  disabled={noGL}
                  onClick={() => change(name)}
                  className={mode === name ? 'active' : ''}
                >
                  <Icon size={16} />
                  <span>{name}</span>
                </button>
              ))}
            </div>
            <div className="time">
              <span className={s?.paused ? 'amber' : ''}>●</span>
              {clock(s?.time || 0)}
              <b>SIM</b>
            </div>
          </div>
          {(mode === 'Orbit' || mode === 'Model') && (
            <div className="hint">
              {mode === 'Model' ? 'Mint · landmarks   /   Amber · obstacles   /   ' : ' '}Drag to orbit ·
              Scroll to zoom
            </div>
          )}
          {error || !s ? <div className="loading">{error || 'Starting stereo vision…'}</div> : null}
          <div className="hud">
            <div className="speed">
              <span className="eyebrow">Speed</span>
              <div>
                <strong>{kmh}</strong>
                <span>km/h</span>
              </div>
              <div className="gauge">
                {Array.from({ length: 26 }, (_, i) => (
                  <i key={i} className={i <= kmh / 2 ? 'lit' : ''} />
                ))}
              </div>
              <div className="gears">
                <b>{(s?.ego.speed || 0) < 0 ? 'R' : 'D'}</b>{' '}
                <span>Steer {(((s?.steering || 0) * 180) / Math.PI).toFixed(1)}°</span>
              </div>
            </div>
            <div
              className="decision"
              onClick={() => setModal('Decision log')}
              role="button"
              tabIndex={0}
              onKeyDown={(e) => {
                if (e.key === 'Enter') setModal('Decision log')
              }}
            >
              <div className="status">
                <span className="pill">
                  <Activity size={15} />
                </span>
                <b>{status || 'Loading'}</b>
                <ChevronRight size={16} />
              </div>
              <div className="detail">
                {s?.paused && !s.emergency && s?.reason !== 'at destination'
                  ? 'Ready to drive'
                  : s?.reason}{' '}
                · {s?.manual ? 'Keyboard' : s?.policy + ' policy'}
              </div>
            </div>
          </div>
          {s?.manual && (
            <div className="manualhint">
              W / S &nbsp; Drive & reverse &nbsp; · &nbsp; A / D &nbsp; Steer
            </div>
          )}
        </section>
        <aside>
          <div className="sectionTitle">
            <h1>Route</h1>
            <button className="link" onClick={() => setMap(true)}>
              View map <ArrowUpRight size={15} />
            </button>
          </div>
          <div className="map">
            <MiniMap w={world} s={s} goal={goal} select={choose} />
            <span className="north">
              N <Navigation fill="currentColor" size={11} />
            </span>
          </div>
          <button className="dest" disabled={replay} onClick={() => setMap(true)}>
            <div className="target">
              <Route size={20} />
            </div>
            <div>
              <span className="eyebrow">Destination</span>
              <b>{dest.name}</b>
            </div>
            <span className="distance">{Math.round(dist)} m</span>
            <ChevronDown size={16} />
          </button>
          <div className="sectionTitle">
            <h2>Perception</h2>
            <button className="link" onClick={() => setModal('Sensors')} disabled={replay}>
              Sensors <Expand size={14} />
            </button>
          </div>
          <button className="feed" onClick={() => setModal('Sensors')} disabled={replay}>
            {!replay && s && <img src={url(sensor)} />}
            <span>
              <Camera size={13} />
              {replay ? 'Telemetry replay' : sensor === 'left' ? 'Front left' : sensor}
            </span>
          </button>
          <div className="readings">
            <div>
              <Focus />
              <span>Visual SLAM</span>
              <b className={s?.tracking ? 'good' : 'warn'}>
                {s?.tracking ? 'Tracking' : s ? 'Lost' : 'Starting'}
              </b>
            </div>
            <div>
              <Layers />
              <span>Landmarks</span>
              <b>{s?.features || 0}</b>
            </div>
            <div>
              <TrafficCone />
              <span>Tracked objects</span>
              <b>{s?.tracks.length || 0}</b>
            </div>
            <div>
              <ShieldCheck />
              <span>Supervisor</span>
              <b className={s?.veto ? 'warn' : 'good'}>{s?.veto ? 'Limiting' : 'Clear'}</b>
            </div>
          </div>
        </aside>
      </div>
      <footer>
        <div className="switch">
          <button
            className={!s?.manual ? 'selected' : ''}
            disabled={replay}
            onClick={() => send('auto')}
          >
            <Waypoints size={17} />
            Autonomous
          </button>
          <button
            className={s?.manual ? 'selected' : ''}
            disabled={replay}
            onClick={() => send('manual')}
          >
            <Hand size={17} />
            Manual
          </button>
        </div>
        <div className="transport">
          <button
            className="icon"
            aria-label="Restart"
            title="Reset car and map"
            disabled={replay}
            onClick={() => send('reset')}
          >
            <RotateCcw size={19} />
          </button>
          <button
            className="drive"
            disabled={!connected || !s || !!error || replay}
            onClick={() => send(s?.paused ? 'start' : 'pause')}
          >
            {s?.paused ? <Play fill="currentColor" /> : <Pause fill="currentColor" />}
            {replay ? 'Replay' : s?.paused ? (s.frame <= 1 ? 'Start drive' : 'Resume') : 'Pause'}
          </button>
          <button
            className="icon"
            title="Advance one step"
            aria-label="Single step"
            disabled={replay}
            onClick={() => send('step')}
          >
            <StepForward size={20} />
          </button>
        </div>
        <button className="stop" disabled={replay} onClick={() => send('stop')}>
          <Octagon size={17} strokeWidth={2.4} />
          Emergency stop
        </button>
      </footer>
      {(modal || map) && (
        <div
          className="scrim"
          onClick={() => {
            setModal('')
            setMap(false)
          }}
        >
          <article onClick={(e) => e.stopPropagation()}>
            <div className="sectionTitle">
              <h2>{map ? 'Choose destination' : modal}</h2>
              <button
                className="icon"
                aria-label="Close"
                onClick={() => {
                  setModal('')
                  setMap(false)
                }}
              >
                <X size={20} />
              </button>
            </div>
            {map && (
              <>
                <MiniMap w={world} s={s} select={choose} goal={goal} large />
                {world.destinations.map((d, i) => (
                  <button key={i} className="row" disabled={replay} onClick={() => choose(i)}>
                    <MapPin size={18} />
                    {d.name}
                    {i === goal ? <Check /> : <ChevronRight />}
                  </button>
                ))}
              </>
            )}
            {modal === 'Sensors' && (
              <div className="sensors">
                {[
                  'left',
                  'right',
                  'depth',
                  ...(s?.source === 'CPU' ? ['port', 'starboard', 'rear'] : []),
                ].map((t) => (
                  <button
                    key={t}
                    className="feed"
                    onClick={() => {
                      setSensor(t)
                      setModal('')
                    }}
                  >
                    <img src={url(t)} />
                    <span>{t}</span>
                  </button>
                ))}
              </div>
            )}
            {modal === 'Decision log' && (
              <>
                <p>
                  {s?.policy} · {s?.latency.toFixed()} ms per frame ·{' '}
                  {Math.round((s?.confidence || 0) * 100)}% tracking confidence
                </p>
                {events.map((e, i) => (
                  <div key={i} className="row mono">
                    {e}
                  </div>
                ))}
              </>
            )}
            {modal === 'Controls' && (
              <>
                <p>
                  Choose a destination from the map and start the drive. Use the spacebar to pause or
                  resume.
                </p>
                <p>
                  Switch to Manual and hold W to accelerate, S to reverse, A or D to steer. Release to
                  brake. Use Emergency stop to halt, then Resume to restart.
                </p>
                <p>
                  Orbit and Model support dragging and scrolling. Click the driving status to inspect
                  decisions. Distance is measured from the estimated pose in a straight line.
                </p>
              </>
            )}
          </article>
        </div>
      )}
    </main>
  )
}
fetch('/world.json')
  .then((r) => r.json())
  .then((world) => createRoot(document.getElementById('root')!).render(<App world={world} />))
