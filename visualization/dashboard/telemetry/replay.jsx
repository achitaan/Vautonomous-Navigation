import { Inspector } from './inspector'
import React, { useState, useRef, useEffect, useMemo, useId } from 'react'
import {
  ChevronsRight,
  ChevronDown,
  Video,
  Play,
  Pause,
  GitCompareArrows,
  RotateCcw,
  Octagon,
  Camera,
  Archive,
  StepBack,
  StepForward,
  ListTree,
  SlidersHorizontal,
  ScanLine,
  Layers,
  Maximize2,
  Minimize2,
  Crosshair,
  Timer,
  Gauge,
  MapPin,
} from 'lucide-react'
import { metrics, images, last, fmt, timeLabel } from './data'
import { DriveMap } from './map'
const clamp = (n, hi) => Math.max(0, Math.min(hi, n))
const colorFor = {
  CRUISE: '#51d9c1',
  CAUTION: '#f0ad66',
  STOP: '#ed8a6f',
  WAIT: '#f6b04b',
  ARRIVE: '#9d9ff6',
  YIELD: '#d98fdd',
  FOLLOW: '#74aff4',
}
const titleFor = (x) => x.charAt(0) + x.slice(1).toLowerCase()

function Chart({ run, k, change, f, seek, other }) {
  const [name, unit, c, precision] = metrics[k]
  const id = 's' + useId().replace(/[^A-Za-z0-9]/g, '')
  const { a, b, scale, hi } = useMemo(() => {
    const vals = run.frames.map((p) => p[k]).filter(Number.isFinite)
    const second = other?.frames.map((p) => p[k]).filter(Number.isFinite) || []
    const both = vals.concat(second)
    const hi = both.reduce((a, b) => Math.max(a, b), 0),
      lo = both.reduce((a, b) => Math.min(a, b), 0)
    const scale = (v) => 64 - ((v - lo) / (hi - lo || 1)) * 60
    const route = (s) => {
      let move = true,
        d = ''
      for (const p of s.frames) {
        if (p.t > run.time) break
        if (!Number.isFinite(p[k])) {
          move = true
          continue
        }
        d += (move ? 'M' : 'L') + fmt((p.t / run.time || 0) * 320, 2) + ' ' + fmt(scale(p[k]), 2)
        move = false
      }
      return d
    }
    return { a: route(run), b: other && second.length ? route(other) : null, scale, hi, lo }
  }, [run, other, k])
  const scrub = (e) => {
    const box = e.currentTarget.getBoundingClientRect()
    seek(Math.round(clamp((e.clientX - box.left) / box.width, 1) * (run.frames.length - 1)))
  }
  const x = (f.t / run.time || 0) * 320
  const Icon = k === 'v' ? Gauge : k === 'error' ? Crosshair : k === 'ms' ? Timer : ScanLine
  return (
    <div className="panel chart" style={{ '--signal': c }}>
      <div className="top">
        <div className="chartname">
          <Icon />
          {name}
          <ChevronDown />
          <select aria-label={'Plot ' + name} value={k} onChange={(e) => change(e.target.value)}>
            {run.signals.map((s) => (
              <option key={s} value={s}>
                {metrics[s][0]}
              </option>
            ))}
          </select>
        </div>
        <small>
          {other ? (b ? 'Overlay' : 'No matching signal') : 'Max ' + fmt(hi, precision)}
        </small>
      </div>
      <div className="reading">
        {fmt(f[k], precision)} <small>{unit}</small>
      </div>
      <svg
        viewBox="0 0 320 72"
        preserveAspectRatio="none"
        role="img"
        aria-label={name + ' over simulated time'}
        onPointerDown={(e) => {
          e.currentTarget.setPointerCapture(e.pointerId)
          scrub(e)
        }}
        onPointerMove={(e) => {
          if (e.currentTarget.hasPointerCapture(e.pointerId)) scrub(e)
        }}
      >
        <defs>
          <linearGradient id={id} x1="0" y1="0" x2="0" y2="1">
            <stop offset="0" stopColor={c} stopOpacity=".24" />
            <stop offset="1" stopColor={c} stopOpacity=".01" />
          </linearGradient>
        </defs>
        {[5, 35, 65].map((y) => (
          <line key={y} x2="320" y1={y} y2={y} stroke="#2c3b4a" strokeDasharray="3 4" />
        ))}
        {a && run.frames.length > 1 && !a.slice(1).includes('M') && (
          <path d={a + 'L320 68L0 68Z'} fill={'url(#' + id + ')'} />
        )}
        {b && (
          <path
            d={b}
            stroke="white"
            strokeWidth="1.6"
            opacity=".75"
            strokeDasharray="5 3"
            fill="none"
          />
        )}
        <path
          d={a}
          fill="none"
          stroke={c}
          strokeWidth="2"
          strokeLinejoin="round"
          vectorEffect="non-scaling-stroke"
        />
        <line x1={x} x2={x} y1="1" y2="70" stroke="#dae8ff" strokeOpacity=".75" strokeWidth="1.2" />
        {Number.isFinite(f[k]) && (
          <circle cx={x} cy={scale(f[k])} r="4.2" fill={c} stroke="#101a24" strokeWidth="1.6" />
        )}
      </svg>
      <div className="axis">
        <span>0 s</span>
        <span>{fmt(run.time / 2, 1)} s</span>
        <span>{fmt(run.time, 1)} s</span>
      </div>
    </div>
  )
}

function Transport({ run, f, playing, toggle, seek, rate, setRate }) {
  const segments = useMemo(() => {
    const arr = []
    run.frames.forEach((p) => {
      if (last(arr)?.mode !== p.mode) arr.push({ i: p.i, mode: p.mode, n: 0 })
      last(arr).n++
    })
    return arr
  }, [run])
  return (
    <div className="panel transport">
      <div className="buttons">
        <button
          aria-label="Previous frame"
          title="Previous frame (←)"
          onClick={() => seek(f.i - 1)}
        >
          <StepBack />
        </button>
        <button
          className="play"
          aria-label={playing ? 'Pause' : 'Play'}
          title="Play / pause (space)"
          onClick={toggle}
        >
          {playing ? <Pause /> : <Play />}
        </button>
        <button aria-label="Next frame" title="Next frame (→)" onClick={() => seek(f.i + 1)}>
          <StepForward />
        </button>
      </div>
      <div className="timestamp mono">
        {timeLabel(f.t)} <span>/ {timeLabel(run.time)}</span>
      </div>
      <div className="scrub">
        <div className="bands">
          {segments.map((s) => (
            <div key={s.i} style={{ flex: s.n, background: colorFor[s.mode] || '#77b8ff' }} />
          ))}
        </div>
        <div className="wash" style={{ left: (f.i / (run.frames.length - 1) || 0) * 100 + '%' }} />
        {run.events
          .filter((e) => ['bad', 'warn'].includes(e.tone))
          .map((e, i) => (
            <i key={i} style={{ left: (e.i / run.frames.length) * 100 + '%' }} />
          ))}
        <input
          type="range"
          min="0"
          max={run.frames.length - 1}
          value={f.i}
          aria-label="Replay timeline"
          onChange={(e) => seek(+e.target.value)}
        />
      </div>
      <span className="frame mono">
        Frame {f.i + 1} / {run.frames.length}
      </span>
      <div className="rate">
        {rate}×<ChevronDown />
        <select value={rate} onChange={(e) => setRate(+e.target.value)} aria-label="Playback speed">
          {[0.25, 0.5, 1, 2, 4, 8].map((n) => (
            <option key={n} value={n}>
              {n}×
            </option>
          ))}
        </select>
      </div>
    </div>
  )
}

export function Replay({ run, other, showList, compare, closeCompare, send, capture, startFrame }) {
  const live = run.live
  const [inspector, inspect] = useState('Decisions')
  function display(section) {
    inspect(section)
    setExpand(false)
    setModel(
      section === 'Perception' || section === 'Pathfinding' || (!live && section === 'Visual SLAM'),
    )
    if (live) setView(section === 'Visual SLAM' ? 'Left camera' : 'Chase camera')
  }
  const [view, setView] = useState('Chase camera'),
    [chase, setChase] = useState(null),
    [missing, setMissing] = useState(false)
  const [cursor, setIndex] = useState(startFrame ?? (run.video ? 17 : 0)),
    index = live ? run.frames.length - 1 : cursor,
    [rate, setRate] = useState(1),
    [playing, setPlay] = useState(false),
    [model, setModel] = useState(false),
    [expand, setExpand] = useState(false)
  const [keys, setKeys] = useState(() => {
    const available = run.signals
    const priority =
      run.handling || live
        ? ['cross', 'request', 'v', 'error']
        : run.group === 'Vision'
          ? ['estV', 'error', run.label.startsWith('Oncoming') ? 'tracks' : 'confidence', 'ms']
          : run.group === 'Route tests'
            ? ['v', 'error', 'route', 'road']
            : ['v', 'error', 'features', 'ms']
    return Array.from(new Set([...priority, ...available]))
      .filter((k) => available.includes(k))
      .slice(0, 4)
  })
  const f = run.frames[index],
    evList = useRef(null)
  const seek = (i) => {
    if (live) return
    setPlay(false)
    setIndex(clamp(i, run.frames.length - 1))
  }
  const toggle = () => {
    if (live) return send(f.q.paused ? 'start' : 'pause')
    if (index >= run.frames.length - 1) setIndex(0)
    setPlay(!playing)
  }
  const hit = run.events.reduce((v, e, i) => (e.i <= index ? i : v), -1)
  useEffect(() => {
    if (!playing) return
    const start = performance.now(),
      origin = f.t
    let raf
    function tick(now) {
      const t = origin + ((now - start) * rate) / 1000
      if (t >= run.time) {
        setIndex(run.frames.length - 1)
        setPlay(false)
        return
      }
      setIndex((i) => {
        while (i + 1 < run.frames.length && run.frames[i + 1].t <= t) i++
        return i
      })
      raf = requestAnimationFrame(tick)
    }
    raf = requestAnimationFrame(tick)
    return () => cancelAnimationFrame(raf)
  }, [playing, rate])
  useEffect(() => {
    function keyboard(e) {
      if (e.target.closest('input,select,button,textarea') || e.altKey || e.ctrlKey || e.metaKey)
        return
      if (e.key === ' ') {
        e.preventDefault()
        toggle()
      }
      if (e.key === 'ArrowRight') seek(index + 1)
      if (e.key === 'ArrowLeft') seek(index - 1)
      if (e.key === 'Escape') setExpand(false)
    }
    window.addEventListener('keydown', keyboard)
    return () => window.removeEventListener('keydown', keyboard)
  })
  useEffect(() => {
    if (evList.current && hit >= 0)
      evList.current.scrollTop = Math.max(0, evList.current.children[hit].offsetTop - 72)
  }, [hit])
  const info = [
    ['Simulated position', fmt(f.x) + ' / ' + fmt(f.y) + ' m'],
    ['Estimated position', f.valid ? fmt(f.X) + ' / ' + fmt(f.Y) + ' m' : 'Invalid'],
    ['SLAM status', f.valid ? 'Tracking' : 'Lost'],
    [
      f.q?.lane && f.q.source === 'Gazebo' ? 'Modeled steering' : 'Steering angle',
      Number.isFinite(f.steer) && fmt(f.steer, 1) + '°',
    ],
    ['Visible range', Number.isFinite(f.visible) && fmt(f.visible, 1) + ' m'],
    ['Control signal', f.signs || '—'],
    ['Tracked objects', f.tracks],
    ['Occupied samples', f.occupied],
    ['Decision', titleFor(f.mode)],
    ['Reason', f.reason],
    ['Supervisor', f.q || run.group !== 'Vision' ? (f.veto ? 'Override' : 'Clear') : null],
    ['Contact', run.group === 'Vision' ? null : f.collision ? 'Yes' : 'No'],
  ].filter((a) => a[1] != null && a[1] !== false)
  const missed = run.outcome === 'Goal missed' || run.outcome === 'Timed out' || run.hit
  return (
    <div className={expand ? 'expanded' : ''}>
      <div className="heading">
        <div>
          <div className="runname">
            {live ? (
              <div className="pick">
                <h1>{run.title}</h1>
                <ChevronDown />
                <select
                  aria-label="Destination"
                  value={run.dest}
                  onChange={(e) => {
                    send('pause')
                    send('goal ' + e.target.value)
                  }}
                >
                  {run.world.destinations.map((d, i) => (
                    <option key={i} value={i}>
                      {d.name}
                    </option>
                  ))}
                </select>
              </div>
            ) : (
              <button onClick={showList} title="Choose another run">
                <h1>{run.title}</h1>
                <ChevronDown />
              </button>
            )}
            <span className={'pill ' + run.color}>{run.outcome}</span>
          </div>
          <div className="sub">
            <MapPin />
            {run.world?.name || 'Imported log'}
            <b /> {run.group}
            <b />
            {run.label}
          </div>
        </div>
        <div className="summary">
          <div>
            <small>Distance driven</small>
            <strong>{fmt(run.travel, 1)} m</strong>
          </div>
          <div>
            <small>Pose RMSE</small>
            <strong>{fmt(run.rmse)} m</strong>
          </div>
          <div>
            <small>{live ? 'To goal' : run.miss != null ? 'Goal error' : 'Tracking'}</small>
            <strong className={missed ? 'orange' : ''}>
              {run.miss != null
                ? fmt(run.miss) + ' m'
                : fmt((run.tracked / run.frames.length) * 100, 1) + '%'}
            </strong>
          </div>
          {!live && (
            <button className="btn" onClick={compare}>
              <GitCompareArrows />
              Compare
            </button>
          )}
        </div>
      </div>
      {other && (
        <div className="compareBar">
          <i />
          Dashed overlay · {other.title} / {other.label} · First{' '}
          {fmt(Math.min(run.time, other.time), 1)} s<button onClick={closeCompare}>Remove</button>
        </div>
      )}
      <div className="viewers">
        {(run.video || live) && !model ? (
          <div className="camera panel">
            {live ? (
              <img
                key={view}
                alt={view}
                src={
                  view === 'Chase camera'
                    ? '/chase/' + f.q.camera_ns + '.jpg'
                    : '/' + view.split(' ')[0].toLowerCase() + '.jpg?stamp=' + f.q.camera_ns
                }
                onError={() => setMissing(true)}
                onLoad={({ currentTarget }) => {
                  setMissing(false)
                  if (view !== 'Chase camera') return
                  // The browser may still be displaying a previous exposure.
                  // Label only the image it has actually decoded.
                  const stamp = Number(currentTarget.currentSrc.split('/').pop().slice(0, -4))
                  const sample = run.frames.findLast((p) => p.q.camera_ns === stamp)
                  if (sample) setChase({ stamp, frame: sample.q.frame })
                }}
              />
            ) : (
              <img
                draggable="false"
                alt={'Gazebo chase camera, frame ' + (index + 1)}
                src={'data:image/webp;base64,' + images[run.video][index]}
              />
            )}
            {live && missing && (
              <div className="noimage">Frame unavailable · choose a stereo camera</div>
            )}
            <div className="camerahead">
              {live ? (
                <span className="pick">
                  <Camera />
                  {view}
                  <ChevronDown />
                  <select
                    aria-label="Camera"
                    value={view}
                    onChange={(e) => setView(e.target.value)}
                  >
                    {['Chase camera', 'Left camera', 'Right camera', 'Depth preview'].map((v) => (
                      <option key={v}>{v}</option>
                    ))}
                  </select>
                </span>
              ) : (
                <span>
                  <Video />
                  Chase camera
                </span>
              )}
              <button
                onClick={() => {
                  display('Perception')
                  setExpand(false)
                }}
                title="See the recorded world model"
              >
                <Layers />
                World model
              </button>
              <button
                aria-label={expand ? 'Collapse' : 'Expand camera'}
                onClick={() => setExpand(!expand)}
              >
                {expand ? <Minimize2 /> : <Maximize2 />}
              </button>
            </div>
            <div className="camerahud">
              <div>
                {fmt(f.v, 1)} <small>km/h</small>
              </div>
              {live && view === 'Chase camera' && !missing && (
                <span
                  aria-label="Displayed camera frame"
                  className={chase && f.q.frame - chase.frame > 1 ? 'late' : ''}
                >
                  {chase && chase.stamp >= run.frames[0].q.camera_ns
                    ? 'Camera · ' + chase.frame
                    : 'Loading camera'}
                </span>
              )}
              <span>
                <i />
                {titleFor(f.mode)}
              </span>
            </div>
          </div>
        ) : (
          <div className="local">
            <DriveMap run={run} f={f} local />
            {(live || run.video) && (
              <button className="return" onClick={() => display('Decisions')}>
                <Video />
                {view}
              </button>
            )}
          </div>
        )}
        <DriveMap run={run} f={f} />
      </div>
      {live ? (
        <div className="panel transport online">
          <button className="btn primary" onClick={toggle}>
            {f.q.paused ? (
              <>
                <Play />
                Start drive
              </>
            ) : (
              <>
                <Pause />
                Pause
              </>
            )}
          </button>
          <button className="btn" disabled={!f.q.paused} onClick={() => send('step')}>
            <StepForward />
            Step
          </button>
          <button className="btn" onClick={() => send('reset')}>
            <RotateCcw />
            Reset
          </button>
          <span className="mono">
            {timeLabel(f.t)} · Frame {f.q.frame}
          </span>
          <strong>
            {f.q.manual ? 'Manual' : titleFor(f.mode)} · {f.reason}
          </strong>
          <button className="btn" onClick={capture}>
            <Archive />
            Save replay
          </button>
          <button className="btn brake" onClick={() => send('stop')}>
            <Octagon />
            Brake
          </button>
        </div>
      ) : (
        <Transport {...{ f, run, playing, toggle, seek, rate, setRate }} />
      )}
      {f.q && <Inspector f={f} tab={inspector} change={display} />}
      <div className="sectionHeading">
        <h2>Telemetry</h2>
        <div className="sub">
          <span className={f.valid ? 'dot' : 'dot lost'} />
          {f.valid ? 'SLAM tracking' : 'SLAM lost'}
          <b />
          {run.tracked} / {run.frames.length} frames
        </div>
      </div>
      <div className="cards" style={{ '--count': keys.length }}>
        {keys.map((k, i) => (
          <Chart
            key={i}
            {...{ run, f, k, seek, other }}
            change={(v) => setKeys(keys.map((s, j) => (j === i ? v : s)))}
          />
        ))}
      </div>
      <div className="under">
        <section className="panel">
          <div className="panelbar">
            <strong>
              <ListTree />
              Drive events
            </strong>
            <small>{live ? 'Live history' : 'Jump to a frame'}</small>
          </div>
          <div className="events" ref={evList}>
            {run.events.map((e, i) => (
              <button
                key={i}
                disabled={live}
                onClick={() => seek(e.i)}
                className={hit === i ? 'selected' : ''}
              >
                <time>{timeLabel(run.frames[e.i].t)}</time>
                <i className={e.tone} />
                <span>{e.title}</span>
                <ChevronsRight />
              </button>
            ))}
          </div>
        </section>
        <section className="panel">
          <div className="panelbar">
            <strong>
              <SlidersHorizontal />
              Frame details
            </strong>
            <small>
              {timeLabel(f.t)} · {titleFor(f.mode)}
            </small>
          </div>
          <dl className="snapshot">
            {info.map(([s, v]) => (
              <div key={s}>
                <dt>{s}</dt>
                <dd>{v}</dd>
              </div>
            ))}
          </dl>
        </section>
      </div>
      {live ? (
        <div className="note">
          Gazebo Fortress · ROS 2 Humble · 960 × 540 stereo at 10 Hz simulated time. Use the
          destination menu to change the route. Space toggles driving. Save replay pauses and copies
          the current telemetry to this tab. Export CSV before leaving. Live history covers up to
          3,600 samples per drive. The complete log is written to build/last.jsonl.
        </div>
      ) : (
        <div className="note">
          <strong>{run.source}</strong> ·{' '}
          {run.video
            ? 'Recorded at 10 Hz. The chase camera was excluded from the driver inputs. '
            : run.group === 'Vision'
              ? 'Fixed stereo replay. Speed is an estimate and the control decisions are shadow outputs. '
              : 'Trajectory replay from recorded positions. '}
          Time is simulated.{' '}
          {run.group === 'Vision'
            ? 'Frame time measures perception only.'
            : 'Frame time uses wall-clock processing time when available.'}{' '}
          Pose RMSE measures horizontal position error over valid samples.{' '}
          {run.group === 'Short drives' &&
            'Roads show the fixed valley layout. Scenery is illustrative for these randomized seeds.'}
        </div>
      )}
    </div>
  )
}
