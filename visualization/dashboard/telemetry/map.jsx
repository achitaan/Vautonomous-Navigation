import React, { useRef, useState, useLayoutEffect } from 'react'
import { Minus, Plus, Maximize, Map as MapIcon, LocateFixed, Layers3, ScanLine } from 'lucide-react'
import { fmt } from './data'
const teal = '#55ecd0',
  gold = '#ffb566'
function draw(ctx, run, frame, w, h, zoom, pan, follow, model, overlay) {
  const m = run.world
  const box = m?.bounds || [-200, -175, 200, 175],
    cx = (box[0] + box[2]) / 2,
    cy = (box[1] + box[3]) / 2
  const overview = !follow && zoom === 1 && !pan[0] && !pan[1]
  const scale =
    (follow
      ? Math.min(w / 56, h / 36)
      : Math.min(w / (box[2] - box[0]), h / (box[3] - box[1])) * 1.22) * zoom
  const showingEstimate = model && frame.valid
  const yaw = frame.q?.estimate?.yaw ?? 0
  const x0 = follow ? (showingEstimate ? frame.X + 10 * Math.cos(yaw) : frame.x) : cx,
    y0 = follow ? (showingEstimate ? frame.Y + 10 * Math.sin(yaw) : frame.y) : cy
  const X = (x) => w / 2 + (x - x0) * scale + pan[0],
    Y = (y) => h / 2 - (y - y0) * scale + pan[1]
  const path = (points, color, width, dash = [], fill = false) => {
    if (!points?.length) return
    ctx.beginPath()
    for (const [x, y] of points) ctx.lineTo(X(x), Y(y))
    ctx.lineJoin = 'round'
    ctx.lineCap = 'round'
    if (fill) {
      ctx.fillStyle = color
      ctx.fill()
      return
    }
    ctx.strokeStyle = color
    ctx.lineWidth = width
    ctx.setLineDash(dash)
    ctx.stroke()
    ctx.setLineDash([])
  }
  const dot = (x, y, r, c, stroke, sz = 1) => {
    ctx.beginPath()
    ctx.arc(X(x), Y(y), r, 0, 2 * Math.PI)
    ctx.fillStyle = c
    ctx.fill()
    if (stroke) {
      ctx.lineWidth = sz
      ctx.strokeStyle = stroke
      ctx.stroke()
    }
  }
  const label = (s, x, y, color, size = 11, align = 'center') => {
    ctx.font = '650 ' + size + 'px "Manrope", sans-serif'
    ctx.textAlign = align
    ctx.textBaseline = 'middle'
    ctx.fillStyle = color
    ctx.strokeStyle = '#111e2b'
    ctx.lineWidth = 3
    ctx.strokeText(s, x, y)
    ctx.fillText(s, x, y)
  }
  if (!overlay) {
    ctx.fillStyle = model ? '#0e1924' : '#14242c'
    ctx.fillRect(0, 0, w, h)
    const step = scale > 6 ? 5 : scale > 1.7 ? 10 : 25
    ctx.lineWidth = 0.6
    ctx.strokeStyle = '#3447537a'
    ctx.beginPath()
    for (let i = X(0) % (scale * step); i < w; i += scale * step) {
      ctx.moveTo(i, 0)
      ctx.lineTo(i, h)
    }
    for (let i = Y(0) % (scale * step); i < h; i += scale * step) {
      ctx.moveTo(0, i)
      ctx.lineTo(w, i)
    }
    ctx.stroke()
    if (!model && m) {
      // Elevation isolines use the same analytical surface as the road generator.
      const elevation = (x, y) => {
        let u = Math.max(0, Math.min(1, (y + 65) / 170))
        return (
          u * u * (3 - 2 * u) * (5.8 + 2.9 * Math.sin(0.026 * x)) + 0.85 * Math.sin(0.064 * y) * u
        )
      }
      const Z = (i, j) =>
        elevation(x0 + (i - w / 2 - pan[0]) / scale, y0 + (h / 2 + pan[1] - j) / scale)
      ctx.beginPath()
      const cell = 7
      for (let i = 0; i < w; i += cell)
        for (let j = 0; j < h; j += cell) {
          const pts = [
            [i, j],
            [i + cell, j],
            [i + cell, j + cell],
            [i, j + cell],
          ]
          const v = pts.map((p) => Z(...p))
          const interval = scale > 0.75 ? 0.32 : 0.55
          for (
            let level = interval * Math.ceil(Math.min(...v) / interval);
            level <= Math.max(...v) && level > 0;
            level += interval
          ) {
            const is = []
            v.forEach((a, k) => {
              const l = (k + 1) % 4,
                b = v[l]
              if (a > level !== b > level)
                is.push(pts[k].map((p, n) => p + ((pts[l][n] - p) * (level - a)) / (b - a)))
            })
            if (is.length > 1) {
              ctx.moveTo(...is[0])
              ctx.lineTo(...is[1])
            }
          }
        }
      ctx.lineWidth = 0.8
      ctx.strokeStyle = '#27514b98'
      ctx.stroke()
      if (m.theme === 'cedar') {
        ctx.beginPath()
        ctx.ellipse(X(-76), Y(41), 25 * scale, 30 * scale, 0, 0, 2 * Math.PI)
        ctx.fillStyle = '#1b4151'
        ctx.fill()
        ctx.lineWidth = 1
        ctx.strokeStyle = '#3e6272'
        ctx.stroke()
      }
      for (const p of m.props) {
        if (p.kind === 'pine') dot(p.x, p.y, Math.max(1, p.w * 0.55 * scale), '#204039a6')
        if (['barn', 'house'].includes(p.kind)) {
          ctx.fillStyle = p.kind === 'barn' ? '#49413e' : '#36434b'
          ctx.fillRect(X(p.x - p.w / 2), Y(p.y + p.d / 2), scale * p.w, scale * p.d)
        }
      }
    }
    const roads = m?.roads || []
    for (const [color, width] of [
      [model ? '#2a4154' : '#45535f', Math.max(4.5, 7.4 * scale) + 1.5],
      [model ? '#192633' : '#303f4c', Math.max(4, 7.4 * scale) - 0.75],
    ]) {
      for (const r of roads) path(r.points, color, width)
    }
    if (scale > 2)
      for (const r of roads) if (!r.oneWay) path(r.points, '#758292', 1, [scale * 2, scale * 2])
    if (!model && !follow && overview && m) {
      const spacing = []
      for (const [i, d] of m.destinations.entries()) {
        const [x, y] = d.point
        if (i === run.dest) continue
        dot(x, y, 3, '#7f939e', '#152530', 1.2)
        const px = X(x),
          py = Y(y) - 14
        if (
          px > 38 &&
          px < w - 38 &&
          py > 30 &&
          py < h - 25 &&
          !spacing.some(([a, b]) => Math.abs(a - px) < 72 && Math.abs(b - py) < 19)
        ) {
          label(d.name, px, py, '#a7bac4', w < 385 ? 9 : 10)
          spacing.push([px, py])
        }
      }
    }
    if (!model)
      path(
        run.frames.map((f) => [f.x, f.y]),
        '#74efdc52',
        4,
      )
    if (!model && run.frames[0]) dot(run.frames[0].x, run.frames[0].y, 4, '#1f3240', teal, 2)
    if (!model && m?.destinations[run.dest] && !run.check && run.group !== 'Vision') {
      const [x, y] = m.destinations[run.dest].point
      dot(x, y, 11, '#52e7c328')
      dot(x, y, 5, '#0d2832', teal, 2.4)
      if (!follow)
        label(m.destinations[run.dest].name, X(x), Y(y) - 17, '#b2fff0', w < 390 ? 10 : 11)
    }
    const metres = [100, 50, 25, 10, 5, 2, 1].find((n) => n * scale < Math.min(75, w * 0.25)) ?? 1
    ctx.fillStyle = '#abc2ce'
    ctx.fillRect(17, h - 17, metres * scale, 1)
    ctx.fillRect(17, h - 21, 1, 5)
    ctx.fillRect(17 + metres * scale, h - 21, 1, 5)
    label(metres + ' m', 17 + (metres * scale) / 2, h - 30, '#bcccd6', 10)
    return
  }
  const q = frame.q
  if (model && q) {
    path(q.path, '#4b978c', 3, [7, 5])
    for (const p of q.occupied || []) dot(p[0], p[1], Math.max(1.25, scale * 0.09), '#ffa85ad9')
    for (const p of q.landmarks || []) dot(p[0], p[1], 1.25, '#7fd5ffa3')
    for (const p of q.tracks || []) {
      if (Number.isFinite(p.vx) && Number.isFinite(p.vy)) {
        path(
          [
            [p.x, p.y],
            [p.x + 5 * p.vx, p.y + 5 * p.vy],
          ],
          '#c2a7ff',
          1.6,
          [4, 5],
        )
        for (let i = 1; i <= 5; i++) dot(p.x + i * p.vx, p.y + i * p.vy, 2.4, '#d7bbff')
      }
      dot(p.x, p.y, Math.max(6, (p.radius || 0) * scale), '#a990ff55', '#c0a1ff', 1)
      dot(p.x, p.y, 4, '#a990ff', '#090e24', 1.5)
      label(p.kind + ' #' + p.id, X(p.x), Y(p.y) - 14, '#d5caff')
    }
    for (const p of q.signs || []) {
      dot(p.x, p.y, 5, '#ffd077')
      label(p.kind, X(p.x), Y(p.y) - 14, '#ffd077')
    }
    path(q.plan, '#17283e', 6)
    path(q.plan, '#75b5ff', 3)
    if (q.decision) {
      const [ax, ay] = q.decision.aim
      dot(ax, ay, 6, '#75b5ff', '#ffffff', 2)
      label('Target', X(ax), Y(ay) - 16, '#bddeff', 10)
    }
  } else if (q) {
    path(q.path, '#85b4ff', 3, [6, 4])
    path(q.plan, '#a6d0ff', 3)
  }
  const past = run.frames.slice(0, frame.i + 1)
  if (!model)
    path(
      past.map((f) => [f.x, f.y]),
      teal,
      3,
    )
  if (frame.q?.raw_estimate && !model) {
    let segment = []
    for (const p of past) {
      const raw = p.q?.raw_estimate
      if (p.valid && raw) segment.push([raw.x, raw.y])
      else {
        path(segment, '#fc8ea5', 1.5, [3, 4])
        segment = []
      }
    }
    path(segment, '#fc8ea5', 1.5, [3, 4])
  }
  let valid = []
  for (const f of past) {
    if (f.valid) valid.push([f.X, f.Y])
    else {
      path(valid, gold, 1.8, [5, 5])
      valid = []
    }
  }
  path(valid, gold, 1.8, [5, 5])
  if (frame.valid) dot(frame.X, frame.Y, 4, gold, '#523622', 1)
  const prev = run.frames[Math.max(0, frame.i - 1)]
  if (model && !frame.valid) {
    label('Tracking lost', w / 2, h / 2, '#ff9373', 14)
    return
  }
  ctx.save()
  ctx.translate(X(showingEstimate ? frame.X : frame.x), Y(showingEstimate ? frame.Y : frame.y))
  ctx.rotate(
    -(showingEstimate ? yaw : (frame.yaw ?? Math.atan2(frame.y - prev.y, frame.x - prev.x))),
  )
  ctx.beginPath()
  ctx.arc(0, 0, 15, 0, Math.PI * 2)
  ctx.fillStyle = '#32edbd25'
  ctx.fill()
  ctx.beginPath()
  ctx.moveTo(10, 0)
  ctx.lineTo(-6, 7)
  ctx.lineTo(-3, 0)
  ctx.lineTo(-6, -7)
  ctx.closePath()
  ctx.lineWidth = 2.4
  ctx.strokeStyle = '#0f2430'
  ctx.fillStyle = teal
  ctx.stroke()
  ctx.fill()
  ctx.restore()
}

export function DriveMap({ run, f, local = false }) {
  const [follow, setFollow] = useState(local),
    [zoom, setZoom] = useState(1),
    [pan, setPan] = useState([0, 0])
  const [size, resize] = useState([0, 0])
  const base = useRef(null),
    overlay = useRef(null),
    drag = useRef(null)
  const model = local && !!f.q
  useLayoutEffect(() => {
    const el = base.current.parentNode
    const observer = new ResizeObserver(() => resize([el.clientWidth, el.clientHeight]))
    observer.observe(el)
    return () => observer.disconnect()
  }, [])
  const render = (canvas, top) => {
    const [w, h] = size
    if (!w || !h) return
    const d = Math.min(devicePixelRatio, 2)
    if (canvas.width !== Math.round(w * d) || canvas.height !== Math.round(h * d)) {
      canvas.width = Math.round(w * d)
      canvas.height = Math.round(h * d)
    }
    const ctx = canvas.getContext('2d')
    ctx.setTransform(d, 0, 0, d, 0, 0)
    ctx.clearRect(0, 0, w, h)
    draw(ctx, run, f, w, h, zoom, pan, follow, model, top)
  }
  const reset = () => {
    setZoom(1)
    setPan([0, 0])
  }
  useLayoutEffect(() => {
    render(base.current, false)
  }, [run, size, zoom, pan, follow, follow ? f.i : null])
  useLayoutEffect(() => {
    render(overlay.current, true)
  }, [run, size, zoom, pan, follow, f.i])
  const layers = model
    ? [
        ['Occupied', '#ffad65'],
        ['Plan', '#75b5ff'],
        ...(f.q?.landmarks ? [['Landmarks', '#7fd5ff']] : []),
      ]
    : [
        ['Actual', teal],
        ...(f.q?.raw_estimate
          ? [
              ['Raw SLAM', '#fc8ea5'],
              ['Corrected', gold],
            ]
          : [['Visual SLAM', gold]]),
        ...(f.q?.path?.length ? [['Route', '#85b4ff']] : []),
      ]
  return (
    <section className="map panel">
      <div className="panelbar">
        <strong>
          {local ? (
            model ? (
              <>
                <Layers3 />
                World model
              </>
            ) : (
              <>
                <ScanLine />
                Local path
              </>
            )
          ) : (
            <>
              <MapIcon />
              Route map
            </>
          )}
        </strong>
        <div className="legend">
          {layers.map(([name, c]) => (
            <span key={name}>
              <i style={{ background: c }} />
              {name}
            </span>
          ))}
        </div>
      </div>
      <div className="geography">
        <canvas ref={base} aria-hidden="true" />
        <canvas
          ref={overlay}
          aria-label={'Vehicle path on ' + (run.world?.name || 'local coordinates')}
          onPointerDown={(e) => {
            e.currentTarget.setPointerCapture(e.pointerId)
            drag.current = [e.clientX - pan[0], e.clientY - pan[1]]
          }}
          onPointerMove={(e) => {
            if (drag.current) setPan([e.clientX - drag.current[0], e.clientY - drag.current[1]])
          }}
          onLostPointerCapture={() => (drag.current = null)}
        />
        <div className="maptools">
          <button
            title="Zoom in"
            aria-label="Zoom in"
            onClick={() => setZoom((v) => Math.min(16, v * 1.7))}
          >
            <Plus />
          </button>
          <button
            title="Zoom out"
            aria-label="Zoom out"
            onClick={() => setZoom((v) => Math.max(0.4, v / 1.7))}
          >
            <Minus />
          </button>
          <button
            className={follow ? 'lit' : ''}
            title="Follow car"
            aria-label="Follow car"
            aria-pressed={follow}
            onClick={() => {
              setFollow(!follow)
              reset()
            }}
          >
            <LocateFixed />
          </button>
          <button
            title="Fit route"
            aria-label="Fit route"
            onClick={() => {
              reset()
              setFollow(false)
            }}
          >
            <Maximize />
          </button>
        </div>
        <small className="coords">
          {model ? 'Estimate ' : ''}X {fmt(model ? f.X : f.x, 1)} &nbsp; Y{' '}
          {fmt(model ? f.Y : f.y, 1)} m
        </small>
      </div>
    </section>
  )
}
