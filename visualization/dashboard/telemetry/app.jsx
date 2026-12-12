import React, { useEffect, useState, useRef } from 'react'
import { createRoot } from 'react-dom/client'
import { Radio, PlaySquare, LibraryBig, ChartColumn, Download, Upload, X } from 'lucide-react'
import { runs, recorded, importText, exportRun, fromSnapshots, last } from './data'
import { Library, Reports } from './reports'
import { Replay } from './replay'
import './style.css'

const lab = location.pathname === '/lab' && location.protocol === 'http:'
const tabs = [
  ...(lab ? [[Radio, 'Test drive']] : []),
  [PlaySquare, 'Replay'],
  [LibraryBig, 'Run library'],
  [ChartColumn, 'Results'],
]
function App() {
  const [page, go] = useState(tabs[0][1]),
    [history, save] = useState([]),
    [run, select] = useState(recorded)
  const [other, overlay] = useState(null),
    [comparing, choose] = useState(false),
    [startFrame, start] = useState()
  const [live, update] = useState(),
    [issue, warn] = useState(''),
    [message, error] = useState('')
  const ws = useRef(null),
    input = useRef(null)
  const all = [...history, ...runs],
    shown = page === 'Test drive' ? live : run
  function send(cmd) {
    if (ws.current?.readyState === 1) ws.current.send(cmd)
  }
  function navigate(dest, compare = false) {
    if (page === 'Test drive' && dest !== page && live && !last(live.detail).paused) send('pause')
    choose(compare)
    go(dest)
    window.scrollTo(0, 0)
  }
  function open(r, at, second) {
    if (comparing) {
      overlay(r)
    } else {
      select(r)
      overlay(second || null)
    }
    start(at)
    navigate('Replay')
  }
  useEffect(() => {
    if (!lab) return
    let frames = [],
      world
    async function connect() {
      world = await (await fetch('/world.json')).json()
      const socket = (ws.current = new WebSocket('ws://' + location.host + '/stream?history'))
      socket.onclose = () => warn('Disconnected from Gazebo. Reload after restarting the test console.')
      socket.onmessage = ({ data }) => {
        let s = JSON.parse(data)
        if (s.history) {
          frames = s.history
          s = frames.pop()
        }
        if (s.error) return warn(s.error)
        if (!s.frame) return
        if (s.frame < last(frames)?.frame || s.frame === 1) frames = []
        if (s.frame === last(frames)?.frame) frames.pop()
        frames.push(s)
        // Keep the latest six minutes available in memory. The full session remains on disk.
        if (frames.length > 3600) frames.shift()
        update(fromSnapshots(frames.slice(), s.policy + ' driver', world, true))
      }
    }
    connect().catch(() => warn('Could not load the simulator map.'))
    return () => ws.current?.close()
  }, [])
  async function load(files) {
    try {
      const list = Array.from(files),
        map = list.find((f) => f.name.endsWith('.world'))
      const logs = list.filter((f) => f !== map)
      if (logs.length !== 1) throw Error('Select one .jsonl drive with its optional .world file.')
      const log = logs[0],
        loaded = importText(await log.text(), log.name, map ? JSON.parse(await map.text()) : null)
      save((h) => [loaded, ...h])
      error('')
      choose(false)
      select(loaded)
      start(0)
      overlay(null)
      navigate('Replay')
    } catch (e) {
      error('Import failed. ' + e.message)
    }
  }
  return (
    <>
      <header>
        <div className="wrap">
          <div className="brand">
            <svg viewBox="0 0 40 36">
              <path
                fill="#55e5c4"
                d="M0 4H10L21 24L16 33Z M16 4H25L31 4L20 23L15.5 15L18 11Z M32 4H40L23 33H17Z"
              />
            </svg>
            Vautonomous
          </div>
          <nav>
            {tabs.map(([Icon, t]) => (
              <button key={t} className={page === t ? 'active' : ''} onClick={() => navigate(t)}>
                <Icon />
                {t}
                {t === 'Run library' && <span>{all.length}</span>}
              </button>
            ))}
          </nav>
          <div className="actions">
            <input
              ref={input}
              type="file"
              hidden
              multiple
              accept=".jsonl,.world"
              onChange={(e) => {
                if (e.target.files.length) load(e.target.files)
                e.target.value = ''
              }}
            />
            <button
              className="btn"
              title="Open a drive .jsonl and optionally its .world file"
              onClick={() => input.current.click()}
              aria-label="Import log"
            >
              <Upload />
              <span>Import log</span>
            </button>
            {shown && ['Test drive', 'Replay'].includes(page) && (
              <button className="btn primary" aria-label="Export CSV" onClick={() => exportRun(shown)}>
                <Download />
                <span>Export CSV</span>
              </button>
            )}
          </div>
        </div>
      </header>
      <main className="wrap">
        {message && (
          <div className="alert" role="alert">
            {message}
            <button aria-label="Dismiss" onClick={() => error('')}>
              <X />
            </button>
          </div>
        )}
        {page === 'Test drive' &&
          (issue ? (
            <div className="alert">{issue}</div>
          ) : live ? (
            <Replay
              key="online"
              run={live}
              send={send}
              capture={() => {
                send('pause')
                const saved = fromSnapshots(
                  live.detail,
                  'Drive · ' + live.time.toFixed(1) + ' s',
                  live.world,
                )
                save((h) => [saved, ...h])
                open(saved, 0)
              }}
            />
          ) : (
            <p>Waiting for the first Gazebo stereo pair…</p>
          ))}
        {page === 'Replay' && (
          <Replay
            key={run.id}
            {...{ run, other, startFrame }}
            showList={() => navigate('Run library')}
            compare={() => navigate('Run library', true)}
            closeCompare={() => overlay(null)}
          />
        )}
        {page === 'Run library' && (
          <Library {...{ all, opened: run, open, comparing }} cancel={() => navigate('Replay')} />
        )}
        {page === 'Results' && (
          <Reports
            open={open}
            pair={(a, b) =>
              open(
                a,
                a.group === 'Vision'
                  ? Math.max(
                      0,
                      b.frames.findIndex((f) => f.tracks > 1),
                    )
                  : Math.min(245, a.frames.length - 1),
                b,
              )
            }
          />
        )}
      </main>
    </>
  )
}
createRoot(document.getElementById('root')).render(<App />)
