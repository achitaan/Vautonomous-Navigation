export type Vec = [number, number, number]
export type Pose = { x: number; y: number; z: number; yaw: number; speed: number; pitch: number }
export type Prop = {
  x: number
  y: number
  z: number
  yaw: number
  w: number
  h: number
  d: number
  kind: string
}
export type World = {
  name: string
  theme: string
  spawn: [number, number, number, number]
  bounds: [number, number, number, number]
  roads: { points: Vec[]; oneWay: boolean }[]
  nodes: Vec[]
  destinations: { name: string; point: Vec }[]
  props: Prop[]
}
export type Mode = 'Chase' | 'Cockpit' | 'Orbit' | 'Aerial' | 'Model'
export type State = {
  frame: number
  time: number
  ego: Pose
  estimate: Pose
  tracking: boolean
  confidence: number
  visible: number
  mode: string
  reason: string
  veto: boolean
  target: number
  steering: number
  accel: number
  probability: number
  policy: string
  source: string
  goal: number
  manual: boolean
  paused: boolean
  emergency: boolean
  collision: boolean
  latency: number
  actors: (Pose & { id: number; kind: string })[]
  tracks: { id: number; x: number; y: number; kind: string; vx: number; vy: number }[]
  signs: { kind: string; x: number; y: number }[]
  occupied: Vec[]
  landmarks?: Vec[]
  features: number
  path: Vec[]
  plan: Vec[]
}
