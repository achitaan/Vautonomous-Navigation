import * as T from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js'
import type { World, State, Pose, Vec, Mode } from './types'

const pi = Math.PI,
  sin = Math.sin,
  cos = Math.cos
const vec = (x: number, y: number, z: number) => new T.Vector3(x, z, -y)
function height(x: number, y: number) {
  const u = Math.min(1, Math.max(0, (y + 65) / 170))
  return u * u * (3 - 2 * u) * (5.8 + 2.9 * sin(0.026 * x)) + 0.85 * sin(0.064 * y) * u
}
const cube = new T.BoxGeometry(),
  wheel = new T.CylinderGeometry(1, 1, 1, 20),
  cone = new T.ConeGeometry(1, 1, 8),
  rock = new T.DodecahedronGeometry(1)
const materials = new Map<string, T.Material>()
function mat(color: string) {
  if (!materials.has(color))
    materials.set(
      color,
      new T.MeshStandardMaterial({ color, roughness: 0.84, flatShading: true, side: T.DoubleSide }),
    )
  return materials.get(color)!
}
function shape(
  parent: T.Object3D,
  geo: T.BufferGeometry,
  m: string | T.Material,
  x: number,
  y: number,
  z: number,
  w: number,
  h: number,
  d: number,
  yaw = 0,
) {
  const mesh = new T.Mesh(geo, typeof m === 'string' ? mat(m) : m)
  mesh.position.set(x, y, z)
  mesh.scale.set(w, h, d)
  mesh.rotation.y = yaw
  parent.add(mesh)
  return mesh
}
const box = (
  parent: T.Object3D,
  color: string | T.Material,
  x: number,
  y: number,
  z: number,
  w: number,
  h: number,
  d: number,
  yaw = 0,
) => shape(parent, cube, color, x, y, z, w, h, d, yaw)
const solid = (color: string) => new T.MeshBasicMaterial({ color })
const panel = solid('#ff3936'),
  head = solid('#fffde3')
function shadow(parent: T.Object3D, x: number, y: number, z: number, w: number, d: number) {
  const s = shape(parent, wheel, '#40513f', x, y, z, w, 0.012, d)
  return s
}
function car(color: string, ego = false) {
  const g = new T.Group(),
    black = '#182328',
    rim = '#aab4b3'
  // Polygon cross-sections of the sill, fenders, belt line and roof.
  const hull = (sections: number[][], m: string) => {
    const p: number[] = []
    for (const [x, y, w] of sections) p.push(x, y, -w, x, y, w)
    const faces: number[] = []
    for (let i = 2; i < sections.length * 2; i += 2) faces.push(i - 2, i - 1, i, i, i - 1, i + 1)
    const a = [],
      b = []
    for (let i = 4; i < sections.length * 2; i += 2) {
      a.push(0, i - 2, i)
      b.push(1, i + 1, i - 1)
    }
    const geo = new T.BufferGeometry()
    geo.setAttribute('position', new T.Float32BufferAttribute(p, 3))
    geo.setIndex([...faces, ...a, ...b])
    geo.computeVertexNormals()
    g.add(new T.Mesh(geo, mat(m)))
  }
  hull(
    [
      [-2.05, 0.24, 0.84],
      [-2.04, 0.87, 0.88],
      [-1.85, 1.02, 0.88],
      [1.32, 0.96, 0.9],
      [1.97, 0.81, 0.86],
      [2.05, 0.46, 0.84],
      [1.9, 0.24, 0.83],
    ],
    color,
  )
  hull(
    [
      [-1.82, 0.97, 0.84],
      [-1.13, 1.49, 0.7],
      [0.48, 1.5, 0.69],
      [1.32, 0.94, 0.86],
    ],
    '#243644',
  )
  box(g, color, -0.33, 1.505, 0, 1.66, 0.072, 1.42)
  box(g, black, -1.16, 1.5, 0, 0.23, 0.05, 1.51)
  box(g, black, -2.046, 0.785, 0, 0.04, 0.22, 1.74)
  box(g, panel, -2.074, 0.86, 0, 0.012, 0.038, 1.58)
  box(g, black, -2.05, 0.325, 0, 0.04, 0.17, 1.67)
  box(g, black, 2.046, 0.5, 0, 0.03, 0.21, 1.55)
  for (const side of [-1, 1]) {
    box(g, panel, -2.078, 0.79, 0.68 * side, 0.025, 0.09, 0.3)
    box(g, head, 1.992, 0.72, 0.56 * side, 0.07, 0.092, 0.46)
    box(g, black, 0, 0.285, 0.883 * side, 3.84, 0.13, 0.07)
    box(g, color, 0.67, 1.084, side * 0.961, 0.24, 0.116, 0.22)
    box(g, black, -0.32, 1.225, 0.781 * side, 0.086, 0.54, 0.07).rotation.x = -side * 0.27
    for (const x of [-1.2, 1.2]) {
      shape(g, wheel, '#131819', x, 0.343, 0.83 * side, 0.345, 0.23, 0.345).rotation.x = pi / 2
      shape(g, wheel, rim, x, 0.343, 0.951 * side, 0.218, 0.019, 0.218).rotation.x = pi / 2
      shape(g, wheel, '#283236', x, 0.343, 0.963 * side, 0.146, 0.02, 0.146).rotation.x = pi / 2
    }
  }
  if (ego) {
    const canvas = document.createElement('canvas')
    canvas.width = 256
    canvas.height = 70
    const ctx = canvas.getContext('2d')!
    ctx.fillStyle = '#122226'
    ctx.fillRect(0, 0, 256, 70)
    ctx.fillStyle = '#f0fff6'
    ctx.font = 'bold 47px monospace'
    ctx.fillText('VA • 01', 24, 52)
    const plate = new T.Mesh(
      new T.PlaneGeometry(0.59, 0.16),
      new T.MeshBasicMaterial({ map: new T.CanvasTexture(canvas) }),
    )
    plate.position.set(-2.064, 0.563, 0)
    plate.rotation.y = -pi / 2
    g.add(plate)
    box(g, '#c5d8d5', -2.085, 0.75, 0, 0.03, 0.055, 0.085)
    for (const side of [-1, 1]) box(g, black, -0.36, 1.56, side * 0.65, 1.33, 0.05, 0.052)
  }
  const shade = new T.Mesh(
    new T.CircleGeometry(1, 28),
    new T.MeshBasicMaterial({ color: '#07111b', transparent: true, opacity: 0.42, depthWrite: false }),
  )
  shade.rotation.x = -pi / 2
  shade.scale.set(2.39, 1.09, 1)
  shade.position.y = 0.053
  g.add(shade)
  return g
}
function texture(base: string, n: number, amount: number) {
  const c = document.createElement('canvas')
  c.width = c.height = n
  const ctx = c.getContext('2d')!
  ctx.fillStyle = base
  ctx.fillRect(0, 0, n, n)
  const data = ctx.getImageData(0, 0, n, n)
  let seed = 71
  for (let i = 0; i < data.data.length; i += 4) {
    seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0
    const v = (seed / 4294967296 - 0.5) * amount
    for (let j = 0; j < 3; j++) data.data[i + j] += v
  }
  ctx.putImageData(data, 0, 0)
  const tex = new T.CanvasTexture(c)
  tex.wrapS = tex.wrapT = T.RepeatWrapping
  tex.colorSpace = T.SRGBColorSpace
  tex.anisotropy = 4
  return tex
}
function batch(root: T.Group) {
  // One instanced draw per material/geometry pair, including the pine forest.
  const groups = new Map<string, T.Mesh[]>()
  root.updateMatrixWorld(true)
  root.traverse((o) => {
    if (o instanceof T.Mesh && !(o instanceof T.InstancedMesh)) {
      const k = o.geometry.uuid + o.material.uuid
      if (!groups.has(k)) groups.set(k, [])
      groups.get(k)!.push(o)
    }
  })
  for (const list of groups.values()) {
    if (list.length < 3) continue
    const m = new T.InstancedMesh(list[0].geometry, list[0].material, list.length)
    list.forEach((o, i) => {
      m.setMatrixAt(i, o.matrixWorld)
      o.removeFromParent()
    })
    m.computeBoundingSphere()
    root.add(m)
  }
}
function land(root: T.Group, world: World) {
  let seed = 13
  const rand = () => (seed = Math.imul(seed, 16807) >>> 0) / 4294967296
  const grass = texture('#91aa55', 192, 30)
  grass.repeat.set(38, 38)
  const [x0, y0, x1, y1] = world.bounds
  const radiusMax = Math.max(...world.nodes.map(([x, y]) => Math.hypot(x, y))) + 18
  const terrain = new T.PlaneGeometry(
    x1 - x0 + 310,
    y1 - y0 + 310,
    Math.ceil((x1 - x0 + 310) / 3),
    Math.ceil((y1 - y0 + 310) / 3),
  )
  terrain.rotateX(-pi / 2)
  terrain.translate((x0 + x1) / 2, 0, -(y0 + y1) / 2)
  const attr = terrain.getAttribute('position')
  for (let i = 0; i < attr.count; i++) {
    const x = attr.getX(i),
      y = -attr.getZ(i)
    const edge = Math.max(0, Math.hypot(x, y) - radiusMax)
    attr.setY(i, height(x, y) - 0.08 + edge * (0.11 + 0.1 * sin(x * 0.073) + 0.08 * sin(y * 0.05)))
  }
  terrain.computeVertexNormals()
  root.add(new T.Mesh(terrain, new T.MeshStandardMaterial({ map: grass, flatShading: true })))
  for (let i = 0; i < 62; i++) {
    const angle = i * 2.4,
      r = radiusMax + 90 + rand() * 130,
      x = cos(angle) * r,
      z = sin(angle) * r,
      h = 32 + rand() * 87,
      radius = 54 + rand() * 77
    const m = shape(
      root,
      cone,
      i % 3 ? '#6b897c' : '#789285',
      x,
      h * 0.5 - 7,
      z,
      radius,
      h,
      radius * 0.82,
      i,
    )
    if (h > 80)
      shape(root, cone, '#e5eee6', x, h * 0.9 - 6.8, z, radius * 0.203, h * 0.2, radius * 0.166, i)
    m.rotation.y = i
  }
  for (let i = 0; i < 38; i++) {
    const x = (rand() - 0.5) * 560,
      z = (rand() - 0.5) * 560
    for (let a = 0; a < 5; a++)
      shape(root, rock, '#f5fbf9', x + a * 9, 66 + rand() * 1.2, z, 11 + rand() * 5, 1.6 + rand() * 2, 8)
  }
  if (world.theme === 'cedar') {
    // Lake and timber pier.
    shape(root, wheel, '#77b9bd', -76, 2.2, -39, 25, 0.3, 24)
    for (let i = 0; i < 28; i++) box(root, '#906e4e', -72, 2.6, -14 - i * 0.44, 3, 0.1, 0.417)
  }
  // Graded terrain around the embankment.
  const asphalt = texture('#505457', 256, 23)
  const roadMat = new T.MeshStandardMaterial({ map: asphalt, side: T.DoubleSide, roughness: 1 })
  const geometry = []
  for (const r of world.roads) {
    const p = r.points
    const pos: number[] = [],
      uv: number[] = [],
      idx: number[] = []
    let len = 0
    for (let j = 0; j < p.length; j++) {
      const a = p[Math.max(0, j - 1)],
        b = p[Math.min(j + 1, p.length - 1)]
      const t = Math.atan2(b[1] - a[1], b[0] - a[0]),
        [x, y, z] = p[j]
      for (const dir of [-1, 1]) {
        const xx = x + dir * sin(t) * 3.75,
          yy = y - dir * cos(t) * 3.75
        pos.push(xx, height(xx, yy) + 0.015, -yy)
        uv.push(dir, len / 4)
      }
      if (j + 1 < p.length) {
        let q = 2 * j
        idx.push(q, q + 1, q + 2, q + 2, q + 1, q + 3)
        const next = p[j + 1],
          dx = next[0] - x,
          dy = next[1] - y,
          da = Math.atan2(dy, dx),
          l = Math.hypot(dx, dy)
        len += l
        if (len < 4 || j > p.length - 3) continue
        for (const offset of [0, 3.34, -3.34]) {
          if (!offset && (r.oneWay || j % 2)) continue
          const xx = x + dx * 0.5 + sin(da) * offset,
            yy = y + dy * 0.5 - cos(da) * offset
          const line = box(
            root,
            offset ? '#f1efe2' : '#f6c04a',
            xx,
            height(xx, yy) + 0.047,
            -yy,
            l + 0.025,
            0.014,
            offset ? 0.104 : 0.15,
          )
          line.rotation.order = 'YXZ'
          line.rotation.y = da
          line.rotation.z = Math.atan2(
            height(xx + dx / 2, yy + dy / 2) - height(xx - dx / 2, yy - dy / 2),
            l,
          )
        }
      }
    }
    const g = new T.BufferGeometry()
    g.setAttribute('position', new T.Float32BufferAttribute(pos, 3))
    g.setAttribute('uv', new T.Float32BufferAttribute(uv, 2))
    g.setIndex(idx)
    g.computeVertexNormals()
    geometry.push(g)
  }
  root.add(new T.Mesh(mergeGeometries(geometry), roadMat))
  for (const [x, y, z] of world.nodes) shape(root, wheel, '#545858', x, z, -y, 4.62, 0.07, 4.62)
  const lamps: { bulbs: T.Mesh[]; yaw: number }[] = []
  for (const [i, p] of world.props.entries()) {
    const { x, z, w, d, h, yaw } = p,
      y = -p.y
    if (p.kind === 'pine') {
      const autumn = i % 6 === 0
      shape(root, wheel, '#705239', x, z + h * 0.2, y, 0.07 * w, h * 0.42, 0.07 * w)
      const tint = autumn
        ? ['#b76829', '#d88e36', '#e6ad44']
        : i % 3
          ? ['#244d3c', '#345e44', '#437250']
          : ['#43603a', '#4d743c', '#628d49']
      for (let j = 0; j < 3; j++)
        shape(
          root,
          autumn ? rock : cone,
          tint[j],
          x,
          z + h * (0.4 + j * 0.19),
          y,
          w * (0.54 - j * 0.11),
          h * (autumn ? 0.23 : 0.54 - j * 0.038),
          w * (0.54 - j * 0.11),
          yaw + 0.31 * j,
        )
      shadow(root, x, z + 0.018, y, w * 0.65, w * 0.49)
    } else if (p.kind === 'rock') {
      shape(root, rock, '#868078', x, z + 0.25 * h, y, w * 0.5, h * 0.8, d * 0.5, yaw)
    } else if (p.kind === 'house' || p.kind === 'barn') {
      const barn = p.kind === 'barn',
        c = barn ? '#a94432' : i % 2 ? '#e3cdac' : '#fff2d9'
      box(root, c, x, z + h * 0.39, y, w, h * 0.8, d)
      for (const s of [-1, 1]) {
        box(
          root,
          '#364449',
          x,
          z + h * 0.9,
          y + s * d * 0.266,
          w + 0.9,
          0.24,
          Math.hypot(d * 0.54, h * 0.23),
        ).rotation.x = s * Math.atan2(h * 0.23, d * 0.54)
        for (let j = 0; j < Math.floor(w / 2.55); j++) {
          const xx = x - w * 0.5 + 1.6 + j * 2.55
          box(root, '#fff1d6', xx, z + 2.1, y + s * (d / 2 + 0.05), 1.66, 1.9, 0.13)
          box(root, '#365059', xx, z + 2.1, y + s * (d / 2 + 0.13), 1.43, 1.68, 0.11)
          box(root, '#f7e9d3', xx, z + 2.1, y + s * (d / 2 + 0.2), 0.08, 1.69, 0.09)
        }
        box(root, '#3c3a31', x + s * (w / 2 + 0.02), z + h * 0.31, y, 0.11, h * 0.62, d * 0.36)
        for (let j = 0; j < 9; j++)
          box(root, c, x, z + h * (0.8 + 0.012 * j), y, w - 0.01, h * 0.027, d * (1 - j / 10))
      }
      box(root, '#884635', x + w * 0.31, z + h * 0.94, y + 1.1, 0.73, h * 0.45, 0.8)
      if (barn) {
        shape(root, wheel, '#ccc4ac', x + w * 0.62, z + h * 0.58, y, 2.1, h * 1.18, 2.1)
        shape(root, cone, '#586968', x + w * 0.62, z + h * 1.27, y, 2.3, 1.7, 2.3)
      }
    } else if (p.kind === 'fence') {
      box(root, '#ac825a', x - w / 2, z + h * 0.52, y, 0.19, h, 0.19)
      for (const k of [0.35, 0.78]) box(root, '#b79365', x, z + h * k, y, w, 0.15, 0.09)
    } else if (p.kind === 'post') {
      box(root, '#f4f2db', x, z + h / 2, y, w, h, d, yaw)
      box(root, '#252b2b', x, z + h * 0.8, y, w + 0.02, 0.2, d + 0.02, yaw)
    } else if (p.kind === 'barrier') {
      box(root, '#fb913d', x, z + h / 2, y, w, h, d, yaw)
      box(root, '#f8f0dc', x, z + h * 0.57, y, w + 0.02, h * 0.21, d + 0.02, yaw)
    } else {
      const pole = p.kind === 'signal' ? 2.7 : 1.53
      box(root, '#565d5a', x, z + pole * 0.5, y, 0.09, pole, 0.09)
      if (p.kind === 'signal') {
        box(root, '#1c2529', x, z + 3.3, y, 0.31, 1.28, 0.52, yaw)
        lamps.push({
          yaw,
          bulbs: [-1, 0, 1].map((j) =>
            shape(
              root,
              wheel,
              solid('#203030'),
              x - 0.18 * cos(yaw),
              z + 3.3 - j * 0.38,
              y + 0.18 * sin(yaw),
              0.165,
              0.07,
              0.165,
            )
              .rotateY(yaw)
              .rotateZ(pi / 2),
          ),
        })
      } else {
        const paint = document.createElement('canvas')
        paint.width = 128
        paint.height = 144
        const ctx = paint.getContext('2d')!
        ctx.fillStyle = 'white'
        ctx.fillRect(0, 0, 128, 144)
        ctx.textAlign = 'center'
        ctx.fillStyle = '#111'
        if (p.kind.startsWith('speed')) {
          ctx.font = 'bold 20px Arial'
          ctx.fillText('MAXIMUM', 64, 32)
          ctx.font = 'bold 85px Arial'
          ctx.fillText(p.kind.slice(-2), 64, 114)
        } else {
          ctx.fillStyle = '#bc3128'
          ctx.fillRect(2, 2, 124, 140)
          ctx.fillStyle = 'white'
          ctx.font = 'bold 38px Arial'
          ctx.fillText(p.kind.toUpperCase(), 64, 85)
        }
        const tex = new T.CanvasTexture(paint)
        tex.colorSpace = T.SRGBColorSpace
        const sign = new T.Mesh(
          new T.PlaneGeometry(1, 1.16),
          new T.MeshBasicMaterial({ map: tex, side: T.DoubleSide }),
        )
        sign.position.set(x, z + 2.1, y)
        sign.rotation.y = yaw - pi / 2
        root.add(sign)
      }
    }
  }
  if (world.theme === 'cedar') {
    // Orchard grass, wildflowers, and field furrows.
    for (let i = 0; i < 480; i++) {
      const x = rand() * 110 - 115,
        y = (rand() * 9 + 4.6) * (i % 2 ? 1 : -1) - 80
      box(
        root,
        i % 19 ? '#788a39' : '#ebbd43',
        x,
        height(x, y) + 0.06,
        -y,
        0.075,
        rand() * 0.37,
        0.05,
        i,
      )
    }
    for (let i = 0; i < 26; i++) box(root, '#baa153', -72 + i * 1.4, 0.01, 119, 0.95, 0.15, 29)
  }
  batch(root)
  return lamps
}

export function createScene(el: HTMLDivElement, world: World) {
  const renderer = new T.WebGLRenderer({
    antialias: true,
    alpha: false,
    powerPreference: 'high-performance',
    preserveDrawingBuffer: true,
  })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.25))
  el.appendChild(renderer.domElement)
  const scene = new T.Scene(),
    camera = new T.PerspectiveCamera(54, 1, 0.05, 960)
  const controls = new OrbitControls(camera, renderer.domElement)
  controls.enablePan = false
  controls.maxPolarAngle = pi * 0.489
  controls.minDistance = 4
  controls.maxDistance = Math.max(world.bounds[2] - world.bounds[0], world.bounds[3] - world.bounds[1])
  const base = new T.Group(),
    objects = new T.Group(),
    model = new T.Group()
  scene.add(base, objects, model)
  const sky = new T.Color('#b5d8ec'),
    night = new T.Color('#101e23')
  const fog = new T.FogExp2('#d9e7e6', 0.0042)
  const key = new T.DirectionalLight(0xffefd8, 2.15)
  key.position.set(-70, 85, 35)
  scene.add(new T.HemisphereLight(0xe6f4ff, 0xffecdb, 1.95), key)
  const lamps = land(base, world)
  const ego = car('#f3f7f7', true)
  scene.add(ego)
  const fleet = new Map<number, T.Group>()
  const road = new T.Group()
  model.add(road)
  const grid = new T.GridHelper(
    controls.maxDistance,
    Math.ceil(controls.maxDistance / 2),
    0x34535a,
    0x1b383d,
  )
  model.add(grid)
  for (const r of world.roads) {
    const p = r.points.map((v) => vec(v[0], v[1], 0.02))
    road.add(
      new T.Line(new T.BufferGeometry().setFromPoints(p), new T.LineBasicMaterial({ color: '#51676d' })),
    )
  }
  function cloud(color: string, r: number) {
    const obj = new T.Points(new T.BufferGeometry(), new T.PointsMaterial({ color, size: r }))
    obj.frustumCulled = false
    model.add(obj)
    return (v: Vec[]) => {
      obj.geometry.dispose()
      obj.geometry = new T.BufferGeometry().setFromPoints(v.map((a) => vec(...a)))
    }
  }
  const updatePoints = cloud('#61ede1', 0.16),
    updateOccupied = cloud('#ffab62', 0.32)
  const tracks = new T.Group()
  model.add(tracks)
  const routeMat = new T.MeshBasicMaterial({
    color: '#31eaca',
    transparent: true,
    opacity: 0.8,
    side: T.DoubleSide,
    depthWrite: false,
  })
  const line = new T.Mesh(new T.BufferGeometry(), routeMat)
  scene.add(line)
  const marker = new T.Group()
  scene.add(marker)
  const ring = new T.Mesh(new T.TorusGeometry(1.52, 0.088, 6, 32), solid('#00e8b7'))
  ring.rotation.x = pi / 2
  marker.add(ring)
  shape(
    marker,
    wheel,
    new T.MeshBasicMaterial({ color: '#24ecc4', transparent: true, opacity: 0.27, depthWrite: false }),
    0,
    2,
    0,
    0.14,
    4,
    0.14,
  )
  shape(marker, cone, solid('#10ecbc'), 0, 4.05, 0, 0.42, 0.8, 0.42).rotation.z = pi
  let state: State | undefined,
    last: State | undefined,
    mode: Mode = 'Chase',
    updated = 0,
    dirty = true,
    raf = 0
  function resize() {
    const w = el.clientWidth,
      h = el.clientHeight
    if (!w || !h) return
    renderer.setSize(w, h)
    camera.aspect = w / h
    camera.updateProjectionMatrix()
    dirty = true
  }
  const watcher = new ResizeObserver(resize)
  watcher.observe(el)
  resize()
  controls.addEventListener('change', () => {
    dirty = true
  })
  function setMode(value: Mode) {
    mode = value
    dirty = true
    const vision = mode === 'Model'
    controls.enabled = mode === 'Orbit' || vision
    base.visible = objects.visible = !vision
    model.visible = vision
    ego.visible = mode !== 'Cockpit'
    scene.background = vision ? night : sky
    scene.fog = vision ? null : fog
    if (state && controls.enabled) {
      const p = vision ? state.estimate : state.ego
      controls.target.copy(vec(p.x, p.y, p.z))
      camera.position.copy(controls.target).add(vec(-10, -12, vision ? 23 : 5))
      controls.update()
    }
  }
  function put(obj: T.Object3D, p: Pose, offset = 0) {
    obj.position.copy(vec(p.x + cos(p.yaw) * offset, p.y + sin(p.yaw) * offset, p.z + 0.05))
    obj.rotation.order = 'YXZ'
    obj.rotation.y = p.yaw
    obj.rotation.z = p.pitch || 0
  }
  function update(s: State) {
    last = state
    state = s
    updated = performance.now()
    dirty = true
    if (last && Math.hypot(s.ego.x - last.ego.x, s.ego.y - last.ego.y) > 6) last = s
    for (const a of s.actors) {
      if (!fleet.has(a.id)) {
        const m = a.kind === 'car' ? car(a.id % 2 ? '#2360d6' : '#ef872a') : new T.Group()
        if (a.kind === 'person') {
          box(m, '#cc32ab', 0, 1, 0, 0.35, 0.75, 0.55)
          shape(m, rock, '#976747', 0, 1.58, 0, 0.22, 0.25, 0.22)
          for (let k of [-0.15, 0.15]) box(m, '#232737', 0, 0.35, k, 0.14, 0.7, 0.14)
        }
        fleet.set(a.id, m)
        objects.add(m)
      }
      put(fleet.get(a.id)!, a)
    }
    for (const { bulbs, yaw } of lamps) {
      const t = (s.time + (Math.abs(sin(yaw)) > 0.7 ? 12 : 0)) % 24
      bulbs.forEach((b, i) =>
        (b.material as T.MeshBasicMaterial).color.set(
          (t < 10 ? 2 : t < 12 ? 1 : 0) === i ? ['#ff382f', '#ffd13a', '#28f876'][i] : '#273032',
        ),
      )
    }
    marker.position.copy(vec(...world.destinations[s.goal].point))
    marker.position.y += 0.18
    const route = s.plan.length ? s.plan : s.path
    const coords: T.Vector3[] = []
    for (let i = 0; i + 1 < route.length; i++) {
      const [x, y] = route[i],
        [xx, yy] = route[i + 1],
        a = Math.atan2(yy - y, xx - x)
      const v = (X: number, Y: number, sgn: number) =>
        vec(X + sgn * 0.115 * sin(a), Y - sgn * 0.115 * cos(a), height(X, Y) + 0.113)
      coords.push(v(x, y, 1), v(x, y, -1), v(xx, yy, 1), v(xx, yy, 1), v(x, y, -1), v(xx, yy, -1))
    }
    line.geometry.dispose()
    line.geometry = new T.BufferGeometry().setFromPoints(coords)
    updatePoints(s.landmarks || [])
    updateOccupied(s.occupied)
    tracks.traverse((t) => {
      if (t instanceof T.Line) t.geometry.dispose()
    })
    tracks.clear()
    for (const t of s.tracks) {
      const g = new T.Group()
      g.position.copy(vec(t.x, t.y, s.estimate.z))
      tracks.add(g)
      const wire = new T.LineSegments(new T.EdgesGeometry(cube), trackMaterial)
      wire.position.y = 0.85
      wire.scale.set(t.kind === 'person' ? 0.6 : 4, 1.7, t.kind === 'person' ? 0.6 : 1.8)
      wire.rotation.y = Math.atan2(t.vy, t.vx)
      g.add(wire)
      g.add(
        new T.Line(
          new T.BufferGeometry().setFromPoints([vec(0, 0, 0.1), vec(5 * t.vx, 5 * t.vy, 0.1)]),
          trackMaterial,
        ),
      )
    }
  }
  const trackMaterial = new T.LineBasicMaterial({ color: '#feac56' })
  const place = (p: Pose, forward: number, up: number) =>
    vec(p.x + cos(p.yaw) * forward, p.y + sin(p.yaw) * forward, p.z + up + forward * (p.pitch || 0))
  function animate() {
    raf = requestAnimationFrame(animate)
    if (!state) return
    const t = Math.min(1, (performance.now() - updated) / 100)
    if (!dirty && t >= 1) return
    dirty = t < 1
    const current = mode === 'Model' ? state.estimate : state.ego
    const prev = (mode === 'Model' ? last?.estimate : last?.ego) ?? current
    const p = {
      ...current,
      x: T.MathUtils.lerp(prev.x, current.x, t),
      y: T.MathUtils.lerp(prev.y, current.y, t),
      z: T.MathUtils.lerp(prev.z, current.z, t),
      yaw: prev.yaw + t * Math.atan2(sin(current.yaw - prev.yaw), cos(current.yaw - prev.yaw)),
    }
    put(ego, p, 1.2)
    if (mode === 'Chase') {
      camera.position.copy(place(p, -7.35, 3.66))
      camera.position.add(vec(-sin(p.yaw) * 0.73, cos(p.yaw) * 0.73, 0))
      camera.lookAt(place(p, 9.2, 1.15))
    }
    if (mode === 'Cockpit') {
      camera.position.copy(place(p, 1.8, 1.37))
      camera.lookAt(place(p, 28, 0.2))
    }
    if (mode === 'Aerial') {
      camera.position.copy(place(p, -0.3, 65))
      camera.lookAt(place(p, 5, 0))
    }
    if (controls.enabled) {
      const next = place(p, 0, 0.6)
      camera.position.add(next.clone().sub(controls.target))
      controls.target.copy(next)
      controls.update()
    }
    renderer.render(scene, camera)
  }
  setMode('Chase')
  animate()
  return {
    update,
    setMode,
    destroy() {
      cancelAnimationFrame(raf)
      watcher.disconnect()
      controls.dispose()
      renderer.dispose()
      renderer.domElement.remove()
    },
  }
}
