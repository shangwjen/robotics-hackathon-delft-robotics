import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { COLORS } from './plan'

/** Shared renderer, camera, lights and orbit controls for every 3D slide. Z is up, like the robot base. */
export function createStage(el: HTMLElement, opts: { target?: [number, number, number]; eye?: [number, number, number]; fov?: number } = {}) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false })
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
  renderer.setClearColor(COLORS.bg)
  el.appendChild(renderer.domElement)
  renderer.domElement.style.display = 'block'
  renderer.domElement.style.borderRadius = '8px'

  const scene = new THREE.Scene()
  const camera = new THREE.PerspectiveCamera(opts.fov ?? 40, 1, 0.01, 50)
  camera.up.set(0, 0, 1)
  camera.position.set(...(opts.eye ?? [1.2, -1.2, 1.0]))
  const controls = new OrbitControls(camera, renderer.domElement)
  controls.target.set(...(opts.target ?? [0, 0, 0]))
  controls.enableDamping = true
  controls.update()

  scene.add(new THREE.HemisphereLight(0xdfeef0, 0x1a2228, 1.6))
  const sun = new THREE.DirectionalLight(0xffffff, 1.8)
  sun.position.set(1.5, -1, 3)
  scene.add(sun)

  const resize = () => {
    const w = el.clientWidth || 400
    const h = el.clientHeight || 300
    renderer.setSize(w, h, false)
    renderer.domElement.style.width = w + 'px'
    renderer.domElement.style.height = h + 'px'
    camera.aspect = w / h
    camera.updateProjectionMatrix()
  }
  const ro = new ResizeObserver(resize)
  ro.observe(el)
  resize()

  const tickers: ((t: number, dt: number) => void)[] = []
  const clock = new THREE.Clock()
  let raf = 0
  const loop = () => {
    raf = requestAnimationFrame(loop)
    const dt = Math.min(clock.getDelta(), 0.05)
    const t = clock.elapsedTime
    for (const f of tickers) f(t, dt)
    controls.update()
    renderer.render(scene, camera)
  }
  loop()

  const dispose = () => {
    cancelAnimationFrame(raf)
    ro.disconnect()
    controls.dispose()
    scene.traverse((o: any) => {
      o.geometry?.dispose?.()
      const m = o.material
      ;(Array.isArray(m) ? m : m ? [m] : []).forEach((x: any) => { x.map?.dispose?.(); x.dispose?.() })
    })
    renderer.dispose()
    renderer.domElement.remove()
  }
  return { THREE, scene, camera, renderer, controls, tickers, dispose }
}

/** Floor grid on the XY plane. */
export function grid(size: number, divisions: number, z = 0, color: number = COLORS.grid) {
  const g = new THREE.GridHelper(size, divisions, color, color)
  g.rotation.x = Math.PI / 2
  g.position.z = z
  return g
}

/** Text sprite that always faces the camera. height is in metres. */
export function label(text: string, color = COLORS.text, height = 0.03, bg = 'rgba(16,21,25,0)') {
  const c = document.createElement('canvas')
  const ctx = c.getContext('2d')!
  const fs = 64
  ctx.font = `600 ${fs}px system-ui, sans-serif`
  const w = Math.ceil(ctx.measureText(text).width) + 24
  c.width = w
  c.height = fs + 24
  ctx.fillStyle = bg
  ctx.fillRect(0, 0, c.width, c.height)
  ctx.font = `600 ${fs}px system-ui, sans-serif`
  ctx.fillStyle = color
  ctx.textBaseline = 'middle'
  ctx.fillText(text, 12, c.height / 2)
  const tex = new THREE.CanvasTexture(c)
  tex.colorSpace = THREE.SRGBColorSpace
  const s = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }))
  s.scale.set((height * c.width) / c.height, height, 1)
  s.renderOrder = 10
  return s
}

/** Box from its bottom-centre, footprint and height. */
export function brick(cx: number, cy: number, sx: number, sy: number, h: number, color: number, z0 = 0, opacity = 1) {
  const m = new THREE.Mesh(
    new THREE.BoxGeometry(sx, sy, h),
    new THREE.MeshStandardMaterial({ color, roughness: 0.75, transparent: opacity < 1, opacity }),
  )
  m.position.set(cx, cy, z0 + h / 2)
  const edges = new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry), new THREE.LineBasicMaterial({ color: 0x0b0f12, transparent: true, opacity: 0.6 }))
  m.add(edges)
  return m
}

/** Rectangle outline on a plane at height z. */
export function outline(x0: number, y0: number, x1: number, y1: number, z: number, color: number, dashed = false) {
  const pts = [[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]].map(([x, y]) => new THREE.Vector3(x, y, z))
  const geo = new THREE.BufferGeometry().setFromPoints(pts)
  const mat = dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: 0.01, gapSize: 0.008 })
    : new THREE.LineBasicMaterial({ color })
  const line = new THREE.Line(geo, mat)
  if (dashed) line.computeLineDistances()
  return line
}

export function polyline(points: THREE.Vector3[], color: number, opts: { dashed?: boolean; opacity?: number } = {}) {
  const geo = new THREE.BufferGeometry().setFromPoints(points)
  const mat = opts.dashed
    ? new THREE.LineDashedMaterial({ color, dashSize: 0.025, gapSize: 0.02, transparent: true, opacity: opts.opacity ?? 1 })
    : new THREE.LineBasicMaterial({ color, transparent: true, opacity: opts.opacity ?? 1 })
  const line = new THREE.Line(geo, mat)
  if (opts.dashed) line.computeLineDistances()
  return line
}

/** Bed-frame axes (X red, Y green, Z blue), like the dashboard's Axes toggle. */
export function axes(len: number) {
  const g = new THREE.Group()
  const mk = (d: [number, number, number], c: number) => polyline([new THREE.Vector3(), new THREE.Vector3(...d).multiplyScalar(len)], c)
  g.add(mk([1, 0, 0], 0xe5534b), mk([0, 1, 0], 0x57ab5a), mk([0, 0, 1], 0x539bf5))
  return g
}

export const ease = (x: number) => (x <= 0 ? 0 : x >= 1 ? 1 : x * x * (3 - 2 * x))
