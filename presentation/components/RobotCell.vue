<script setup lang="ts">
// M1013 work cell in the style of the motion panel's 3D view (doosan/ros2_ws/tools/motion_gui):
// the arm is drawn from the M1013 URDF joint origins (components/m1013.ts), with the tool box, numbered
// PICK / PLACE points, the executed MoveIt plan as a blue tube, rejected plans in grey and the flange trail in orange.
// The motion itself is scripted for the slides; joint angles come from a small IK solver.
import { onMounted, onBeforeUnmount, ref } from 'vue'
import * as THREE from 'three'
import { createStage, label, brick, outline, polyline, ease } from './three-kit'
import { SLOTS, BRICK_H, COLORS, BRAND, brandColor, center, size, BED_SIZE } from './plan'
import { fk, ikDown, deg, HOME_DEG } from './m1013'

type Phase = 'pick' | 'align' | 'lift' | 'path' | 'place' | 'cycle'
const props = withDefaults(defineProps<{ phase?: Phase; height?: string }>(), { phase: 'cycle', height: '440px' })
const el = ref<HTMLElement>()
const caption = ref('')
let stop = () => {}

const V = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z)
const BED0 = V(0.3, 0.18, 0)
const PICK = V(0.55, -0.4, 0)
const PICK_YAW = 25
const NEXT = 4
const [ncx, ncy] = center(SLOTS[NEXT])
const TARGET = V(BED0.x + ncx, BED0.y + ncy, 0)
const TOOL = 0.15 // flange to cup face (brick_task.yaml tool_length_mm)
const VIEW_Z = 0.4, TRAVEL_Z = 0.6
const A0 = V(PICK.x + 0.035, PICK.y - 0.03, VIEW_Z)
const HOME = V(0.559 - 0.0, 0.034, 0.651 - TOOL) // cup at the home joint pose [0,0,90,0,90,0]

const travel = new THREE.CubicBezierCurve3(V(PICK.x, PICK.y, TRAVEL_Z), V(0.75, -0.25, 0.72), V(0.62, 0.38, 0.7), V(TARGET.x, TARGET.y, VIEW_Z))
const rejectedHigh = new THREE.CubicBezierCurve3(V(PICK.x, PICK.y, TRAVEL_Z), V(0.4, -0.45, 1.15), V(0.25, 0.3, 1.1), V(TARGET.x, TARGET.y, VIEW_Z))
const rejectedSweep = new THREE.CubicBezierCurve3(V(PICK.x, PICK.y, TRAVEL_Z), V(1.0, -0.6, 0.35), V(1.05, 0.55, 0.3), V(TARGET.x, TARGET.y, VIEW_Z))

interface Seg { dur: number; phase: Exclude<Phase, 'cycle'>; text: string; at: (u: number) => { cup: THREE.Vector3; yaw: number } }
const lerp = (a: THREE.Vector3, b: THREE.Vector3, u: number) => a.clone().lerp(b, ease(u))
const segs: Seg[] = [
  { dur: 2.2, phase: 'pick', text: 'MoveIt: above the pick spot', at: u => ({ cup: lerp(HOME, A0, u), yaw: 0 }) },
  { dur: 0.8, phase: 'pick', text: 'MoveIt: above the pick spot', at: () => ({ cup: A0.clone(), yaw: 0 }) },
  { dur: 1.2, phase: 'align', text: 'Wrist camera: capture + detect', at: () => ({ cup: A0.clone(), yaw: 0 }) },
  { dur: 1.6, phase: 'align', text: 'Stage 1: rotate', at: u => ({ cup: A0.clone(), yaw: PICK_YAW * ease(u) }) },
  { dur: 1.4, phase: 'align', text: 'Stage 2: shift in XY', at: u => ({ cup: lerp(A0, V(PICK.x, PICK.y, VIEW_Z), u), yaw: PICK_YAW }) },
  { dur: 3.0, phase: 'align', text: 'Slow touch-down until contact', at: u => ({ cup: V(PICK.x, PICK.y, VIEW_Z - (VIEW_Z - BRICK_H) * u), yaw: PICK_YAW }) },
  { dur: 1.0, phase: 'lift', text: 'Vacuum on', at: () => ({ cup: V(PICK.x, PICK.y, BRICK_H), yaw: PICK_YAW }) },
  { dur: 1.8, phase: 'lift', text: 'Straight up', at: u => ({ cup: lerp(V(PICK.x, PICK.y, BRICK_H), V(PICK.x, PICK.y, VIEW_Z), u), yaw: PICK_YAW }) },
  { dur: 1.0, phase: 'lift', text: 'Straight up', at: u => ({ cup: lerp(V(PICK.x, PICK.y, VIEW_Z), V(PICK.x, PICK.y, TRAVEL_Z), u), yaw: PICK_YAW }) },
  { dur: 3.6, phase: 'path', text: 'MoveIt: travel to the slot', at: u => ({ cup: travel.getPoint(ease(u)), yaw: PICK_YAW * (1 - ease(u)) }) },
  { dur: 2.2, phase: 'place', text: 'Straight down onto the slot', at: u => ({ cup: lerp(V(TARGET.x, TARGET.y, VIEW_Z), V(TARGET.x, TARGET.y, BRICK_H + 0.02), u), yaw: 0 }) },
  { dur: 0.8, phase: 'place', text: 'Vacuum off', at: () => ({ cup: V(TARGET.x, TARGET.y, BRICK_H + 0.02), yaw: 0 }) },
  { dur: 1.6, phase: 'place', text: 'Straight up, next brick', at: u => ({ cup: lerp(V(TARGET.x, TARGET.y, BRICK_H + 0.02), V(TARGET.x, TARGET.y, VIEW_Z), u), yaw: 0 }) },
]
const starts: number[] = []
segs.reduce((t, s) => (starts.push(t), t + s.dur), 0)
const total = starts[starts.length - 1] + segs[segs.length - 1].dur
const T_ATTACH = starts[segs.findIndex(s => s.text === 'Vacuum on')] + 0.4
const T_RELEASE = starts[segs.findIndex(s => s.text === 'Vacuum off')] + 0.3

function evalAt(T: number) {
  let i = segs.length - 1
  for (let k = 0; k < segs.length; k++) if (T < starts[k] + segs[k].dur) { i = k; break }
  const u = Math.min(1, Math.max(0, (T - starts[i]) / segs[i].dur))
  return { ...segs[i].at(u), seg: segs[i] }
}

// Precompute joint angles along the whole cycle (IK seeded frame to frame, so the arm keeps its configuration).
const DT = 1 / 30
const samples: { q: number[]; flange: THREE.Vector3 }[] = []
{
  let q = deg(HOME_DEG)
  for (let T = 0; T <= total + 1e-9; T += DT) {
    const { cup, yaw } = evalAt(T)
    q = ikDown([cup.x, cup.y, cup.z + TOOL], THREE.MathUtils.degToRad(yaw), q)
    samples.push({ q, flange: V(cup.x, cup.y, cup.z + TOOL) })
  }
}

onMounted(() => {
  const focus: Record<Phase, { target: [number, number, number]; eye: [number, number, number] }> = {
    pick: { target: [0.4, -0.15, 0.3], eye: [2.2, -1.1, 1.4] },
    align: { target: [0.5, -0.35, 0.2], eye: [-0.1, -1.95, 1.25] },
    lift: { target: [0.45, -0.3, 0.35], eye: [0.5, -2.1, 1.0] },
    path: { target: [0.4, 0.0, 0.45], eye: [2.4, -1.0, 1.7] },
    place: { target: [0.45, 0.3, 0.2], eye: [2.1, -0.9, 1.35] },
    cycle: { target: [0.4, 0.0, 0.35], eye: [2.3, -1.2, 1.5] },
  }
  const { scene, renderer, tickers, dispose } = createStage(el.value!, focus[props.phase])
  stop = dispose
  renderer.setClearColor(BRAND.porcelain)
  scene.add(new THREE.AxesHelper(0.3))

  // Base table and safety floor, as in the motion panel's scene.json.
  const table = new THREE.Mesh(new THREE.BoxGeometry(2.0, 1.6, 0.04), new THREE.MeshStandardMaterial({ color: 0x8a7a66 }))
  table.position.set(0.3, 0, -0.021); scene.add(table)

  // Arm from the URDF joint origins.
  const RADII = [0.09, 0.085, 0.075, 0.065, 0.06, 0.055]
  const armMat = new THREE.MeshStandardMaterial({ color: 0x4b5563, metalness: 0.2, roughness: 0.6 })
  const jointMat = new THREE.MeshStandardMaterial({ color: 0x2d333b })
  const links = RADII.map(r => { const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 1, 20), armMat); scene.add(m); return m })
  const joints = RADII.map(r => { const m = new THREE.Mesh(new THREE.SphereGeometry(r * 1.15, 20, 14), jointMat); scene.add(m); return m })
  const base = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.12, 0.06, 24), jointMat); base.rotation.x = Math.PI / 2; base.position.z = 0.03; scene.add(base)
  const tool = new THREE.Group(); scene.add(tool)
  const toolBox = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.1, TOOL), new THREE.MeshStandardMaterial({ color: 0x9aa4b1, transparent: true, opacity: 0.55 }))
  toolBox.position.z = TOOL / 2; tool.add(toolBox)
  const camOffset = V(0, 0.08, 0.12)
  const camBox = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.04, 0.035), new THREE.MeshStandardMaterial({ color: 0x1f2937 }))
  camBox.position.copy(camOffset); tool.add(camBox)
  const setCyl = (m: THREE.Mesh, a: THREE.Vector3, b: THREE.Vector3) => {
    const d = b.clone().sub(a), len = d.length()
    m.visible = len > 1e-4
    if (!m.visible) return
    m.position.copy(a).addScaledVector(d, 0.5); m.scale.set(1, len, 1)
    m.quaternion.setFromUnitVectors(V(0, 1, 0), d.normalize())
  }

  // Pick spot and herringbone bed.
  const pickBrick = brick(0, 0, 0.2, 0.1, BRICK_H, 0xc8714f); scene.add(pickBrick)
  for (const [dx, dy, r] of [[0.0, -0.16, -0.2], [0.2, -0.05, 0.4]]) { const b = brick(PICK.x + dx, PICK.y + dy, 0.2, 0.1, BRICK_H, 0xa85d42); b.rotation.z = r; scene.add(b) }
  const bed = new THREE.Group(); bed.position.copy(BED0); scene.add(bed)
  const plate = new THREE.Mesh(new THREE.PlaneGeometry(BED_SIZE + 0.05, BED_SIZE + 0.05), new THREE.MeshStandardMaterial({ color: 0xb5a48a }))
  plate.position.set(BED_SIZE / 2, BED_SIZE / 2, 0.001); bed.add(plate)
  SLOTS.forEach((s, i) => {
    if (i < NEXT) { const [cx, cy] = center(s), [sx, sy] = size(s); bed.add(brick(cx, cy, sx - 0.006, sy - 0.006, BRICK_H, brandColor(s))) }
    else bed.add(outline(s.bounds[0] + 0.004, s.bounds[1] + 0.004, s.bounds[2] - 0.004, s.bounds[3] - 0.004, 0.003, i === NEXT ? 0xf0883e : 0x6b7c8c))
  })

  // Numbered points like the motion panel: "1 PICK" green, "2 PLACE" orange, with dashed descent lines.
  const point = (p: THREE.Vector3, text: string, col: number, css: string, downTo: number) => {
    const s = new THREE.Mesh(new THREE.SphereGeometry(0.025, 16, 12), new THREE.MeshStandardMaterial({ color: col })); s.position.copy(p); scene.add(s)
    scene.add(polyline([p, V(p.x, p.y, downTo)], col, { dashed: true }))
    const t = label(text, css, 0.07, 'rgba(255,255,255,0.75)'); t.position.copy(p).add(V(0, 0, 0.08)); scene.add(t)
  }
  point(V(PICK.x, PICK.y, VIEW_Z + TOOL), '1 PICK', 0x1f8a4c, '#1f8a4c', BRICK_H + TOOL)
  point(V(TARGET.x, TARGET.y, VIEW_Z + TOOL), '2 PLACE', 0xd98200, '#d98200', BRICK_H + 0.02 + TOOL)

  const show = (p: Phase) => props.phase === p || props.phase === 'cycle'

  // Wrist camera frustum and footprints (white = tool now, orange = after stage 1, cyan = after stage 2).
  const frustum = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x3a7bff }))
  frustum.geometry.setAttribute('position', new THREE.Float32BufferAttribute(new Float32Array(16 * 3), 3)); scene.add(frustum)
  const fp = frustum.geometry.getAttribute('position') as THREE.BufferAttribute
  const footNow = outline(-0.1, -0.05, 0.1, 0.05, 0, 0x1f2937, true); scene.add(footNow)
  const footS1 = outline(-0.1, -0.05, 0.1, 0.05, 0, 0xf0883e); footS1.position.set(A0.x, A0.y, BRICK_H + 0.002); footS1.rotation.z = THREE.MathUtils.degToRad(PICK_YAW); scene.add(footS1)
  const footS2 = outline(-0.1, -0.05, 0.1, 0.05, 0, 0x0e9aa7); footS2.position.set(PICK.x, PICK.y, BRICK_H + 0.003); footS2.rotation.z = THREE.MathUtils.degToRad(PICK_YAW); scene.add(footS2)
  const alignObjs = [frustum, footNow, footS1, footS2]

  // MoveIt plans at flange height: executed = blue tube, rejected = grey, as in the motion panel.
  const toFlange = (c: THREE.Curve<THREE.Vector3>) => c.getPoints(80).map(p => p.clone().setZ(p.z + TOOL))
  const tube = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(toFlange(travel)), 200, 0.008, 8), new THREE.MeshBasicMaterial({ color: 0x3a7bff }))
  const rej1 = polyline(toFlange(rejectedHigh), 0x9fb3d1), rej2 = polyline(toFlange(rejectedSweep), 0x9fb3d1)
  const ceiling = new THREE.Mesh(new THREE.PlaneGeometry(2.2, 2.2), new THREE.MeshBasicMaterial({ color: 0xc62828, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false }))
  ceiling.position.set(0.3, 0, 1.0)
  const ceilEdge = new THREE.LineSegments(new THREE.EdgesGeometry(ceiling.geometry), new THREE.LineBasicMaterial({ color: 0xc62828 })); ceilEdge.position.copy(ceiling.position)
  const lRej = label('rejected plans', '#6b7c8c', 0.06, 'rgba(255,255,255,0.75)'); lRej.position.copy(rejectedSweep.getPoint(0.5)).add(V(0.05, 0, TOOL + 0.06))
  const lOk = label('executed plan', '#3a7bff', 0.06, 'rgba(255,255,255,0.75)'); lOk.position.copy(travel.getPoint(0.45)).add(V(0, 0, TOOL + 0.1))
  scene.add(tube, rej1, rej2, ceiling, ceilEdge, lRej, lOk)
  ;[rej1, rej2, ceiling, ceilEdge, lRej, lOk].forEach(o => (o.visible = props.phase === 'path'))
  tube.visible = show('path')

  // Orange flange trail.
  const trailGeo = new THREE.BufferGeometry()
  trailGeo.setAttribute('position', new THREE.Float32BufferAttribute(new Float32Array(samples.length * 3), 3))
  const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0xff8a00 })); scene.add(trail)
  const tp = trailGeo.getAttribute('position') as THREE.BufferAttribute
  samples.forEach((s, i) => tp.setXYZ(i, s.flange.x, s.flange.y, s.flange.z))

  const placedBrick = brick(TARGET.x, TARGET.y, 0.194, 0.094, BRICK_H, BRAND.navy); placedBrick.visible = false; scene.add(placedBrick)

  // ---- Animation ----
  const phaseRange = (p: Phase): [number, number] => {
    if (p === 'cycle') return [0, total]
    const idx = segs.map((s, i) => (s.phase === p ? i : -1)).filter(i => i >= 0)
    return [starts[idx[0]], starts[idx[idx.length - 1]] + segs[idx[idx.length - 1]].dur]
  }
  const [t0, t1] = phaseRange(props.phase)
  const i0 = Math.round(t0 / DT)
  let prev = -1

  tickers.push(t => {
    const T = t0 + Math.min(t1 - t0 - 1e-3, t % (t1 - t0 + 1.2))
    const k = Math.min(samples.length - 1, Math.round(T / DT))
    const { cup, yaw, seg } = evalAt(T)
    caption.value = seg.text
    const { pts } = fk(samples[k].q)
    const P = pts.map(p => V(p[0], p[1], p[2]))
    for (let i = 0; i < 6; i++) { setCyl(links[i], P[i], P[i + 1]); joints[i].position.copy(P[i + 1]) }
    const q = new THREE.Quaternion().setFromAxisAngle(V(0, 0, 1), THREE.MathUtils.degToRad(yaw))
    tool.position.copy(cup); tool.quaternion.copy(q)
    armMat.color.setHex(k !== prev && samples[k].flange.distanceTo(samples[Math.max(0, k - 1)].flange) > 1e-4 ? 0xd98200 : 0x4b5563)
    prev = k
    trailGeo.setDrawRange(i0, Math.max(0, k - i0 + 1))

    const carrying = T >= T_ATTACH && T < T_RELEASE
    if (T < T_ATTACH) { pickBrick.visible = true; pickBrick.position.set(PICK.x, PICK.y, BRICK_H / 2); pickBrick.rotation.set(0, 0, THREE.MathUtils.degToRad(PICK_YAW)) }
    else if (carrying) { pickBrick.visible = true; pickBrick.position.copy(cup).add(V(0, 0, -BRICK_H / 2)); pickBrick.quaternion.copy(q) }
    else pickBrick.visible = false
    placedBrick.visible = T >= T_RELEASE

    const aligning = seg.phase === 'align' && !seg.text.startsWith('Slow') && show('align')
    alignObjs.forEach(o => (o.visible = aligning))
    if (aligning) {
      const c = cup.clone().add(camOffset.clone().applyQuaternion(q))
      const h = c.z - BRICK_H, hx = h * Math.tan(Math.PI / 6), hy = h * Math.tan(Math.PI / 8)
      const corners = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]].map(([x, y]) => V(x, y, 0).applyQuaternion(q).add(V(c.x, c.y, BRICK_H)))
      const arr: number[] = []
      corners.forEach((p, j) => { const n = corners[(j + 1) % 4]; arr.push(c.x, c.y, c.z, p.x, p.y, p.z, p.x, p.y, p.z, n.x, n.y, n.z) })
      fp.set(arr); fp.needsUpdate = true
      footNow.position.set(cup.x, cup.y, BRICK_H + 0.004); footNow.quaternion.copy(q)
      footS1.visible = seg.text.startsWith('Stage') && yaw > PICK_YAW - 0.5
      footS2.visible = footS1.visible
    }
  })
})
onBeforeUnmount(() => stop())
</script>

<template>
  <div class="cell3d" :style="{ height }">
    <div ref="el" class="canvas" />
    <div class="caption">{{ caption }}</div>
  </div>
</template>

<style scoped>
.cell3d { position: relative; width: 100%; }
.canvas { position: absolute; inset: 0; }
.caption { position: absolute; left: 12px; top: 10px; font-size: 14px; font-weight: 600; color: #142C57; background: rgba(255, 255, 255, 0.85); border: 1px solid #c9d1d9; border-radius: 4px; padding: 4px 10px; pointer-events: none; }
</style>
