<script setup lang="ts">
// 3D schematic of the 50 x 50 cm trial bed, styled after Camera2DigitalTwin's dashboard (web/overlay.js).
// mode: assess = fixed camera + depth points + observed state; plan = herringbone fills in laying order;
// target = the next clear slot that is handed to the robot.
import { onMounted, onBeforeUnmount, ref } from 'vue'
import { createStage, grid, label, brick, outline, axes, polyline, ease } from './three-kit'
import { SLOTS, BED_SIZE, BRICK_H, COLORS, BRAND, brandColor, center, size } from './plan'

const props = withDefaults(defineProps<{ mode?: 'assess' | 'plan' | 'target'; height?: string }>(), { mode: 'assess', height: '360px' })
const el = ref<HTMLElement>()
let stop = () => {}

onMounted(() => {
  const S = BED_SIZE
  const mid: [number, number, number] = [S / 2, S / 2, 0.02]
  const eye: [number, number, number] = props.mode === 'assess' ? [S / 2 + 0.75, -0.95, 1.05] : [S / 2 + 0.4, -0.75, 0.8]
  const { THREE, scene, renderer, tickers, dispose } = createStage(el.value!, { target: mid, eye })
  stop = dispose
  renderer.setClearColor(BRAND.porcelain)

  scene.add(grid(2, 20, -0.001, 0xd5dcea).translateX(S / 2).translateY(S / 2))
  const bedPlate = new THREE.Mesh(new THREE.PlaneGeometry(S + 0.06, S + 0.06), new THREE.MeshStandardMaterial({ color: 0xe1e6ee, roughness: 1 }))
  bedPlate.position.set(S / 2, S / 2, 0)
  scene.add(bedPlate)
  scene.add(outline(0, 0, S, S, 0.001, BRAND.ink))
  const ax = axes(0.12); ax.position.set(-0.04, -0.04, 0.001); scene.add(ax)

  const outlines = SLOTS.map(s => {
    const o = outline(s.bounds[0] + 0.004, s.bounds[1] + 0.004, s.bounds[2] - 0.004, s.bounds[3] - 0.004, 0.002, 0x9aa9c4)
    scene.add(o)
    return o
  })

  const mkBrick = (i: number, color: number, opacity = 1) => {
    const [cx, cy] = center(SLOTS[i]); const [sx, sy] = size(SLOTS[i])
    return brick(cx, cy, sx - 0.006, sy - 0.006, BRICK_H, color, 0, opacity)
  }
  const seqLabel = (i: number, color: string, z = BRICK_H + 0.025) => {
    const [cx, cy] = center(SLOTS[i])
    const l = label(String(i + 1), color, 0.035)
    l.position.set(cx, cy, z)
    return l
  }

  if (props.mode === 'assess') {
    // Fixed O3R camera above the bed, looking down. Frustum like the ComputerVision 3D check.
    const cam = new THREE.Vector3(S / 2 - 0.15, -0.35, 1.25)
    const corners = [[-0.25, -0.2], [S + 0.25, -0.2], [S + 0.25, S + 0.25], [-0.25, S + 0.25]].map(([x, y]) => new THREE.Vector3(x, y, 0))
    corners.forEach(c => scene.add(polyline([cam, c], 0x539bf5, { opacity: 0.55 })))
    scene.add(polyline([...corners, corners[0]], 0x539bf5, { opacity: 0.55 }))
    const camBody = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.06, 0.05), new THREE.MeshStandardMaterial({ color: 0xd0d6d8 }))
    camBody.position.copy(cam); scene.add(camBody)
    const cl = label('fixed O3R camera (RGB + depth)', '#8cc4f5', 0.04); cl.position.copy(cam).add(new THREE.Vector3(0, 0, 0.07)); scene.add(cl)

    // Observed state: first four placed (green), one unassigned brick (purple), one slot amber (review).
    const placed = [0, 1, 2, 3]
    placed.forEach(i => { scene.add(mkBrick(i, COLORS.placed)); outlines[i].visible = false })
    const review = 4
    ;(outlines[review].material as any).color.setHex(COLORS.review)
    const stray = brick(S + 0.06, 0.32, 0.2, 0.1, BRICK_H, COLORS.unassigned)
    stray.rotation.z = 0.5; scene.add(stray)
    const sl = label('unassigned brick', '#c395e0', 0.03); sl.position.set(S + 0.08, 0.32, BRICK_H + 0.06); scene.add(sl)

    // Depth point cloud: bed at z=0, bricks at their top, with a moving scan band.
    const pts: number[] = []
    const rng = (a: number, b: number) => a + Math.random() * (b - a)
    for (let k = 0; k < 5200; k++) {
      const x = rng(-0.2, S + 0.2), y = rng(-0.15, S + 0.2)
      let z = 0
      for (const i of placed) { const b = SLOTS[i].bounds; if (x > b[0] && x < b[2] && y > b[1] && y < b[3]) z = BRICK_H }
      const local = new THREE.Vector3(x - (S + 0.06), y - 0.32, 0).applyAxisAngle(new THREE.Vector3(0, 0, 1), -0.5)
      if (Math.abs(local.x) < 0.1 && Math.abs(local.y) < 0.05) z = BRICK_H
      pts.push(x, y, z + rng(-0.003, 0.003) + 0.003)
    }
    const geo = new THREE.BufferGeometry(); geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3))
    const cloud = new THREE.Points(geo, new THREE.PointsMaterial({ color: 0xb8c4c8, size: 0.006, transparent: true, opacity: 0.85 }))
    scene.add(cloud)
    geo.setDrawRange(0, 0)
    tickers.push(t => {
      const p = (t % 6) / 4
      geo.setDrawRange(0, Math.floor(Math.min(1, p) * pts.length / 3))
    })
  }

  if (props.mode === 'plan') {
    const bricks = SLOTS.map((s, i) => {
      const b = mkBrick(i, brandColor(s))
      b.visible = false; scene.add(b)
      const l = seqLabel(i, '#ffffff'); l.visible = false; scene.add(l)
      const l0 = seqLabel(i, '#4779CC', 0.03); scene.add(l0)
      return { b, l, l0 }
    })
    const per = 0.55
    tickers.push(t => {
      const cycle = SLOTS.length * per + 2.5
      const tt = t % cycle
      bricks.forEach(({ b, l, l0 }, i) => {
        const k = ease((tt - i * per) / 0.45)
        b.visible = k > 0; l.visible = k >= 1; l0.visible = k <= 0
        b.position.z = BRICK_H / 2 + (1 - k) * 0.25
        b.scale.setScalar(Math.max(0.001, 0.6 + 0.4 * k))
      })
    })
  }

  if (props.mode === 'target') {
    const done = [0, 1, 2, 3]
    done.forEach(i => { scene.add(mkBrick(i, brandColor(SLOTS[i]))); outlines[i].visible = false })
    const next = 4
    const [cx, cy] = center(SLOTS[next]); const [sx, sy] = size(SLOTS[next])
    const ghost = brick(cx, cy, sx - 0.006, sy - 0.006, BRICK_H, 0xf0883e, 0, 0.45)
    scene.add(ghost)
    ;(outlines[next].material as any).color.setHex(0xf0883e)
    SLOTS.forEach((_, i) => { if (i >= next) scene.add(seqLabel(i, i === next ? '#d9741f' : '#9aa9c4', 0.03)) })
    const pin = polyline([new THREE.Vector3(cx, cy, 0.0), new THREE.Vector3(cx, cy, 0.32)], 0xf0883e)
    scene.add(pin)
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.008), new THREE.MeshBasicMaterial({ color: 0xf0883e }))
    dot.position.set(cx, cy, 0); scene.add(dot)
    const t1 = label(`next: ${SLOTS[next].id} · step ${next + 1}/15`, '#d9741f', 0.035); t1.position.set(cx, cy, 0.4); scene.add(t1)
    const t2 = label(`bottom centre x ${(cx * 1000).toFixed(0)} mm, y ${(cy * 1000).toFixed(0)} mm, z 0 · yaw ${SLOTS[next].yaw}°`, '#142C57', 0.026)
    t2.position.set(cx, cy, 0.355); scene.add(t2)
    tickers.push(t => { ghost.position.z = BRICK_H / 2 + 0.03 + 0.03 * Math.sin(t * 2.4) })
  }
})
onBeforeUnmount(() => stop())
</script>

<template>
  <div class="twin3d" :style="{ height }">
    <div ref="el" class="canvas" />
    <div class="hint">drag to orbit · wheel to zoom</div>
  </div>
</template>

<style scoped>
.twin3d { position: relative; width: 100%; }
.canvas { position: absolute; inset: 0; }
.hint { position: absolute; left: 10px; bottom: 6px; font-size: 11px; color: #6f7f99; pointer-events: none; }
</style>
