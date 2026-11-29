// Doosan M1013 kinematics for the slides, ported from doosan/ros2_ws/tools/motion_gui/m1013_fk.py
// (joint origins from Doosan's m1013.urdf, so the arm matches what MoveIt plans with).
// Plus a small damped-least-squares IK used only to animate the arm along scripted tool poses.

type M4 = number[] // row-major 4x4
const J: [number[], number[]][] = [
  [[0, 0, 0.1525], [0, 0, 0]],
  [[0, 0.0345, 0], [0, -1.571, -1.571]],
  [[0.62, 0, 0], [0, 0, 1.571]],
  [[0, -0.559, 0], [1.571, 0, 0]],
  [[0, 0, 0], [-1.571, 0, 0]],
  [[0, -0.121, 0], [1.571, 0, 0]],
]
const mul = (a: M4, b: M4): M4 => {
  const o = new Array(16).fill(0)
  for (let i = 0; i < 4; i++) for (let j = 0; j < 4; j++) { let s = 0; for (let k = 0; k < 4; k++) s += a[i * 4 + k] * b[k * 4 + j]; o[i * 4 + j] = s }
  return o
}
const origin = ([x, y, z]: number[], [r, p, w]: number[]): M4 => {
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(w), sy = Math.sin(w)
  return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y,
    -sp, cp * sr, cp * cr, z, 0, 0, 0, 1]
}
const rotz = (q: number): M4 => { const c = Math.cos(q), s = Math.sin(q); return [c, -s, 0, 0, s, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1] }
const ORIGINS = J.map(([xyz, rpy]) => origin(xyz, rpy))

/** Joint origins [base, j1..j6] in metres and the flange rotation (3x3, row-major; columns are the flange axes). */
export function fk(q: number[]) {
  let t: M4 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
  const pts: number[][] = [[0, 0, 0]]
  for (let i = 0; i < 6; i++) { t = mul(mul(t, ORIGINS[i]), rotz(q[i])); pts.push([t[3], t[7], t[11]]) }
  const R = [t[0], t[1], t[2], t[4], t[5], t[6], t[8], t[9], t[10]]
  return { pts, R }
}

export const HOME_DEG = [0, 0, 90, 0, 90, 0] // brick_task.yaml home_joints_deg
export const deg = (d: number[]) => d.map(v => (v * Math.PI) / 180)

const col = (R: number[], c: number) => [R[c], R[3 + c], R[6 + c]]

/** Residuals: flange position minus target, and flange x / z axes minus target axes. */
function resid(q: number[], p: number[], X: number[], Z: number[]) {
  const { pts, R } = fk(q)
  const f = pts[6], cx = col(R, 0), cz = col(R, 2), w = 0.4
  return [f[0] - p[0], f[1] - p[1], f[2] - p[2], w * (cx[0] - X[0]), w * (cx[1] - X[1]), w * (cx[2] - X[2]), w * (cz[0] - Z[0]), w * (cz[1] - Z[1]), w * (cz[2] - Z[2])]
}

/** Solve for flange position p (m) with the tool pointing straight down and turned yaw (rad) about Z.
 *  Damped Gauss-Newton seeded with `seed`, so the arm stays in the same configuration from frame to frame. */
export function ikDown(p: number[], yaw: number, seed: number[], iters = 40) {
  const X = [Math.cos(yaw), Math.sin(yaw), 0], Z = [0, 0, -1]
  const q = seed.slice()
  const h = 1e-6, lambda = 1e-4
  for (let it = 0; it < iters; it++) {
    const r = resid(q, p, X, Z)
    if (Math.hypot(...r) < 1e-6) break
    const Jc: number[][] = [] // Jc[j] = d r / d q_j
    for (let j = 0; j < 6; j++) { const qq = q.slice(); qq[j] += h; const r2 = resid(qq, p, X, Z); Jc.push(r2.map((v, i) => (v - r[i]) / h)) }
    const A = Array.from({ length: 6 }, (_, a) => Array.from({ length: 6 }, (_, b) => Jc[a].reduce((s, v, i) => s + v * Jc[b][i], 0) + (a === b ? lambda : 0)))
    const g = Jc.map(c => -c.reduce((s, v, i) => s + v * r[i], 0))
    const dq = solve(A, g)
    for (let j = 0; j < 6; j++) q[j] += Math.max(-0.3, Math.min(0.3, dq[j]))
  }
  return q
}

function solve(A: number[][], b: number[]) {
  const n = b.length, M = A.map((r, i) => [...r, b[i]])
  for (let c = 0; c < n; c++) {
    let p = c; for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r
    ;[M[c], M[p]] = [M[p], M[c]]
    for (let r = 0; r < n; r++) if (r !== c) { const f = M[r][c] / M[c][c]; for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k] }
  }
  return M.map((r, i) => r[n] / r[i])
}
