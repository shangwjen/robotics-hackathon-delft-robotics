// Herringbone crop used by Camera2DigitalTwin (config.json: crop_origin_cell [1,1], crop_cells [5,5]).
// Generated from Camera2DigitalTwin/camera2digitaltwin/plan.py on origin/main, already in laying order.
// bounds = [x0, y0, x1, y1] in metres in the trial_bed frame; bricks are 80 mm tall.
export interface Slot { id: string; bounds: [number, number, number, number]; kind: 'square' | 'rectangle'; yaw: number }

export const PLAN_REVISION = 'paving_herringbone_v3_provisional_crop_1_1_5x5'
export const BED_SIZE = 0.5008
export const BRICK_H = 0.08

export const SLOTS: Slot[] = [
  { id: 'R01C01', bounds: [0.0, 0.0, 0.0999, 0.0999], kind: 'square', yaw: 0 },
  { id: 'R01C02', bounds: [0.1002, 0.0, 0.2001, 0.0999], kind: 'square', yaw: 0 },
  { id: 'R01C03', bounds: [0.2005, 0.0, 0.3004, 0.2001], kind: 'rectangle', yaw: 90 },
  { id: 'R01C04', bounds: [0.3007, 0.0, 0.5008, 0.0999], kind: 'rectangle', yaw: 0 },
  { id: 'R02C01', bounds: [0.0, 0.1002, 0.2001, 0.2001], kind: 'rectangle', yaw: 0 },
  { id: 'R02C04', bounds: [0.3007, 0.1002, 0.4006, 0.3004], kind: 'rectangle', yaw: 90 },
  { id: 'R02C05', bounds: [0.4009, 0.1002, 0.5008, 0.2001], kind: 'square', yaw: 0 },
  { id: 'R03C01', bounds: [0.0, 0.2005, 0.0999, 0.4006], kind: 'rectangle', yaw: 90 },
  { id: 'R03C02', bounds: [0.1002, 0.2005, 0.3004, 0.3004], kind: 'rectangle', yaw: 0 },
  { id: 'R03C05', bounds: [0.4009, 0.2005, 0.5008, 0.4006], kind: 'rectangle', yaw: 90 },
  { id: 'R04C02', bounds: [0.1002, 0.3007, 0.2001, 0.5008], kind: 'rectangle', yaw: 90 },
  { id: 'R04C03', bounds: [0.2005, 0.3007, 0.4006, 0.4006], kind: 'rectangle', yaw: 0 },
  { id: 'R05C01', bounds: [0.0, 0.4009, 0.0999, 0.5008], kind: 'square', yaw: 0 },
  { id: 'R05C03', bounds: [0.2005, 0.4009, 0.3004, 0.5008], kind: 'square', yaw: 0 },
  { id: 'R05C04', bounds: [0.3007, 0.4009, 0.5008, 0.5008], kind: 'rectangle', yaw: 0 },
]

export const center = (s: Slot) => [(s.bounds[0] + s.bounds[2]) / 2, (s.bounds[1] + s.bounds[3]) / 2] as const
export const size = (s: Slot) => [s.bounds[2] - s.bounds[0], s.bounds[3] - s.bounds[1]] as const

// Colours from Camera2DigitalTwin/web/overlay.js so the slides match the dashboard.
export const COLORS = {
  bg: 0x101519,
  grid: 0x2a3640,
  empty: 0x82a6be,
  placed: 0x52ce9d,
  placedDark: 0x2a6855,
  unassigned: 0xc395e0,
  misplaced: 0xf18484,
  review: 0xedc493,
  nextUp: 0x8cdbf5,
  inTransit: 0x508ce9,
  text: '#edf3f2',
}

// Delft Robotics brand: bricks long in X are navy, long in Y are Delft blue (as in the logo), squares in between.
export const BRAND = { ink: 0x142c57, navy: 0x183e87, blue: 0x4779cc, square: 0x2f5aa8, porcelain: 0xf6f8fc, pale: 0xe8eef8 }
export const brandColor = (s: Slot) => (s.kind === 'square' ? BRAND.square : s.yaw === 90 ? BRAND.blue : BRAND.navy)
