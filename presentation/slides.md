---
theme: default
title: Delft Robotics · CTRL Hackathon 2026
info: |
  Team Delft Robotics, CTRL Construction Robotics Hackathon 2026.
  Brick-paving pipeline: assess the bed, plan the herringbone, pick, align, travel and place.
colorSchema: light
routerMode: hash
fonts:
  sans: Inter
  mono: JetBrains Mono
transition: slide-left
mdc: true
---

<div class="h-full flex flex-col justify-center no-mark">
  <img src="/logos/delft-robotics-full.svg" class="w-[380px] -ml-3 mb-5" alt="Delft Robotics · Built to pick. Made to pave." />
  <div class="dr-tag mb-2">CTRL Construction Robotics Hackathon 2026 · Aachen</div>
  <div class="flex items-center gap-10 mt-8">
    <img src="/logos/tudelft.png" class="h-11" alt="TU Delft" />
    <img src="/logos/tno.png" class="h-14 -ml-3" alt="TNO innovation for life" />
  </div>
</div>

---

# The problem

<div class="grid grid-cols-2 gap-5 mt-10 problem">
  <div><span class="n">01</span>The bed is half done</div>
  <div class="alt"><span class="n">02</span>Herringbone leaves no room for error</div>
  <div class="alt"><span class="n">03</span>The brick is never exactly where we think</div>
  <div><span class="n">04</span>The arm must stay safe while carrying it</div>
</div>

<style>
.problem div { font-size: 1.45rem; font-weight: 600; padding: 26px 26px; border-radius: 8px; background: #183E87; color: #fff; }
.problem div.alt { background: #4779CC; }
.problem .n { display: block; font-size: 0.8rem; letter-spacing: 0.1em; opacity: 0.7; margin-bottom: 6px; }
</style>

<!--
- Some bricks are already laid, some are off, some are in the way.
- Herringbone alternates long bricks in an L; one wrong brick shifts everything after it.
- The brick on the pick spot has an unknown offset and yaw.
- Carrying a 5 kg brick, the arm must not swing high, tilt the brick, or fold onto the table.
- Hardware: Doosan M1013 + suction tool, ifm O3R222 cameras (fixed over the bed + on the wrist), ROS 2 Humble + MoveIt.
-->

---

# One loop, seven steps

<PipelineSteps />

<RobotCell phase="cycle" height="390px" />

<!--
Assess → plan → target → go to pick → wrist align → pick & lift → travel & place. Then the fixed cameras look again.
-->

---

# 1 · Assess the bed

<PipelineSteps :active="1" />

<div class="grid grid-cols-[1.35fr_1fr] gap-5 shots">
<figure>
  <img src="/images/twin-calibration-real.png" />
  <figcaption>Real fixed camera: link placed bricks to the plan</figcaption>
</figure>
<figure>
  <img src="/images/twin-dashboard.png" />
  <figcaption>Depth-verified bricks in 3D <span class="demo">demo</span></figcaption>
</figure>
</div>

<style>
.shots img { border-radius: 8px; border: 1px solid #d5dcea; }
.shots figcaption { margin-top: 8px; font-size: 14px; font-weight: 600; color: #142C57; }
.shots img { max-height: 360px; width: 100%; object-fit: contain; object-position: left top; }
.shots .demo { font-size: 11px; font-weight: 600; color: #4779CC; border: 1px solid #4779CC; border-radius: 3px; padding: 0 5px; margin-left: 6px; }
</style>

<!--
Camera2DigitalTwin with the fixed O3R cameras over the 50 × 50 cm bed. Left: real depth capture (capture 24), three placed bricks linked to R01C02, R01C03, R01C04. Right: 3D dashboard in demo mode, 6 of 15 bricks laid.
Capture freezes RGB + depth. Calibrate from brick tops: link three placed bricks to their slots; the app fits the bed plane and the plan's pose (0.5 mm max centre error in the demo).
Evaluate layout checks every slot in depth: green = depth verified, outline = empty, amber = needs review, red = misplaced/blocked, purple = unassigned brick.
Right: the guided operator UI shows depth-verified count and the next slot (R01C01, step 1 of 15).
-->

---

# 2 · Plan the herringbone

<PipelineSteps :active="2" />

<div class="grid grid-cols-[200px_1fr] gap-5">
<div class="side">
  <div class="big">15</div><div>slots</div>
  <div class="big mt-4">10 + 5</div><div>pavers + squares</div>
</div>
<TwinBed mode="plan" height="390px" />
</div>

<style>
.side { font-size: 14px; color: #4f6182; } .side .big { font-size: 44px; font-weight: 700; color: #183E87; line-height: 1.1; font-family: "DIN Alternate", "Barlow", sans-serif; }
</style>

<!--
Shared herringbone generator, 5 × 5 module crop from its interior: alternating L, 20 × 10 × 8 cm pavers, joint spacing kept.
Laying order: from the bed origin, by lower edge in Y, then left to right. Confirmed slots are skipped, so new bricks continue the existing pattern.
-->

---

# 3 · Pick the next slot

<PipelineSteps :active="3" />

<div class="overview">
  <img src="/images/twin-overview-real.png">
  <div class="cap">Real layout check: 5 / 15 depth-verified, next up R01C01</div>
</div>

<style>
.overview { display: flex; flex-direction: column; align-items: center; }
.overview img { max-height: 350px; width: auto; object-fit: contain; border-radius: 8px; border: 1px solid #d5deee; box-shadow: 0 2px 10px rgba(20,44,87,.08); }
.overview .cap { margin-top: 6px; font-size: 13px; color: #183E87; }
</style>

<!--
Real capture from the fixed camera (capture 11): 5 of 15 slots depth-verified, next up R01C01 (square brick).
After Evaluate layout the scheduler reserves the next clear slot (Next up → In transit → Placed; Misplaced / Blocked hold the queue).
The status WebSocket sends bottom-centre XYZ, yaw/pitch/roll, brick type and size in the trial_bed frame.
-->

---

# 4 · Go to the brick

<PipelineSteps :active="4" />

<RobotCell phase="pick" height="390px" />

<!--
The brick's exact pose is not known yet. MoveIt takes the tool above the pick spot, to where the wrist camera sees the whole brick.
Every plan is checked before it runs. After a move the flange must be within 5 mm / 2° of the target or the script stops.
Tool weight profile (gripper / gripper + 5 kg brick) is set once at the start.
-->

---

# 5 · Wrist camera aligns, then down

<PipelineSteps :active="5" />

<RobotCell phase="align" height="390px" />

<!--
ComputerVision7 on the wrist O3R222: capture, detect brick tops in depth (YOLO cross-check), calculate correction.
Stage 1 rotates in place about the tool axis; stage 2 moves only in XY onto the brick centre.
Then straight down slowly until contact (force rise on the tool).
Simulated end to end: TCP within 3 mm and 1°. First real capture measured the brick at 196 × 95 mm.
-->

---

# 5 · What the wrist camera sees

<PipelineSteps :active="5" />

<div class="grid grid-cols-3 gap-4 text-xs">
<figure>
  <img src="/images/wrist-stage-overlay.png" class="rounded border" />
  <figcaption class="mt-1">Tool now → <span style="color:#d9741f">stage 1</span> → <span style="color:#1e9aa5">stage 2</span></figcaption>
</figure>
<figure>
  <img src="/images/wrist-3d-check.png" class="rounded border" />
  <figcaption class="mt-1">3D check from depth</figcaption>
</figure>
<figure>
  <img src="/images/fusion-2d3d.png" class="rounded border" />
  <figcaption class="mt-1">2D + 3D fusion</figcaption>
</figure>
</div>

<!--
Screenshots from our wrist-alignment web UI (simulated camera).
Left: white = tool now, orange = after stage 1, cyan = after stage 2.
Middle: table plane, brick box, camera frustum and TCP after each stage, from depth only.
Right: brick edges in the 2D image refine the depth estimate's yaw and centre.
-->

---

# 6 · Pick and lift

<PipelineSteps :active="6" />

<RobotCell phase="lift" height="390px" />

<!--
Vacuum on, settle, check the output really changed.
Lift straight up by exactly the distance it went down, no rotation, then up to travel height.
A safety stop ends the sequence without further motion.
-->

---

# 7 · MoveIt finds a safe path

<PipelineSteps :active="7" />

<div class="grid grid-cols-2 gap-4">
<RobotCell phase="path" height="390px" />
<div class="relative h-[390px] rounded-lg overflow-hidden" style="background:#f3f5f9; border:1px solid #d5dcea">
  <video src="/videos/twin-live-4x.mp4" poster="/videos/twin-live-poster.jpg" autoplay muted loop playsinline controls class="w-full h-full" style="object-fit:contain"></video>
  <span class="absolute top-2 right-2 text-xs font-bold text-white px-2 py-1 rounded" style="background:#183E87">Live twin · 4×</span>
</div>
</div>

<!--
OMPL plans; every plan is checked before it runs: flange waypoints under the ceiling, end posture (joints 3-5 not below the flange).
Up to 20 plan requests; first plan with tilt ≤ 10° runs, otherwise the flattest under the ceiling. Rejected plans never execute.
The tool only turns about Z, to the slot's herringbone yaw.
Right: screen recording of Camera2DigitalTwin during the run (calibrate the bed, then the layout overview updates as bricks are laid: 3/15 → 4/15), 4× speed.
-->

---

# 7 · Place on the herringbone

<PipelineSteps :active="7" />

<RobotCell phase="place" height="390px" />

<!--
Above the slot at its yaw (0° or 90°). Straight down, vacuum off, straight up.
The fixed cameras capture and evaluate again; the slot turns green only when depth confirms it, and the scheduler queues the next one.
-->

---

# Pick and place on the real M1013

<PipelineSteps :active="7" />

<div class="relative">
  <video src="/videos/pick-place-4x.mp4" poster="/videos/pick-place-poster.jpg" autoplay muted loop playsinline controls class="w-full rounded-lg" style="max-height:390px; background:#142C57; object-fit:contain"></video>
  <span class="speed">4× speed</span>
</div>

<style>
.speed { position: absolute; top: 10px; right: 12px; background: #183E87; color: #fff; font-size: 13px; font-weight: 700; padding: 4px 10px; border-radius: 4px; }
</style>

<!--
Real hardware at the hackathon: Doosan M1013 with the suction tool, picking and placing pavers. Played at 4× speed (about 3 min 50 s of footage in 57 s).
-->

---

# Task list and status

<div class="banner"><b>Every part works on its own.</b> Joining them into one smooth, hands-off loop is still in progress.</div>

<div class="grid grid-cols-3 gap-5 text-sm status">
<div>

### <span class="dot done"></span>Parts done

- Digital twin: capture, calibrate, evaluate layout
- Herringbone plan (15 slots) + laying order
- Wrist camera alignment (74 offline tests, first real capture)
- MoveIt travel with safety checks and replanning
- Touch-down, vacuum pick and place on the real M1013
- Status WebSocket: pickup + placement targets
- Motion panel with 3D view, M1013 simulator

</div>
<div>

### <span class="dot wip"></span>Integration in progress

- Robot reads the WebSocket and runs the full loop
- `trial_bed` → robot base transform on the real cell
- Measured wrist calibration and TCP
- Hand-offs without operator steps

</div>
<div>

### <span class="dot todo"></span>Next

- End-to-end run, brick after brick
- Re-check after each placement feeds the scheduler
- Positioning quality score per brick
- Retrain YOLO on real captures

</div>
</div>

<style>
.banner { background: #E8EEF8; border-left: 6px solid #183E87; border-radius: 6px; padding: 10px 16px; margin: -4px 0 16px; font-size: 16px; color: #142C57; }
.status h3 { font-size: 15px; margin-bottom: 8px; }
.status li { margin: 2px 0; line-height: 1.35; }
.dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 6px; }
.dot { border-radius: 2px !important; width: 18px !important; height: 9px !important; }
.dot.done { background: #183E87; } .dot.wip { background: #4779CC; } .dot.todo { background: #c9d3e3; }
</style>

---
layout: center
class: text-center
---

<div class="no-mark">

# Thank you

<img src="/logos/delft-robotics-bricks.svg" class="h-28 mx-auto mt-6" alt="Delft Robotics" />

<div class="mt-4 text-lg font-semibold" style="color:#183E87">Built to pick. Made to pave.</div>

</div>
