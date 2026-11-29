# Pipeline presentation (Slidev)

Team Delft Robotics deck for the CTRL Hackathon: the problem, the seven pipeline steps
(assess → plan → target → go to pick → wrist align → pick & lift → travel & place) and the task status.

## Run

```bash
cd presentation
npm install
npm run dev        # opens http://localhost:3030
```

`npm run build` writes a static site to `dist/`. `npm run export` makes a PDF (needs `playwright-chromium`).

## What is where

- `slides.md`: all slides.
- `components/TwinBed.vue`: 3D trial bed in the style of Camera2DigitalTwin's dashboard (assess / plan / target).
- `components/RobotCell.vue`: animated M1013 work cell in the style of the motion panel 3D view (pick, wrist alignment, lift, MoveIt travel, place).
- `components/m1013.ts`: M1013 forward kinematics from the URDF (ported from `motion_gui/m1013_fk.py`) and a small IK for the animation.
- `components/plan.ts`: the 15-slot herringbone crop, generated from `Camera2DigitalTwin/camera2digitaltwin/plan.py`.
- `public/images/`: screenshots from the wrist alignment UI.
- `public/logos/`: Delft Robotics logos from `work/team-branding/`.

In the 3D views: drag to orbit, scroll to zoom.
Speaker notes hold the details for each slide (press P in the dev server for presenter mode).

## Publish to GitHub Pages

```bash
npm run build:pages
```

This builds the deck into `../Public presentation/` with the Pages base path, so you can open it at
https://shangwjen.github.io/robotics-hackathon-delft-robotics/Public%20presentation/
once Pages is turned on for `main` / root (Settings → Pages). The deck uses hash routing, so links such as `#/6` work on Pages.
