"use strict";

const observedOutline = {empty: "#82a6be", pending: "#a1b5e3", review: "#edc493", unknown: "#edc493",
  misplaced: "#f18484", blocked: "#f18484", round_review: "#ffb158", manual_placing_needed: "#81cec9"};
const solidColors = {
  placed: ["#52ce9d", "#368669", "#2a6855"],
  unassigned: ["#c395e0", "#8c63aa", "#694985"],
};
const scheduleColors = {next_up: "#8cdbf5", in_transit: "#508ce9"};

class TwinOverlay {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.plan = null;
    this.stateKey = "";
    this.observations = new Map();
    this.steps = new Map();
    this.scheduleColors = new Map();
    this.scheduleKey = "";
    this.unassigned = [];
    this.roundObstacles = [];
    this.showPlan = true;
    this.showObserved = true;
    this.showAxes = true;
    this.selectedSlot = "";
    this.referenceSlots = new Set();
    this.hitBoxes = [];
    this.drag = null;
    this.queued = false;
    this.reset();
    new ResizeObserver(() => this.requestDraw()).observe(canvas);
    canvas.addEventListener("pointerdown", event => {
      if (!event.isPrimary || event.button !== 0) return;
      this.drag = {x: event.clientX, y: event.clientY, moved: false};
      canvas.setPointerCapture(event.pointerId);
    });
    canvas.addEventListener("pointermove", event => {
      if (!this.drag || !event.isPrimary) return;
      const dx = event.clientX - this.drag.x, dy = event.clientY - this.drag.y;
      if (!this.drag.moved && Math.hypot(dx, dy) < 4) return;
      this.orbit(dx, dy);
      this.drag = {x: event.clientX, y: event.clientY, moved: true};
    });
    canvas.addEventListener("pointerup", event => {
      if (event.isPrimary && this.drag && !this.drag.moved) {
        const rect = canvas.getBoundingClientRect();
        this.pick(event.clientX - rect.left, event.clientY - rect.top);
      }
      this.drag = null;
    });
    for (const type of ["pointercancel", "lostpointercapture"]) {
      canvas.addEventListener(type, () => { this.drag = null; });
    }
    canvas.addEventListener("wheel", event => {
      event.preventDefault();
      this.changeZoom(Math.exp(-event.deltaY * 0.001));
    }, {passive: false});
    canvas.addEventListener("keydown", event => {
      const arrows = {ArrowLeft: [-20, 0], ArrowRight: [20, 0], ArrowUp: [0, -20], ArrowDown: [0, 20]};
      if (arrows[event.key]) this.orbit(...arrows[event.key]);
      else if (event.key === "+" || event.key === "=") this.changeZoom(1.15);
      else if (event.key === "-") this.changeZoom(1 / 1.15);
      else return;
      event.preventDefault();
    });
  }

  setSelected(id) {
    if (id === this.selectedSlot) return;
    this.selectedSlot = id;
    this.requestDraw();
  }

  setReferences(ids) {
    if (ids.length === this.referenceSlots.size && ids.every(id => this.referenceSlots.has(id))) return;
    this.referenceSlots = new Set(ids);
    this.requestDraw();
  }

  pick(x, y) {
    for (let i = this.hitBoxes.length - 1; i >= 0; i--) {
      const {id, vertices} = this.hitBoxes[i];
      const sides = vertices.map(([ax, ay], j) => {
        const [bx, by] = vertices[(j + 1) % vertices.length];
        return (bx - ax) * (y - ay) - (by - ay) * (x - ax);
      });
      if (sides.every(value => value >= 0) || sides.every(value => value <= 0)) {
        if (id !== null) this.onSelect?.(id, {x, y});
        return;
      }
    }
  }

  orbit(dx, dy) {
    this.yaw += dx * 0.008;
    this.elevation = Math.max(0.08, Math.min(Math.PI / 2, this.elevation - dy * 0.008));
    this.requestDraw();
  }

  changeZoom(factor) {
    this.zoom = Math.max(0.5, Math.min(4, this.zoom * factor));
    this.requestDraw();
  }

  reset() {
    this.yaw = -0.38;
    this.elevation = 0.85;
    this.zoom = 1;
    this.requestDraw();
  }

  top() {
    this.yaw = 0;
    this.elevation = Math.PI / 2;
    this.zoom = 1;
    this.requestDraw();
  }

  setScene(plan, observed, unassigned = [], roundObstacles = []) {
    const states = new Map(observed.map(slot => [slot.id, slot.state]));
    const key = JSON.stringify([Array.from(states), unassigned, roundObstacles]);
    if (this.plan === plan && this.stateKey === key) return;
    this.plan = plan;
    this.stateKey = key;
    this.observations = states;
    this.steps = new Map((plan?.placement_sequence ?? plan?.slots.map(slot => slot.id) ?? [])
      .map((id, index) => [id, index + 1]));
    this.unassigned = unassigned;
    this.roundObstacles = roundObstacles;
    this.requestDraw();
  }

  setSchedule(slots) {
    const colors = slots.filter(slot => scheduleColors[slot.status])
      .map(slot => [slot.id, scheduleColors[slot.status]]);
    const key = JSON.stringify(colors);
    if (key === this.scheduleKey) return;
    this.scheduleKey = key;
    this.scheduleColors = new Map(colors);
    this.requestDraw();
  }

  requestDraw() {
    if (this.queued) return;
    this.queued = true;
    requestAnimationFrame(() => {
      this.queued = false;
      this.draw();
    });
  }

  drawAxes(project, bedX, bedY) {
    const {ctx} = this;
    const label = (text, point, color) => {
      ctx.strokeStyle = "#101519";
      ctx.lineWidth = 3;
      ctx.strokeText(text, ...point);
      ctx.fillStyle = color;
      ctx.fillText(text, ...point);
    };
    ctx.save();
    ctx.font = "11px system-ui, sans-serif";
    ctx.textBaseline = "middle";
    ctx.textAlign = "center";
    for (const [length, axis, color] of [[bedX, 0, "#f4ab9c"], [bedY, 1, "#aee2b3"]]) {
      const position = value => project(axis === 0 ? [value, 0, 0] : [0, value, 0]);
      const tickLabel = value => project(axis === 0 ? [value, -0.029, 0] : [-0.038, value, 0]);
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(...position(0));
      ctx.lineTo(...position(length));
      ctx.stroke();
      for (let mark = 0.1; mark < length - 0.025; mark += 0.1) {
        label(Math.round(mark * 1000).toString(), tickLabel(mark), color);
      }
      label(axis === 0 ? "X (mm)" : "Y (mm)", tickLabel(length), color);
    }
    label("0", project([-0.025, -0.025, 0]), "#e8dbaf");
    ctx.restore();
  }

  drawLabels(project, boxes) {
    const {ctx} = this;
    ctx.save();
    ctx.textBaseline = "middle";
    ctx.textAlign = "center";
    const painted = [];
    const frontToBack = boxes.slice().reverse();
    for (const box of [...frontToBack.filter(box => !box.loose), ...frontToBack.filter(box => box.loose)]) {
      const observed = this.showObserved && (solidColors[box.state] || observedOutline[box.state]);
      if (!box.loose && !this.showPlan && !observed) continue;
      const texts = box.loose ? ["Unassigned"] : [box.id, `#${this.steps.get(box.id)}`];
      const [px, py] = project([...box.center, box.top[0][2]]);
      const vertices = box.top.map(project);
      const spread = axis => Math.max(...vertices.map(p => p[axis])) - Math.min(...vertices.map(p => p[axis]));
      const fontSize = Math.min(11, Math.max(7, Math.floor(spread(0) / 3.5)));
      ctx.font = `600 ${fontSize}px system-ui, sans-serif`;
      const half = Math.max(...texts.map(text => ctx.measureText(text).width)) / 2 + 2;
      if (spread(0) < 2 * half - 4 || spread(1) < fontSize + 2) continue;
      if (painted.some(other => Math.abs(other.y - py) < (texts.length + other.lines) * 5
          && Math.abs(other.x - px) < other.half + half)) continue;
      texts.forEach((text, i) => {
        const y = py + (i - (texts.length - 1) / 2) * (fontSize + 1);
        ctx.lineWidth = 3;
        ctx.strokeStyle = "#101519";
        ctx.strokeText(text, px, y);
        ctx.fillStyle = (i === 1 && this.scheduleColors.get(box.id)) || "#e5eeee";
        ctx.fillText(text, px, y);
      });
      painted.push({x: px, y: py, half, lines: texts.length});
    }
    ctx.restore();
  }

  draw() {
    const {canvas, ctx, plan} = this;
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (!width || !height) return;
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const pixelWidth = Math.round(width * ratio), pixelHeight = Math.round(height * ratio);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    this.hitBoxes = [];
    if (!plan) return;

    const [bedX, bedY] = plan.size_m;
    const loose = this.showObserved ? this.unassigned.map(brick => {
      const [x, y] = brick.center_xy_m, [hx, hy] = brick.size_xy_m.map(size => size / 2);
      const angle = brick.yaw_deg * Math.PI / 180, c = Math.cos(angle), s = Math.sin(angle);
      const xy = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]
        .map(([a, b]) => [x + c * a - s * b, y + s * a + c * b]);
      return {id: brick.id, center: [x, y], base: xy.map(point => [...point, 0]),
        top: xy.map(point => [...point, brick.height_m]), state: "unassigned", loose: true, angle};
    }) : [];
    const looseCorners = loose.flatMap(brick => brick.base);
    const minX = Math.min(0, ...looseCorners.map(point => point[0]));
    const maxX = Math.max(bedX, ...looseCorners.map(point => point[0]));
    const minY = Math.min(0, ...looseCorners.map(point => point[1]));
    const maxY = Math.max(bedY, ...looseCorners.map(point => point[1]));
    const centerX = (minX + maxX) / 2, centerY = (minY + maxY) / 2;
    const centerZ = Math.max(0, ...plan.slots.map(slot => slot.height_m), ...loose.map(brick => brick.top[0][2])) / 2;
    const scale = Math.min(width, height) * this.zoom / (Math.hypot(maxX - minX, maxY - minY) + 0.12);
    const c = Math.cos(this.yaw), s = Math.sin(this.yaw);
    const sinElevation = Math.sin(this.elevation), cosElevation = Math.cos(this.elevation);
    const project = ([x, y, z]) => {
      const dx = x - centerX, dy = y - centerY;
      return [
        width / 2 + scale * (c * dx - s * dy),
        height / 2 - scale * ((s * dx + c * dy) * sinElevation + (z - centerZ) * cosElevation),
      ];
    };
    const path = (vertices, close = true) => {
      ctx.beginPath();
      ctx.moveTo(...project(vertices[0]));
      for (const vertex of vertices.slice(1)) ctx.lineTo(...project(vertex));
      if (close) ctx.closePath();
    };
    const boxes = plan.slots.map(slot => {
      const [x0, y0, x1, y1] = slot.bounds_m;
      const base = [[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0]];
      const top = base.map(([x, y]) => [x, y, slot.height_m]);
      return {id: slot.id, base, top, center: [(x0 + x1) / 2, (y0 + y1) / 2],
        state: this.observations.get(slot.id), angle: 0};
    }).concat(loose);
    const depth = box => box.top[0][2] / 2 * sinElevation
      - (s * box.center[0] + c * box.center[1]) * cosElevation;
    boxes.sort((a, b) => depth(a) - depth(b));

    path([[0, 0, 0], [bedX, 0, 0], [bedX, bedY, 0], [0, bedY, 0]]);
    ctx.fillStyle = "#1c272c";
    ctx.fill();
    ctx.strokeStyle = "#5a6c73";
    ctx.lineWidth = 1.5;
    ctx.stroke();

    for (const box of boxes) {
      const {id, base, top, state, angle} = box;
      const colors = this.showObserved && solidColors[state];
      if (colors) {
        ctx.strokeStyle = colors[2];
        ctx.lineWidth = 1;
        const sideFaces = [Math.cos(this.yaw + angle) >= 0 ? 0 : 2, Math.sin(this.yaw + angle) >= 0 ? 3 : 1];
        sideFaces.forEach((index, i) => {
          const next = (index + 1) % 4;
          const face = [base[index], base[next], top[next], top[index]];
          if (box.loose && cosElevation > 0.001) this.hitBoxes.push({id: null, vertices: face.map(project)});
          path(face);
          ctx.fillStyle = colors[i + 1];
          ctx.fill();
          ctx.stroke();
        });
        path(top);
        ctx.fillStyle = colors[0];
        ctx.fill();
        ctx.stroke();
      } else if (this.showPlan || (this.showObserved && observedOutline[state])) {
        const color = this.showObserved && observedOutline[state];
        ctx.strokeStyle = color || "#9bb0b7";
        ctx.lineWidth = color ? 1.6 : 1;
        ctx.setLineDash([4, 3]);
        for (let index = 0; index < 4; index++) {
          path([base[index], top[index]], false);
          ctx.stroke();
        }
        path(top);
        ctx.stroke();
        ctx.setLineDash([]);
      }
      if (colors || this.showPlan || (this.showObserved && observedOutline[state])) {
        this.hitBoxes.push({id: box.loose ? null : id, vertices: top.map(project)});
      }
      if (id === this.selectedSlot || this.referenceSlots.has(id)) {
        path(top);
        ctx.strokeStyle = "#78d9f2";
        ctx.lineWidth = 2.5;
        ctx.stroke();
      }
    }

    if (this.showObserved) {
      for (const item of this.roundObstacles) {
        const [x, y] = item.center_xy_m, r = item.radius_m;
        path(Array.from({length: 48}, (_, index) => {
          const angle = index / 48 * 2 * Math.PI;
          return [x + r * Math.cos(angle), y + r * Math.sin(angle), 0];
        }));
        ctx.strokeStyle = item.confirmed ? "#81cec9" : "#ffb158";
        ctx.lineWidth = 2.5;
        ctx.setLineDash(item.confirmed ? [] : [5, 4]);
        ctx.stroke();
      }
      ctx.setLineDash([]);
    }

    ctx.fillStyle = "#e8dbaf";
    ctx.beginPath();
    ctx.arc(...project([0, 0, 0]), 3, 0, 2 * Math.PI);
    ctx.fill();
    if (this.showAxes) this.drawAxes(project, bedX, bedY);
    this.drawLabels(project, boxes);
  }
}
