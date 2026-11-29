"use strict";

const observedOutline = {empty: "#82a6be", pending: "#a1b5e3", review: "#ed9e53", unknown: "#ed9e53"};

class TwinOverlay {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.plan = null;
    this.stateKey = "";
    this.observations = new Map();
    this.showPlan = true;
    this.showObserved = true;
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
        this.onSelect?.(id);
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

  setScene(plan, slots) {
    const key = slots.map(slot => `${slot.id}:${slot.state}`).join("|");
    if (this.plan === plan && this.stateKey === key) return;
    this.plan = plan;
    this.stateKey = key;
    this.observations = new Map(slots.map(slot => [slot.id, slot.state]));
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
    const centerZ = Math.max(0, ...plan.slots.map(slot => slot.height_m)) / 2;
    const scale = Math.min(width, height) * this.zoom / (Math.hypot(bedX, bedY) + 0.12);
    const c = Math.cos(this.yaw), s = Math.sin(this.yaw);
    const sinElevation = Math.sin(this.elevation), cosElevation = Math.cos(this.elevation);
    const project = ([x, y, z]) => {
      const dx = x - bedX / 2, dy = y - bedY / 2;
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
      const viewDepth = slot.height_m / 2 * sinElevation
        - (s * (x0 + x1) / 2 + c * (y0 + y1) / 2) * cosElevation;
      return {id: slot.id, base, top, viewDepth, state: this.observations.get(slot.id)};
    }).sort((a, b) => a.viewDepth - b.viewDepth);

    path([[0, 0, 0], [bedX, 0, 0], [bedX, bedY, 0], [0, bedY, 0]]);
    ctx.fillStyle = "#1c272c";
    ctx.fill();
    ctx.strokeStyle = "#5a6c73";
    ctx.lineWidth = 1.5;
    ctx.stroke();

    for (const {id, base, top, state} of boxes) {
      this.hitBoxes.push({id, vertices: top.map(project)});
      if (this.showObserved && state === "placed") {
        ctx.strokeStyle = "#295e4c";
        ctx.lineWidth = 1;
        const sideFaces = [c >= 0 ? 0 : 2, s >= 0 ? 3 : 1];
        sideFaces.forEach((index, i) => {
          const next = (index + 1) % 4;
          path([base[index], base[next], top[next], top[index]]);
          ctx.fillStyle = i === 0 ? "#368669" : "#2a6855";
          ctx.fill();
          ctx.stroke();
        });
        path(top);
        ctx.fillStyle = "#52ce9d";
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
      if (id === this.selectedSlot || this.referenceSlots.has(id)) {
        path(top);
        ctx.fillStyle = "#56c5e03c";
        ctx.fill();
        ctx.strokeStyle = "#78d9f2";
        ctx.lineWidth = 2.5;
        ctx.stroke();
      }
    }

    ctx.fillStyle = "#e8dbaf";
    ctx.beginPath();
    ctx.arc(...project([0, 0, 0]), 3, 0, 2 * Math.PI);
    ctx.fill();
  }
}
