"use strict";

const ui = Object.fromEntries([
  "connectionBadge", "connectionLabel", "deviceName", "deviceAddress", "firmware",
  "activePort", "activeKind", "fps", "frameAge", "pointCount", "portTabs",
  "pauseButton", "resetViewButton", "notice", "cloudCard", "cloudEmpty",
  "cameraCard", "amplitudeCard", "distanceCard", "cameraFeed", "amplitudeFeed",
  "distanceFeed", "lastFrame", "pointCloud"
].map((id) => [id, document.getElementById(id)]));

const workspace = document.querySelector(".workspace");
const state = {
  selectedPort: null,
  selectedKind: null,
  streams: [],
  paused: false,
  frameRequestActive: false,
  lastSequence: null,
  lastStatusAt: 0,
};

function decodeBase64(value) {
  const binary = atob(value);
  const bytes = new Uint8Array(binary.length);
  for (let index = 0; index < binary.length; index += 1) {
    bytes[index] = binary.charCodeAt(index);
  }
  return bytes;
}

function setConnection(mode, label) {
  ui.connectionBadge.className = `connection ${mode}`;
  ui.connectionLabel.textContent = label;
}

function showNotice(message) {
  ui.notice.hidden = !message;
  ui.notice.textContent = message || "";
}

function formatAge(ageMs) {
  if (ageMs === null || ageMs === undefined) return "No frame";
  if (ageMs < 1000) return `${Math.round(ageMs)} ms old`;
  return `${(ageMs / 1000).toFixed(1)} s old`;
}

function streamFor(portName) {
  return state.streams.find((stream) => stream.port === portName);
}

function publishStreams() {
  document.dispatchEvent(new CustomEvent("brickvision:streams", {
    detail: { streams: state.streams, selectedPort: state.selectedPort },
  }));
}

function renderTabs() {
  ui.portTabs.replaceChildren();
  for (const stream of state.streams) {
    const button = document.createElement("button");
    button.type = "button";
    button.className = "port-tab";
    button.setAttribute("role", "tab");
    button.setAttribute("aria-selected", String(stream.port === state.selectedPort));
    if (stream.port === state.selectedPort) button.classList.add("selected");
    if (stream.error) button.classList.add("error");

    const name = document.createElement("span");
    name.textContent = stream.port;
    const kind = document.createElement("span");
    kind.className = "port-kind";
    kind.textContent = stream.kind;
    button.append(name, kind);
    button.title = stream.error || `PCIC TCP ${stream.pcic_port}`;
    button.addEventListener("click", () => selectPort(stream.port));
    ui.portTabs.append(button);
  }
}

function configurePanels(kind) {
  const is3d = kind === "3D";
  workspace.classList.toggle("two-d", !is3d);
  ui.cloudCard.hidden = !is3d;
  ui.cameraCard.hidden = is3d;
  ui.amplitudeCard.hidden = !is3d;
  ui.distanceCard.hidden = !is3d;
  ui.resetViewButton.disabled = !is3d;
}

function selectPort(portName) {
  const stream = streamFor(portName);
  if (!stream) return;
  state.selectedPort = stream.port;
  state.selectedKind = stream.kind;
  state.lastSequence = null;
  ui.activePort.textContent = stream.port;
  ui.activeKind.textContent = `${stream.kind} · TCP ${stream.pcic_port}`;
  ui.pointCount.textContent = stream.kind === "3D" ? "—" : "n/a";
  ui.cameraFeed.removeAttribute("src");
  ui.amplitudeFeed.removeAttribute("src");
  ui.distanceFeed.removeAttribute("src");
  renderer.clear();
  showNotice(stream.error || "");
  configurePanels(stream.kind);
  renderTabs();
  updateStreamReadout();
  publishStreams();
  if (!state.paused) requestFrame();
}

function updateStreamReadout() {
  const stream = streamFor(state.selectedPort);
  if (!stream) return;
  ui.fps.textContent = stream.fps ? stream.fps.toFixed(1) : "—";
  ui.frameAge.textContent = formatAge(stream.age_ms);
  if (stream.error) showNotice(`${stream.port}: ${stream.error}`);
}

async function requestStatus() {
  try {
    const response = await fetch("/api/status", { cache: "no-store" });
    if (!response.ok) throw new Error(`status request failed (${response.status})`);
    const status = await response.json();
    state.lastStatusAt = Date.now();
    state.streams = status.streams || [];
    ui.deviceName.textContent = status.device_type || "O3R";
    ui.deviceAddress.textContent = status.ip || "—";
    ui.firmware.textContent = status.firmware || "—";
    if (status.connected) {
      setConnection("online", "OVP connected");
    } else if (status.connection_error) {
      setConnection("error", "OVP unavailable");
      showNotice(status.connection_error);
    } else {
      setConnection("pending", "Connecting to OVP");
    }

    if (!state.selectedPort || !streamFor(state.selectedPort)) {
      const preferred = state.streams.find((stream) => stream.kind === "3D" && !stream.error)
        || state.streams.find((stream) => !stream.error)
        || state.streams[0];
      if (preferred) selectPort(preferred.port);
      else publishStreams();
    } else {
      renderTabs();
      updateStreamReadout();
      publishStreams();
    }
    if (status.connected && !state.streams.length) {
      showNotice("The OVP reports no 2D or 3D camera streams.");
    }
  } catch (error) {
    setConnection("error", "UI disconnected");
    showNotice(`Cannot reach the Brick Vision service: ${error.message}`);
  }
}

async function requestFrame() {
  if (state.paused || state.frameRequestActive || !state.selectedPort) return;
  state.frameRequestActive = true;
  const requestedPort = state.selectedPort;
  try {
    const query = new URLSearchParams({ port: requestedPort });
    if (state.lastSequence !== null) query.set("after", state.lastSequence);
    const response = await fetch(`/api/frame?${query}`, {
      cache: "no-store",
      signal: AbortSignal.timeout(6000),
    });
    if (response.status === 204) return;
    const payload = await response.json();
    if (!response.ok) throw new Error(payload.error || `frame request failed (${response.status})`);
    if (requestedPort !== state.selectedPort || state.paused) return;

    showNotice("");
    ui.fps.textContent = payload.fps ? payload.fps.toFixed(1) : "—";
    ui.lastFrame.textContent = `Frame ${payload.sequence.toLocaleString()} · ${new Date(payload.received_at).toLocaleTimeString()}`;

    if (payload.kind === "3D") {
      const pointBytes = decodeBase64(payload.points_f32_b64);
      const intensity = decodeBase64(payload.intensity_u8_b64);
      const points = new Float32Array(pointBytes.buffer, pointBytes.byteOffset, pointBytes.byteLength / 4);
      renderer.setData(points, intensity);
      ui.pointCount.textContent = payload.point_count.toLocaleString();
      ui.amplitudeFeed.src = payload.amplitude_image;
      ui.distanceFeed.src = payload.distance_image;
    } else {
      ui.cameraFeed.src = payload.image;
      ui.pointCount.textContent = "n/a";
    }
    state.lastSequence = payload.sequence;
  } catch (error) {
    if (requestedPort === state.selectedPort) showNotice(`${requestedPort}: ${error.message}`);
  } finally {
    state.frameRequestActive = false;
  }
}

class PointCloudRenderer {
  constructor(canvas, emptyState) {
    this.canvas = canvas;
    this.context = canvas.getContext("2d", { alpha: false });
    this.emptyState = emptyState;
    this.points = null;
    this.intensity = null;
    this.corners = [];
    this.yaw = 0.38;
    this.pitch = -0.25;
    this.zoom = 1;
    this.drag = null;
    this.palette = [
      "#42d2cf", "#50d5b1", "#6fd291", "#93cc6b", "#b9c651", "#d9c047",
      "#efb442", "#f69d3d", "#f2873b", "#ed703e", "#e85b45", "#d94b52"
    ];
    this.bindEvents();
    new ResizeObserver(() => this.render()).observe(canvas.parentElement);
  }

  bindEvents() {
    this.canvas.addEventListener("pointerdown", (event) => {
      this.drag = { x: event.clientX, y: event.clientY, yaw: this.yaw, pitch: this.pitch };
      this.canvas.setPointerCapture(event.pointerId);
      this.canvas.classList.add("dragging");
    });
    this.canvas.addEventListener("pointermove", (event) => {
      if (!this.drag) return;
      this.yaw = this.drag.yaw + (event.clientX - this.drag.x) * 0.008;
      this.pitch = Math.max(-1.5, Math.min(1.5, this.drag.pitch + (event.clientY - this.drag.y) * 0.008));
      this.render();
    });
    const stopDrag = () => {
      this.drag = null;
      this.canvas.classList.remove("dragging");
    };
    this.canvas.addEventListener("pointerup", stopDrag);
    this.canvas.addEventListener("pointercancel", stopDrag);
    this.canvas.addEventListener("wheel", (event) => {
      event.preventDefault();
      this.zoom = Math.max(.25, Math.min(8, this.zoom * Math.exp(-event.deltaY * .001)));
      this.render();
    }, { passive: false });
  }

  reset() {
    this.yaw = 0.38;
    this.pitch = -0.25;
    this.zoom = 1;
    this.render();
  }

  clear() {
    this.points = null;
    this.intensity = null;
    this.corners = [];
    this.render();
  }

  setData(points, intensity, corners = []) {
    this.points = points;
    this.intensity = intensity;
    this.corners = corners;
    this.emptyState.classList.toggle("hidden", points.length >= 3);
    this.render();
  }

  resize() {
    const ratio = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(1, Math.round(this.canvas.clientWidth * ratio));
    const height = Math.max(1, Math.round(this.canvas.clientHeight * ratio));
    if (this.canvas.width !== width || this.canvas.height !== height) {
      this.canvas.width = width;
      this.canvas.height = height;
    }
    return { width, height, ratio };
  }

  render() {
    const { width, height, ratio } = this.resize();
    const context = this.context;
    context.fillStyle = "#0a0e12";
    context.fillRect(0, 0, width, height);
    if (!this.points || this.points.length < 3) {
      this.emptyState.classList.remove("hidden");
      return;
    }

    const count = Math.floor(this.points.length / 3);
    let centerX = 0;
    let centerY = 0;
    let centerZ = 0;
    for (let index = 0; index < count; index += 1) {
      centerX += this.points[index * 3];
      centerY += this.points[index * 3 + 1];
      centerZ += this.points[index * 3 + 2];
    }
    centerX /= count;
    centerY /= count;
    centerZ /= count;

    const cosYaw = Math.cos(this.yaw);
    const sinYaw = Math.sin(this.yaw);
    const cosPitch = Math.cos(this.pitch);
    const sinPitch = Math.sin(this.pitch);
    const transformed = new Float32Array(count * 3);
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let minZ = Infinity;
    let maxZ = -Infinity;

    for (let index = 0; index < count; index += 1) {
      const x = this.points[index * 3] - centerX;
      const y = this.points[index * 3 + 1] - centerY;
      const z = this.points[index * 3 + 2] - centerZ;
      const rotatedX = cosYaw * x + sinYaw * z;
      const yawZ = -sinYaw * x + cosYaw * z;
      const rotatedY = cosPitch * y - sinPitch * yawZ;
      const rotatedZ = sinPitch * y + cosPitch * yawZ;
      transformed[index * 3] = rotatedX;
      transformed[index * 3 + 1] = rotatedY;
      transformed[index * 3 + 2] = rotatedZ;
      minX = Math.min(minX, rotatedX);
      maxX = Math.max(maxX, rotatedX);
      minY = Math.min(minY, rotatedY);
      maxY = Math.max(maxY, rotatedY);
      minZ = Math.min(minZ, rotatedZ);
      maxZ = Math.max(maxZ, rotatedZ);
    }

    const rangeX = Math.max(maxX - minX, 1e-6);
    const rangeY = Math.max(maxY - minY, 1e-6);
    const rangeZ = Math.max(maxZ - minZ, 1e-6);
    const scale = Math.min(width / (rangeX * 1.18), height / (rangeY * 1.18)) * this.zoom;
    const pointSize = Math.max(1.2 * ratio, Math.min(3.2 * ratio, scale * Math.max(rangeX, rangeY) / 520));
    const paths = this.palette.map(() => new Path2D());

    for (let index = 0; index < count; index += 1) {
      const x = width / 2 + transformed[index * 3] * scale;
      const y = height / 2 - transformed[index * 3 + 1] * scale;
      if (x < 0 || x > width || y < 0 || y > height) continue;
      const depth = (transformed[index * 3 + 2] - minZ) / rangeZ;
      const bucket = Math.min(this.palette.length - 1, Math.max(0, Math.floor(depth * this.palette.length)));
      paths[bucket].rect(x, y, pointSize, pointSize);
    }

    context.globalAlpha = .9;
    paths.forEach((path, index) => {
      context.fillStyle = this.palette[index];
      context.fill(path);
    });
    context.globalAlpha = 1;

    if (this.corners.length === 4) {
      context.beginPath();
      for (const [index, corner] of this.corners.entries()) {
        const x = corner[0] - centerX;
        const y = corner[1] - centerY;
        const z = corner[2] - centerZ;
        const rotatedX = cosYaw * x + sinYaw * z;
        const rotatedY = cosPitch * y - sinPitch * (-sinYaw * x + cosYaw * z);
        const screenX = width / 2 + rotatedX * scale;
        const screenY = height / 2 - rotatedY * scale;
        if (index === 0) context.moveTo(screenX, screenY);
        else context.lineTo(screenX, screenY);
      }
      context.closePath();
      context.fillStyle = "rgba(137, 247, 198, .16)";
      context.fill();
      context.strokeStyle = "#89f7c6";
      context.lineWidth = 3 * ratio;
      context.lineJoin = "round";
      context.stroke();
    }
  }
}

const renderer = new PointCloudRenderer(ui.pointCloud, ui.cloudEmpty);

ui.pauseButton.addEventListener("click", () => {
  state.paused = !state.paused;
  ui.pauseButton.textContent = state.paused ? "Resume" : "Pause";
  ui.pauseButton.classList.toggle("active", state.paused);
  if (!state.paused) requestFrame();
});
ui.resetViewButton.addEventListener("click", () => renderer.reset());

configurePanels("3D");
requestStatus();
setInterval(requestStatus, 2000);
setInterval(requestFrame, 250);
