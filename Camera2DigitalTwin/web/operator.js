"use strict";

const byId = id => document.getElementById(id);
const pages = ["welcome", "calibration", "overview"];
const steps = [...document.querySelectorAll("[data-step]")];
const resetDialog = byId("resetDialog");
const slotDialog = byId("slotDialog");
const roundDialog = byId("roundDialog");
const referenceImage = byId("referenceImage");
const cross = document.querySelector(".keyboard-cross");
const refs = new Map();
const labels = {
  placed: ["Placed", "good"], empty: ["Empty", "idle"], unchecked: ["Unchecked", "idle"],
  next_up: ["Next up", "next"], in_transit: ["In transit", "active"],
  review: ["Needs review", "review"], unknown: ["Needs review", "review"],
  blocked: ["Overlapping brick", "alert"], misplaced: ["Misplaced", "alert"],
  round_review: ["Review round feature", "round"], manual_placing_needed: ["Manual placing needed", "manual"],
};

let plan, status = {}, step = 0, selected = "", cursor = [0.5, 0.5];
let page = "", busy = false, generation = 0, notice = null, liveOverview = false;
let sequenceKey = "", selectedDetail = null;
let selectedRound = null;
const beds = new Map();
const workflow = () => status.workflow || {};
const capture = () => workflow().capture;
const hasDepth = () => capture()?.preview_views?.includes("depth");
const slotName = (id, index) => `Step ${index + 1}, ${id}`;
const mm = values => values.map(value => `${Math.round(value * 1000)}`).join(" / ");
const brickName = kind => kind === "square" ? "Square brick" : "Long brick";
const roundDescription = item => `${item.kind === "opening" ? "Round opening" : "Raised round feature"} · Ø ${Math.round(item.radius_m * 2000)} mm`;
const roundZones = () => workflow().round_obstacles || {pending: [], confirmed: []};

function node(tag, text, className) {
  const element = document.createElement(tag);
  if (text) element.textContent = text;
  if (className) element.className = className;
  return element;
}

function setText(id, text) {
  const element = byId(id);
  if (element.textContent !== text) element.textContent = text;
}

function setNotice(text, tone = "idle") {
  notice = text ? {text, tone} : null;
  renderNotice();
}

function renderNotice() {
  const text = notice?.text || status.error || "";
  setText("message", text);
  byId("message").hidden = !text;
  byId("message").dataset.tone = notice?.tone || "review";
}

function renderPage(focus = false) {
  const route = location.hash.slice(1);
  const next = pages.includes(route) ? route : "welcome";
  if (next !== page) {
    page = next;
    notice = null;
    for (const name of pages) {
      byId(name).hidden = name !== page;
      const link = document.querySelector(`[data-page='${name}']`);
      if (name === page) link.setAttribute("aria-current", "page");
      else link.removeAttribute("aria-current");
    }
    if (focus) byId(`${page}Title`).focus();
  }
  render();
}

function updateStatus(next) {
  const prior = capture();
  const priorCalibration = workflow().calibration;
  status = next;
  const frame = capture();
  if (prior?.id !== frame?.id || prior?.time !== frame?.time || (priorCalibration && !workflow().calibration)) {
    if (refs.size && !busy && page === "calibration") setNotice("The capture changed. Link the references on the current frame.", "review");
    refs.clear();
    selected = "";
    cursor = [0.5, 0.5];
  }
  if (!workflow().calibration && step >= 2) step = hasDepth() ? (refs.size ? step : 2) : 1;
}

async function json(path, options = {}) {
  const response = await fetch(path, {signal: AbortSignal.timeout(15000), ...options});
  const body = await response.json();
  if (!response.ok) throw new Error(body.error || `Request failed (${response.status}).`);
  return body;
}

async function action(path, body, waiting, onSuccess, messageId) {
  if (busy) return;
  busy = true;
  generation += 1;
  const dialogMessage = messageId && byId(messageId);
  if (dialogMessage) {
    dialogMessage.textContent = waiting;
    dialogMessage.hidden = false;
  } else setNotice(waiting);
  render();
  try {
    const updated = await json(path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body)});
    updateStatus({...status, workflow: updated});
    onSuccess?.();
  } catch (error) {
    if (dialogMessage) dialogMessage.textContent = error.message;
    else setNotice(error.message, "alert");
  } finally {
    busy = false;
    render();
  }
}

function placeRectangle(element, [x, y, x1, y1]) {
  const [width, height] = plan.size_m;
  element.style.left = `${x / width * 100}%`;
  element.style.bottom = `${y / height * 100}%`;
  element.style.width = `${(x1 - x) / width * 100}%`;
  element.style.height = `${(y1 - y) / height * 100}%`;
}

function installPlan(data) {
  plan = data;
  for (const layout of ["welcomePlan", "referencePlan", "overviewPlan"]) {
    const bed = byId(layout), buttons = new Map();
    bed.style.setProperty("--bed-ratio", plan.size_m[0] / plan.size_m[1]);
    bed.replaceChildren(...plan.placement_sequence.map((id, index) => {
      const slot = plan.slots.find(item => item.id === id);
      const element = node(layout === "welcomePlan" ? "div" : "button", "", "bed-slot");
      element.dataset.tone = "idle";
      element.append(node("strong", id), node("small", `#${index + 1}`));
      placeRectangle(element, slot.bounds_m);
      if (element.tagName === "BUTTON") {
        element.type = "button";
        element.setAttribute("aria-label", slotName(id, index));
        element.onclick = layout === "referencePlan" ? () => chooseSlot(id) : () => openSlot(id);
      }
      buttons.set(id, element);
      return element;
    }));
    beds.set(layout, buttons);
  }
  const size = `${plan.size_m.map(value => Math.round(value * 100)).join(" × ")} cm · ${plan.slots.length} slots`;
  setText("welcomeSize", size);
  setText("planSize", size);
}

function preview(imgId, noteId, url, waiting = "Waiting for depth frames") {
  const img = byId(imgId), note = byId(noteId);
  if (!url) {
    img.hidden = true;
    img.removeAttribute("src");
    note.hidden = false;
    setText(noteId, waiting);
  } else if (img.getAttribute("src") !== url) {
    if (img === referenceImage) {
      img.hidden = true;
      note.hidden = false;
    }
    img.onload = () => { img.dataset.loaded = url; img.hidden = false; note.hidden = true; };
    img.onerror = () => {
      img.hidden = true;
      note.hidden = false;
      setText(noteId, "Depth preview unavailable");
    };
    if (img.hidden) setText(noteId, "Loading depth frame…");
    img.setAttribute("src", url);
  }
}

function depthUrl(frame) {
  return frame ? `/preview.jpg?view=depth&capture=${frame.id}&revision=${frame.revision}`
    : status.preview_views?.includes("depth") ? `/preview.jpg?view=depth&frame=${status.sequence}` : "";
}

function changeStep(next) {
  step = next;
  setNotice(null);
  render();
  const title = document.querySelector(`[data-stage="${step}"] h2`);
  title.tabIndex = -1;
  title.focus();
}

function chooseSlot(id) {
  if (busy || !hasDepth()) return;
  selected = id;
  cursor = refs.get(id) || [0.5, 0.5];
  renderReferences();
  if (!referenceImage.hidden) referenceImage.focus();
}

function markReference(point) {
  const id = selected;
  if (busy || !id || referenceImage.hidden || !hasDepth() || referenceImage.dataset.loaded !== depthUrl(capture())) return;
  refs.set(id, point);
  selected = "";
  renderCalibration();
  beds.get("referencePlan").get(id).focus();
}

function renderReferences() {
  const count = refs.size;
  const counter = byId("referenceCount");
  counter.className = "tag";
  counter.dataset.tone = count >= 3 ? "good" : "idle";
  setText("referenceCount", `${count} linked${count < 3 ? " · 3 recommended" : ""}`);
  setText("pickHint", selected ? `Mark the center of the brick top for ${selected}.` : "Select a matching planned slot to link a brick.");
  referenceImage.tabIndex = selected ? 0 : -1;
  cross.style.left = `${cursor[0] * 100}%`;
  cross.style.top = `${cursor[1] * 100}%`;
  for (const [id, button] of beds.get("referencePlan") || []) {
    button.dataset.tone = refs.has(id) ? "good" : "idle";
    button.disabled = busy;
    button.setAttribute("aria-pressed", String(id === selected));
  }
  const chips = byId("references"), dots = byId("depthDots");
  const key = JSON.stringify([...refs]);
  if (chips.dataset.key !== key) {
    chips.dataset.key = key;
    chips.replaceChildren(...[...refs].map(([id], index) => {
      const button = node("button", `${index + 1} · ${id} ×`);
      button.type = "button";
      button.setAttribute("aria-label", `Remove reference ${id}`);
      button.onclick = () => { if (!busy) { refs.delete(id); renderCalibration(); } };
      return button;
    }));
    dots.replaceChildren(...[...refs.values()].map(([x, y], index) => {
      const dot = node("span", String(index + 1), "dot");
      dot.style.left = `${x * 100}%`;
      dot.style.top = `${y * 100}%`;
      return dot;
    }));
  }
}

function renderCalibration() {
  const calibration = workflow().calibration;
  const activeStep = calibration ? 3 : step;
  for (const item of document.querySelectorAll("[data-stage]")) item.hidden = +item.dataset.stage !== activeStep;
  for (const button of steps) {
    const target = +button.dataset.step;
    button.disabled = busy || Boolean(calibration) || (target === 2 && !hasDepth()) || (target === 3 && !refs.size);
    if (button.closest(".stepper") && target === activeStep) button.setAttribute("aria-current", "step");
    else button.removeAttribute("aria-current");
  }
  byId("resetCalibration").hidden = !calibration;
  byId("resetCalibration").disabled = busy;
  byId("fullReset").disabled = busy || !(calibration || capture());
  for (const button of resetDialog.querySelectorAll("button")) button.disabled = busy;
  byId("captureReferences").disabled = byId("recapture").disabled = busy || !status.can_capture;
  byId("applyFit").disabled = busy || !hasDepth() || !refs.size;
  byId("applyFit").hidden = byId("backToLinks").hidden = Boolean(calibration);
  byId("afterFit").hidden = !calibration;
  if (activeStep === 1) preview("captureLive", "captureLiveNote", depthUrl());
  if (activeStep === 2) {
    setText("linkFrame", `Capture ${capture().id}`);
    preview("referenceImage", "referenceNote", depthUrl(capture()));
    renderReferences();
  }
  if (activeStep === 3) {
    setText("fitTitle", calibration ? "Bed calibrated" : "Review references");
    setText("fitDescription", calibration ? "The overview will use this bed fit for subsequent captures."
      : "Check the slot IDs before fitting the bed to the selected brick tops.");
    const ids = calibration ? calibration.slot_ids || [calibration.slot_id] : [...refs.keys()];
    const diagnostics = [calibration?.fit_method,
      calibration?.height_mm != null ? `${calibration.height_mm} mm from the brick tops to the bedding` : "",
      calibration?.max_center_error_mm != null ? `${calibration.max_center_error_mm} mm maximum reference center error` : ""].filter(Boolean);
    const details = byId("fitDetails");
    const key = JSON.stringify([ids, diagnostics]);
    if (details.dataset.key !== key) {
      details.dataset.key = key;
      details.replaceChildren(node("p", `${ids.length} ${ids.length === 1 ? "reference" : "references"} · ${ids.join(", ")}`));
      if (diagnostics.length) {
        const list = node("ul");
        list.append(...diagnostics.map(text => node("li", text)));
        details.append(list);
      }
    }
  }
}

function openSlot(id) {
  selectedDetail = id;
  renderSlot();
  if (!slotDialog.open) slotDialog.showModal();
}

function renderSlot() {
  const slot = plan?.slots.find(item => item.id === selectedDetail);
  if (!slot) return;
  const observed = capture()?.evaluation?.slots.find(item => item.id === slot.id);
  const schedule = workflow().scheduler?.slots.find(item => item.id === slot.id);
  const [x, y, x1, y1] = slot.bounds_m;
  setText("slotTitle", slot.id);
  const fields = [["Sequence", `Step ${plan.placement_sequence.indexOf(slot.id) + 1} of ${plan.slots.length}`],
    ["Depth result", labels[observed?.state]?.[0] || "Unchecked"],
    ["Schedule", labels[schedule?.status]?.[0] || "Unchecked"],
    ["Brick", `${brickName(slot.kind)} · ${mm([x1 - x, y1 - y, slot.height_m])} mm`],
    ["Bottom center XYZ", `${mm([(x + x1) / 2, (y + y1) / 2, 0])} mm · ${plan.frame_id}`],
    ["Yaw / pitch / roll", `${slot.yaw_deg ?? 0}° / ${slot.pitch_deg ?? 0}° / ${slot.roll_deg ?? 0}°`]];
  if (observed?.coverage != null) fields.push(["Depth coverage", `${Math.round(observed.coverage * 100)}%`]);
  if (observed?.bed_support != null) fields.push(["Bedding support", `${Math.round(observed.bed_support * 100)}%`]);
  if (observed?.top_support != null) fields.push(["Brick-height support", `${Math.round(observed.top_support * 100)}%`]);
  if (observed?.reason) fields.push(["Depth note", observed.reason]);
  const details = byId("slotDetails"), key = JSON.stringify(fields);
  if (details.dataset.key !== key) {
    details.dataset.key = key;
    details.replaceChildren(...fields.flatMap(([title, value]) => [node("dt", title), node("dd", value)]));
  }
}

function renderRoundObstacles(zones) {
  const entries = [...zones.pending.map(item => [item, false]), ...zones.confirmed.map(item => [item, true])];
  const list = byId("roundList"), bed = byId("overviewPlan");
  byId("roundPanel").hidden = !entries.length;
  setText("roundSummary", zones.pending.length ? "Inspect the outlined features and confirm which slots to skip."
    : "The automatic sequence skips the confirmed slots.");
  const key = JSON.stringify(entries);
  if (list.dataset.key === key) return;
  list.dataset.key = key;
  bed.querySelectorAll(".round-outline").forEach(outline => outline.remove());
  list.replaceChildren(...entries.map(([item, confirmed]) => {
    const tone = confirmed ? "manual" : "round";
    const [x, y] = item.center_xy_m, r = item.radius_m;
    const outline = node("span", "", "round-outline");
    placeRectangle(outline, [x - r, y - r, x + r, y + r]);
    outline.dataset.tone = tone;
    outline.setAttribute("aria-hidden", "true");
    bed.append(outline);

    const row = node("li"), label = node("div");
    row.dataset.tone = tone;
    label.append(node("strong", roundDescription(item)), node("small", item.slot_ids.join(", ")));
    const button = node("button", confirmed ? "Remove exclusion" : "Review slots");
    button.type = "button";
    button.onclick = () => openRoundDialog(item, confirmed);
    row.append(label, button);
    return row;
  }));
}

function openRoundDialog(item, removing) {
  if (busy) return;
  selectedRound = {item, removing, captureId: capture()?.id};
  setText("roundDialogTitle", removing ? "Remove round exclusion?" : "Confirm round feature?");
  const level = `${Math.abs(item.height_mm)} mm ${item.height_mm < 0 ? "below" : "above"} the bedding`;
  setText("roundDialogDetail", `${roundDescription(item)} · ${level}`);
  setText("roundDialogSlots", item.slot_ids.join(", "));
  setText("roundDialogEffect", removing ? "Capture and evaluate again before these slots can return to the sequence."
    : "Check the physical feature before confirming. The marked slots will be skipped and shown as Manual placing needed.");
  setText("confirmRound", removing ? "Remove exclusion" : "Confirm & skip slots");
  byId("roundMessage").hidden = true;
  roundDialog.showModal();
  renderRoundDialog();
}

function renderRoundDialog() {
  const {item, removing, captureId} = selectedRound;
  const zones = roundZones();
  const available = removing ? zones.confirmed : zones.pending;
  const stale = (!removing && capture()?.id !== captureId) || !available.some(zone => zone.id === item.id);
  const active = !removing && item.slot_ids.includes(workflow().scheduler?.job?.slot_id);
  for (const button of roundDialog.querySelectorAll("button")) button.disabled = busy;
  byId("confirmRound").disabled = busy || stale || active;
  if (!busy && (stale || active)) {
    byId("roundMessage").hidden = false;
    setText("roundMessage", stale ? "The feature changed. Close this review and check the current layout."
      : "An affected slot has an active job. Finish it before confirming the exclusion.");
  }
}

function renderOverview() {
  const frame = capture(), evaluation = frame?.evaluation, schedule = workflow().scheduler;
  const actual = new Map(evaluation?.slots.map(slot => [slot.id, slot.state]));
  const scheduled = new Map(schedule?.slots.map(slot => [slot.id, slot]));
  const placement = schedule?.placement;
  const next = schedule?.slots.find(slot => slot.status === "next_up");
  const active = schedule?.job;
  const zones = roundZones();
  const manualCount = (schedule?.slots || []).filter(slot => slot.status === "manual_placing_needed").length;
  const showingCapture = hasDepth() && !liveOverview;
  const total = plan?.slots.length;
  byId("evaluate").disabled = busy || !workflow().calibration || !status.can_capture;
  setText("overviewCalibrate", workflow().calibration ? "Calibration" : "Calibrate first");
  byId("toggleFrame").hidden = !hasDepth();
  setText("toggleFrame", showingCapture ? "Show live" : "Show capture");
  setText("overviewFrame", showingCapture ? `Capture ${frame.id}${evaluation ? " · evaluated" : ""}` : "Live camera");
  preview("overviewImage", "overviewDepthNote", depthUrl(showingCapture ? frame : null));
  setText("verified", evaluation ? `${evaluation.placed_count} / ${total}` : "—");
  const measured = (evaluation?.slots || []).filter(slot => scheduled.get(slot.id)?.status !== "manual_placing_needed");
  const emptyCount = measured.filter(slot => slot.state === "empty" && scheduled.get(slot.id)?.status !== "round_review").length;
  const reviewCount = measured.filter(slot => !["empty", "placed"].includes(slot.state) || scheduled.get(slot.id)?.status === "round_review").length;
  setText("verifiedDetail", evaluation ? `${emptyCount} empty · ${reviewCount} need review${manualCount ? ` · ${manualCount} manual` : ""}` : "Awaiting evaluation");
  const needsReview = placement?.state === "review";
  const complete = placement?.state === "complete";
  byId("nextCard").dataset.tone = next ? "next" : needsReview ? "review" : complete ? "good" : "idle";
  setText("nextSlot", next?.id || (needsReview ? placement.slot_id : complete ? "Complete" : "—"));
  setText("nextDetail", next ? `Step ${next.step} of ${total} · ${brickName(next.brick_type)}`
    : needsReview ? `Check step ${placement.step} of ${total}` : complete ? (manualCount ? `${manualCount} slots for manual placing` : "All slots verified") : evaluation ? "No slot ready" : "Awaiting evaluation");
  setText("activeSlot", active?.slot_id || "—");
  setText("activeDetail", active ? {pick: "Picking", place: "Placing", verify: "Awaiting verification"}[active.phase] || "In progress" : "No active slot");
  byId("layoutState").dataset.tone = zones.pending.length ? "round" : evaluation ? "good" : "idle";
  setText("layoutState", zones.pending.length ? "Review round features" : evaluation ? "Evaluated" : "Awaiting evaluation");
  setText("sequenceHint", evaluation ? "Select a slot to inspect its depth result and target." : "Evaluate a capture to see slot status.");
  const loose = evaluation?.unassigned_bricks || [];
  const bed = byId("overviewPlan");
  const looseKey = JSON.stringify(loose);
  if (plan && bed.dataset.looseKey !== looseKey) {
    bed.dataset.looseKey = looseKey;
    bed.querySelectorAll(".loose-brick").forEach(brick => brick.remove());
    for (const brick of loose) {
      const el = node("span", "", "loose-brick");
      const [x, y] = brick.center_xy_m, [halfX, halfY] = brick.size_xy_m.map(size => size / 2);
      placeRectangle(el, [x - halfX, y - halfY, x + halfX, y + halfY]);
      el.style.transform = `rotate(${-brick.yaw_deg}deg)`;
      el.title = "Unassigned brick";
      bed.append(el);
    }
  }
  const order = plan?.placement_sequence || [];
  const states = order.map(id => {
    const state = scheduled.get(id)?.status;
    const observed = ["round_review", "manual_placing_needed"].includes(state) ? state : actual.get(id) || "unchecked";
    const sequenceState = state === "next_up" || state === "in_transit" ? state : observed;
    return [id, observed, sequenceState];
  });
  const key = JSON.stringify(states);
  if (key !== sequenceKey) {
    sequenceKey = key;
    byId("sequenceList").replaceChildren(...states.map(([id, observed, state], index) => {
      const item = node("li"), button = node("button");
      const bedSlot = beds.get("overviewPlan").get(id);
      bedSlot.dataset.tone = labels[observed][1];
      bedSlot.setAttribute("aria-label", `${slotName(id, index)} · ${labels[observed][0]}`);
      button.type = "button";
      button.dataset.tone = labels[state][1];
      const copy = node("span", id);
      copy.append(node("small", labels[state][0]));
      button.append(node("span", String(index + 1), "ordinal"), copy);
      button.onclick = () => openSlot(id);
      item.append(button);
      return item;
    }));
  }
  if (plan) renderRoundObstacles(zones);
  if (slotDialog.open) renderSlot();
}

function render() {
  setText("sourceName", {live: "Fixed camera", demo: "Demo camera", replay: "Replay"}[status.mode] || "Camera source");
  setText("sourceState", status.fresh ? "Depth available" : status.error ? "Waiting for depth" : "Connecting");
  byId("sourceState").dataset.tone = status.fresh ? "good" : "idle";
  setText("cameraPorts", status.mode === "live" ? `Depth ${status.camera_port}${status.rgb_port ? ` · RGB ${status.rgb_port}` : ""}` : "");
  renderNotice();
  if (page === "calibration") renderCalibration();
  if (page === "overview") renderOverview();
  if (roundDialog.open && selectedRound) renderRoundDialog();
  if (page === "welcome") {
    const ready = Boolean(workflow().calibration);
    byId("welcomeFit").dataset.tone = ready ? "good" : "idle";
    setText("welcomeFit", ready ? "Bed calibrated" : "Calibration pending");
    setText("welcomeActionLabel", ready ? "Review calibration" : "Start calibration");
  }
}

window.addEventListener("hashchange", () => renderPage(true));
for (const button of steps) button.onclick = () => changeStep(+button.dataset.step);
const freeze = () => action("/api/capture", {}, "Capturing depth…", () => changeStep(2));
byId("captureReferences").onclick = byId("recapture").onclick = freeze;
referenceImage.onclick = event => {
  const box = referenceImage.getBoundingClientRect();
  const point = [(event.clientX - box.left) / box.width, (event.clientY - box.top) / box.height];
  if (point.every(value => value >= 0 && value <= 1)) markReference(point);
};
referenceImage.onkeydown = event => {
  const move = {ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1]}[event.key];
  if (move) {
    const increment = event.shiftKey ? 0.05 : 0.01;
    cursor = cursor.map((value, index) => Math.min(1, Math.max(0, value + increment * move[index])));
    renderReferences();
  } else if (event.key === "Enter" || event.key === " ") markReference(cursor);
  else return;
  event.preventDefault();
};
byId("applyFit").onclick = () => action(`/api/capture/${capture().id}/calibrate`,
  {references: [...refs].map(([slot_id, point]) => ({slot_id, point}))}, "Fitting the bed…",
  () => { changeStep(3); setNotice("Calibration saved.", "good"); });
function openReset(full) {
  resetDialog.dataset.full = String(full);
  setText("resetTitle", full ? "Reset the entire calibration session?" : "Reset the bed calibration?");
  setText("resetDescription", full
    ? "This clears the bed fit, frozen capture, linked references, confirmed exclusions, and schedule. Start again with a new depth capture."
    : "This clears the bed fit and current layout check. You can link references on the current capture.");
  setText("confirmReset", full ? "Reset entire session" : "Reset and recalibrate");
  byId("resetMessage").hidden = true;
  resetDialog.showModal();
}
byId("resetCalibration").onclick = () => openReset(false);
byId("fullReset").onclick = () => openReset(true);
byId("confirmReset").onclick = () => {
  const full = resetDialog.dataset.full === "true";
  return action(full ? "/api/calibration/reset-all" : "/api/calibration/reset", {}, "Clearing calibration…", () => {
    resetDialog.close();
    if (full) liveOverview = false;
    changeStep(full ? 0 : hasDepth() ? 2 : 1);
    setNotice(full ? "Session cleared. Prepare the bed and capture a new frame."
      : "Calibration cleared. Link reference bricks to fit the bed again.", "review");
  }, "resetMessage");
};
resetDialog.addEventListener("cancel", event => { if (busy) event.preventDefault(); });
resetDialog.querySelector("form").onsubmit = event => { if (busy) event.preventDefault(); };
byId("confirmRound").onclick = () => {
  const {item, removing, captureId} = selectedRound;
  return action("/api/layout/round-obstacles", {id: item.id, capture_id: captureId, confirmed: !removing},
    "Updating round exclusions…", () => {
      roundDialog.close();
      setNotice(removing ? "Exclusion removed. Capture and evaluate the layout again."
        : `Manual placing needed at ${item.slot_ids.join(", ")}.`, "good");
    }, "roundMessage");
};
roundDialog.addEventListener("cancel", event => { if (busy) event.preventDefault(); });
roundDialog.querySelector("form").onsubmit = event => { if (busy) event.preventDefault(); };
slotDialog.addEventListener("click", event => { if (event.target === slotDialog) slotDialog.close(); });
byId("evaluate").onclick = () => action("/api/layout/evaluate", {}, "Capturing and checking the layout…", () => {
  liveOverview = false;
  setNotice("Layout check updated.", "good");
});
byId("toggleFrame").onclick = () => { liveOverview = !liveOverview; render(); };

async function refresh() {
  const request = generation;
  try {
    if (!plan) installPlan(await json("/api/plan"));
    if (!busy) {
      const current = await json("/api/status", {signal: AbortSignal.timeout(5000)});
      if (!busy && request === generation) updateStatus(current);
    }
  } catch (error) {
    if (!busy && request === generation) status = {...status, fresh: false, can_capture: false,
      preview_views: [], error: "Waiting for the dashboard to reconnect."};
  } finally {
    render();
    setTimeout(refresh, 850);
  }
}

renderPage();
refresh();
