"use strict";

(() => {
  const tests = {
    selftest: { label: "Software self-test", setup: "Check brick detection on simulated 3D frames. No camera is needed." },
    network: { label: "T1 · Network", setup: "Power on the OVP and connect Ethernet. The test probes the configured OVP and selected camera port." },
    empty: { label: "T2 · Empty table", frames: 10, setup: "Aim the camera down at an empty table, about 600 mm away. The run should find the table and report no brick." },
    brick: { label: "T3 · One brick", frames: 10, setup: "Place one measured brick flat in the centre of the view, with the camera about 600 mm above the table." },
    range: { label: "T4 · Working distance", frames: 10, setup: "Run at 300, 450, 600, 900 and 1200 mm above the table. Record the distance in the run note and compare measurements across runs." },
    move: { label: "T5 · Known movements", frames: 5, setup: "Keep the brick facing the same way. Run at the 0, 100 and 200 mm marks and compare the reported X/Y positions." },
    rotation: { label: "T6 · Known rotations", frames: 5, setup: "Keep the brick centred. Run at 0°, 45° and 90° and compare the measured long-side angles." },
    edge: { label: "T7 · Challenging scenes", frames: 5, setup: "Try a partial brick, multiple bricks, a tilted brick or an object with a poor return. Record the scene in the run note and review uncertain detections." },
    dual: { label: "T8 · Two heads", frames: 30, setup: "Aim two 3D heads at the same brick. Compare both run results with single-head measurements to check for interference." },
    stability: { label: "T9 · Stability", frames: 100, setup: "Keep the camera and brick still for 100 frames. Review frame arrival and position repeatability in the log." },
    replay: { label: "T10 · Offline replay", setup: "Choose a saved NPZ capture to rerun brick detection without a camera." },
  };

  const outcomes = { running: "Running", pass: "Pass", warn: "Review", fail: "Failed" };
  const el = Object.fromEntries([
    "benchForm", "benchTest", "benchSetup", "benchPortFields", "benchPort",
    "benchSecondField", "benchSecondPort", "benchFramesField", "benchFrames",
    "benchBrickFields", "benchLength", "benchWidth", "benchHeight", "benchNote", "benchSaveField", "benchSave",
    "benchCaptureField", "benchCapture", "benchRun", "benchAvailability", "benchError",
    "benchHistory", "benchOutcome", "benchLog", "benchReviewLink", "captureReview",
    "benchResultPort", "benchCaptureStatus", "benchMeasurements", "benchPreviews",
    "benchOverlayLegend", "benchCloud", "benchCloudEmpty", "benchAmplitudeCard", "benchAmplitude",
    "benchDepthCard", "benchDepth", "benchSaved"
  ].map((id) => [id, document.getElementById(id)]));
  const cloud = new PointCloudRenderer(el.benchCloud, el.benchCloudEmpty);
  const dimensions = [el.benchLength, el.benchWidth, el.benchHeight];
  const jobsPath = "/api/bench/jobs";
  let streams = [];
  let livePort = null;
  let chosenPrimary = null;
  let jobs = [];
  let selectedId = null;
  let selectedJob = null;
  let historyPending = false;
  let historyVersion = 0;
  let jobPending = false;
  let captureOptions = [];
  let capturePending = false;
  let available = false;
  let submitting = false;
  let reviewVersion = 0;

  function setOptions(select, options, preferred = select.value) {
    // Keep the native menu and keyboard focus intact on background updates.
    const existing = Array.from(select.options);
    if (options.length !== existing.length || options.some(([value, text], index) =>
      existing[index].value !== value || existing[index].text !== text)) {
      select.replaceChildren(...options.map(([value, text]) => new Option(text, value)));
    }
    if (options.some(([value]) => value === preferred)) select.value = preferred;
  }

  function showError(message = "") {
    el.benchError.textContent = message;
    el.benchError.hidden = !message;
  }

  function dateLabel(date, full = true) {
    if (!date) return "";
    const parsed = new Date(date);
    if (Number.isNaN(parsed.valueOf())) return "";
    return full ? parsed.toLocaleString() : parsed.toLocaleTimeString();
  }

  async function getJson(path, options = {}) {
    const response = await fetch(path, { cache: "no-store", signal: AbortSignal.timeout(6000), ...options });
    if (!response.ok) {
      const data = await response.json().catch(() => ({}));
      throw new Error(data.error || `Request failed (${response.status})`);
    }
    return response.json();
  }

  function updateControls() {
    const test = el.benchTest.value;
    const hasLivePort = !["selftest", "replay"].includes(test);
    const hasDimensions = !["network", "empty"].includes(test);
    const hasFrames = Boolean(tests[test].frames);
    el.benchSetup.textContent = tests[test].setup;
    el.benchPortFields.hidden = !hasLivePort;
    el.benchSecondField.hidden = test !== "dual";
    el.benchCaptureField.hidden = test !== "replay";
    el.benchFramesField.hidden = !hasFrames;
    el.benchFrames.disabled = !hasFrames;
    el.benchFrames.readOnly = test === "stability";
    el.benchBrickFields.hidden = !hasDimensions;
    el.benchBrickFields.disabled = !hasDimensions;
    el.benchSaveField.hidden = !hasFrames;

    let ports = streams.filter(({ kind }) => test === "network" || kind === "3D");
    if (test === "network" && !ports.length) {
      ports = Array.from({ length: 6 }, (_, index) => ({ port: `port${index}`, kind: null }));
    }
    const preferred = ports.some(({ port }) => port === chosenPrimary) ? chosenPrimary : livePort;
    setOptions(el.benchPort, ports.length
      ? ports.map(({ port, kind }) => [port, kind ? `${port} · ${kind}` : port])
      : [["", "No camera discovered"]], preferred);
    const others = ports.filter(({ port }) => port !== el.benchPort.value);
    setOptions(el.benchSecondPort, others.length
      ? others.map(({ port, kind }) => [port, `${port} · ${kind}`])
      : [["", "No second head"]]);
    setOptions(el.benchCapture, captureOptions.length
      ? captureOptions.map((name) => [name, name])
      : [["", capturePending ? "Loading captures…" : "No saved captures"]]);

    const running = [selectedJob, ...jobs].some((job) => job?.state === "running");
    let blocker = "";
    if (!available) blocker = "Bench service unavailable.";
    else if (submitting || running) blocker = "A test is running.";
    else if (test === "replay" && !el.benchCapture.value) {
      blocker = capturePending ? "Loading saved captures…" : "Save a camera run to replay it here.";
    }
    else if (hasLivePort && !el.benchPort.value) blocker = "Waiting for a camera port.";
    else if (test === "dual" && !el.benchSecondPort.value) blocker = "Two 3D heads are needed.";
    el.benchAvailability.textContent = blocker;
    el.benchRun.disabled = Boolean(blocker);
  }

  function chooseTest() {
    const test = el.benchTest.value;
    el.benchFrames.value = tests[test].frames || 10;
    showError();
    if (test === "replay") loadCaptures();
    updateControls();
  }

  async function loadCaptures() {
    if (capturePending) return;
    capturePending = true;
    try {
      const response = await getJson("/api/bench/captures");
      captureOptions = response.captures;
    } catch (error) {
      showError(`Could not load captures. ${error.message}`);
    } finally {
      capturePending = false;
      updateControls();
    }
  }

  function renderHistory() {
    const options = jobs.map((job) => {
      const parts = [tests[job.test]?.label || job.test, outcomes[job.state] || job.state,
        dateLabel(job.started_at), job.note].filter(Boolean);
      return [job.id, parts.join(" · ")];
    });
    el.benchHistory.disabled = !options.length;
    setOptions(el.benchHistory, options.length ? options : [["", "No runs yet"]], selectedId);
  }

  function selectJob(id) {
    selectedId = id;
    selectedJob = null;
    el.benchOutcome.hidden = true;
    el.benchLog.textContent = id ? "Loading run…" : "Test output will appear here.";
    renderReview(null);
    loadJob();
  }

  async function loadHistory() {
    if (historyPending || submitting) return;
    historyPending = true;
    const version = historyVersion;
    try {
      const response = await getJson(jobsPath);
      if (submitting || version !== historyVersion) return;
      if (!available) showError();
      available = true;
      jobs = response.jobs;
      if (!jobs.some((job) => job.id === selectedId)) {
        const recent = jobs.find((job) => job.state === "running") || jobs[0];
        if (recent?.id !== selectedId) selectJob(recent?.id || null);
      }
      renderHistory();
    } catch (error) {
      available = false;
      showError(`Could not load runs. ${error.message}`);
    } finally {
      historyPending = false;
      updateControls();
    }
  }

  function renderLog(job, previous) {
    const label = outcomes[job.state] || job.state;
    if (label !== el.benchOutcome.textContent) el.benchOutcome.textContent = label;
    el.benchOutcome.dataset.state = job.state;
    el.benchOutcome.hidden = false;
    if (job.log.length === previous?.log.length) return;

    const stickToEnd = !previous || el.benchLog.scrollHeight - el.benchLog.scrollTop - el.benchLog.clientHeight < 28;
    if (!previous || !previous.log.length) el.benchLog.replaceChildren();
    for (const line of job.log.slice(previous?.log.length || 0)) {
      const row = document.createElement("div");
      row.className = "log-line";
      row.dataset.level = line.level;
      const time = document.createElement("time");
      time.textContent = dateLabel(line.at, false);
      const level = document.createElement("strong");
      level.textContent = line.level;
      const details = [line.port, line.check, line.message].filter(Boolean).join(" · ");
      row.append(time, " ", level, ` ${details}`);
      el.benchLog.append(row);
    }
    if (!job.log.length) el.benchLog.textContent = "Waiting for test output…";
    if (stickToEnd) el.benchLog.scrollTop = el.benchLog.scrollHeight;
  }

  function showJob(job) {
    const previous = selectedJob;
    historyVersion++;
    selectedJob = job;
    jobs = [job, ...jobs.filter(({ id }) => id !== job.id)]
      .sort((a, b) => (b.started_at || "").localeCompare(a.started_at || ""));
    renderHistory();
    renderLog(job, previous);
    if (job.state !== "running" && previous?.state !== job.state) {
      renderReview(job);
      if (el.benchTest.value === "replay") loadCaptures();
    }
    updateControls();
  }

  async function loadJob() {
    if (submitting || jobPending || !selectedId || (selectedJob && selectedJob.state !== "running")) return;
    jobPending = true;
    const id = selectedId;
    try {
      const job = await getJson(`${jobsPath}/${encodeURIComponent(id)}`);
      if (id === selectedId) showJob(job);
    } catch (error) {
      if (id === selectedId) showError(`Could not refresh the run. ${error.message}`);
    } finally {
      jobPending = false;
    }
  }

  async function startTest(event) {
    event.preventDefault();
    if (el.benchRun.disabled) return;
    submitting = true;
    historyVersion++;
    showError();
    updateControls();
    const test = el.benchTest.value;
    const request = { test, note: el.benchNote.value.trim() };
    if (!el.benchPortFields.hidden) request.port = el.benchPort.value;
    if (test === "dual") request.second_port = el.benchSecondPort.value;
    if (test === "replay") request.capture = el.benchCapture.value;
    if (!el.benchFramesField.hidden) request.frames = Number(el.benchFrames.value);
    if (!el.benchSaveField.hidden) request.save = el.benchSave.checked;
    if (!el.benchBrickFields.hidden) request.brick = dimensions.map(({ value }) => Number(value));
    try {
      const job = await getJson(jobsPath, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(request),
      });
      selectedId = job.id;
      selectedJob = null;
      renderReview(null);
      showJob(job);
    } catch (error) {
      showError(`Could not start the test. ${error.message}`);
    } finally {
      submitting = false;
      updateControls();
      loadHistory();
    }
  }

  function showMeasurements(detection) {
    el.benchMeasurements.hidden = !detection;
    el.benchMeasurements.replaceChildren();
    if (!detection) return;
    const entries = [
      ["Table X/Y", [detection.table_x_mm, detection.table_y_mm], "mm"],
      ["Length × width", [detection.length_mm, detection.width_mm], "mm", " × "],
      ["Height above table", [detection.height_mm], "mm"],
      ["Long-side angle", [detection.yaw_deg], "°"],
      ["Tilt", [detection.tilt_deg], "°"],
      ["Candidates", [detection.candidate_count], ""],
    ];
    for (const [label, values, unit, separator = ", "] of entries) {
      if (!values.every(Number.isFinite)) continue;
      const group = document.createElement("div");
      const name = document.createElement("dt");
      const reading = document.createElement("dd");
      name.textContent = label;
      reading.textContent = `${values.map((number) => number.toLocaleString(undefined, { maximumFractionDigits: 1 })).join(separator)} ${unit}`.trim();
      group.append(name, reading);
      el.benchMeasurements.append(group);
    }
    el.benchMeasurements.hidden = !el.benchMeasurements.childElementCount;
  }

  async function loadPreview(job, result) {
    const version = ++reviewVersion;
    el.benchPreviews.hidden = true;
    cloud.clear();
    showMeasurements(result?.detection);
    if (!result?.has_preview) {
      el.benchCaptureStatus.textContent = "No frame preview is available for this result.";
      return;
    }
    el.benchCaptureStatus.textContent = "Loading the captured frame…";
    try {
      const path = `${jobsPath}/${encodeURIComponent(job.id)}/preview?port=${encodeURIComponent(result.port)}`;
      const frame = await getJson(path);
      if (version !== reviewVersion) return;
      const detection = frame.detection || result.detection;
      const pointBytes = decodeBase64(frame.points_f32_b64);
      const points = new Float32Array(pointBytes.buffer);
      const corners = detection?.corners_m || [];
      el.benchOverlayLegend.hidden = corners.length !== 4;
      el.benchAmplitudeCard.hidden = !frame.amplitude_image;
      if (frame.amplitude_image) el.benchAmplitude.src = frame.amplitude_image;
      else el.benchAmplitude.removeAttribute("src");
      el.benchDepthCard.hidden = !frame.distance_image;
      if (frame.distance_image) el.benchDepth.src = frame.distance_image;
      else el.benchDepth.removeAttribute("src");
      const imageCount = Number(Boolean(frame.amplitude_image)) + Number(Boolean(frame.distance_image));
      el.benchPreviews.dataset.images = imageCount;
      el.benchPreviews.hidden = false;
      cloud.setData(points, null, corners);
      cloud.reset();
      showMeasurements(detection);
      const resultLabel = detection ? "Brick candidate shown" : "No brick candidate on this frame";
      const sampleFrame = Number.isFinite(frame.sequence) ? `Frame ${frame.sequence}` : "Captured frame";
      const extras = frame.amplitude_image ? [] : ["Amplitude unavailable"];
      el.benchCaptureStatus.textContent = [result.port, sampleFrame, resultLabel, ...extras].join(" · ");
    } catch (error) {
      if (version === reviewVersion) el.benchCaptureStatus.textContent = `Preview unavailable. ${error.message}`;
    }
  }

  function renderReview(job) {
    reviewVersion++;
    el.benchPreviews.hidden = true;
    el.benchMeasurements.hidden = true;
    const results = job?.results || [];
    el.benchReviewLink.hidden = !results.length;
    el.captureReview.hidden = !results.length;
    if (!results.length) return;
    setOptions(el.benchResultPort, results.map(({ port }) => [port, port]));
    el.benchResultPort.parentElement.hidden = results.length === 1;
    el.benchSaved.hidden = !job.captures?.length;
    el.benchSaved.textContent = job.captures?.length ? `Saved for replay · ${job.captures.join(", ")}` : "";
    loadPreview(job, results.find(({ port }) => port === el.benchResultPort.value));
  }

  setOptions(el.benchTest, Object.entries(tests).map(([value, { label }]) => [value, label]), "brick");
  chooseTest();
  document.addEventListener("brickvision:streams", ({ detail }) => {
    ({ streams, selectedPort: livePort } = detail);
    updateControls();
  });
  publishStreams();
  el.benchTest.addEventListener("change", chooseTest);
  el.benchPort.addEventListener("change", () => {
    chosenPrimary = el.benchPort.value;
    updateControls();
  });
  el.benchForm.addEventListener("submit", startTest);
  el.benchHistory.addEventListener("change", () => selectJob(el.benchHistory.value));
  el.benchResultPort.addEventListener("change", () => {
    if (!selectedJob) return;
    const result = selectedJob.results.find(({ port }) => port === el.benchResultPort.value);
    loadPreview(selectedJob, result);
  });
  loadHistory();
  setInterval(loadHistory, 2500);
  setInterval(loadJob, 800);
})();
