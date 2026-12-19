// E2E Driving Cockpit — Frontend Control-Plane Client
// Connects exclusively to e2e_orchestrator REST + binary WebSockets (/ws/telemetry, /ws/bev, /ws/events, /ws/logs).

import {
  createTelemetryStore,
  decodeBinaryFrame,
  DBW_STAGES,
  SUPERVISOR_STATES,
  GEARS,
  DISK_LEVELS,
  UNIT_STATES,
} from "./telemetry_decoder.js";
import { BevRenderer } from "./bev_renderer.js";

const CAM_IDS = ["cam_front", "cam_fl", "cam_fr", "cam_back", "cam_bl", "cam_br"];
const store = createTelemetryStore();

let selectedDeviceId = "local-gpu0";
let devicesCache = [];
let activeSessionId = null;
let sensorsCache = [];
let activePreset = "full_multimodal";
let currentDbwStage = "DISCONNECTED";
let currentSupState = "DISCONNECTED";
let logSocket = null;
let adeHistory = [];
let toastTimer = null;

// Hold-to-engage state (1.0s press-and-hold safety interlock)
let holdRaf = 0;
let holdStart = 0;
let holdingEngage = false;
const HOLD_DURATION_MS = 1000;

const $ = (id) => document.getElementById(id);

function showToast(msg, isError = false) {
  const el = $("toast-slot");
  if (!el) return;
  el.textContent = msg;
  el.style.color = isError ? "#f27a72" : "#b8cce0";
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => {
    if (el.textContent === msg) el.textContent = "";
  }, 4200);
}

async function apiJson(method, path, body = undefined) {
  const opts = { method, headers: {} };
  if (body !== undefined) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const resp = await fetch(path, opts);
  let data = {};
  try {
    data = await resp.json();
  } catch {
    data = {};
  }
  if (!resp.ok) {
    const err = new Error(data.message || data.detail || `${resp.status} ${resp.statusText}`);
    err.status = resp.status;
    err.data = data;
    throw err;
  }
  return data;
}

// ---------- Multiplexed Camera WebSocket (/ws/cams) ----------
let camSocket = null;
let camsEnabled = true;
const camInFlight = new Array(CAM_IDS.length).fill(false);

function sendCamControl() {
  if (camSocket && camSocket.readyState === WebSocket.OPEN) {
    camSocket.send(JSON.stringify({ active: camsEnabled, cams: [0, 1, 2, 3, 4, 5] }));
  }
}

function connectCamWs() {
  if (camSocket && (camSocket.readyState === WebSocket.OPEN || camSocket.readyState === WebSocket.CONNECTING)) {
    sendCamControl();
    return;
  }
  const ws = new WebSocket(wsUrl("/ws/cams"));
  ws.binaryType = "arraybuffer";
  camSocket = ws;
  ws.onopen = () => sendCamControl();
  ws.onmessage = (ev) => {
    if (!camsEnabled || !(ev.data instanceof ArrayBuffer) || ev.data.byteLength < 5) return;
    const dv = new DataView(ev.data);
    const camIdx = dv.getUint8(0);
    const jpgLen = dv.getUint32(1, true);
    if (camIdx >= CAM_IDS.length || 5 + jpgLen > ev.data.byteLength || camInFlight[camIdx]) return;
    const canvas = $(`canvas-${CAM_IDS[camIdx]}`);
    if (!canvas) return;
    camInFlight[camIdx] = true;
    const blob = new Blob([ev.data.slice(5, 5 + jpgLen)], { type: "image/jpeg" });
    createImageBitmap(blob)
      .then((bmp) => {
        const ctx = canvas.getContext("2d");
        if (ctx && camsEnabled) {
          ctx.drawImage(bmp, 0, 0, canvas.width, canvas.height);
        }
        bmp.close();
      })
      .catch(() => {})
      .finally(() => {
        camInFlight[camIdx] = false;
      });
  };
  ws.onclose = () => {
    if (camSocket === ws) camSocket = null;
    setTimeout(connectCamWs, 1200);
  };
}

function setCameraStreamsEnabled(enabled) {
  camsEnabled = Boolean(enabled);
  if (camsEnabled) {
    connectCamWs();
  }
  sendCamControl();
}

// ---------- Sensor Stream Matrix (Req 1) ----------
function renderSensorMatrix(payload) {
  sensorsCache = payload.sensors || [];
  activePreset = payload.active_preset || "custom";
  $("mask-readout").textContent =
    `EN 0x${(payload.stream_enabled_mask >>> 0).toString(16).padStart(5, "0")} · ` +
    `VAL 0x${(payload.modality_valid_mask >>> 0).toString(16).padStart(5, "0")}`;

  // Presets
  const pBar = $("sensor-presets");
  pBar.innerHTML = "";
  for (const p of payload.presets || []) {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.id = `btn-preset-${p.id}`;
    btn.className = `preset-btn ${p.id === activePreset ? "active" : ""}`;
    btn.textContent = p.label;
    btn.title = p.description || "";
    btn.addEventListener("click", async () => {
      try {
        await apiJson("POST", `/api/v1/sensors/preset/${p.id}`, { force: false });
        showToast(`Preset applied: ${p.label}`);
        await refreshSensors();
      } catch (err) {
        if (err.status === 409) {
          showToast(`Blocked: ${err.message}`, true);
        } else {
          showToast(err.message, true);
        }
      }
    });
    pBar.appendChild(btn);
  }

  // Rows
  const list = $("sensor-list");
  list.innerHTML = "";
  for (const s of sensorsCache) {
    const row = document.createElement("div");
    row.className = "sensor-row";
    row.dataset.sensorId = s.id;

    const skewCls = !s.hub_enabled ? "" : s.skew_ms <= 20 ? "ok" : s.skew_ms <= 50 ? "warn" : "err";
    const fpsCls = !s.hub_enabled ? "" : s.fps >= s.target_fps * 0.8 ? "ok" : "warn";
    const isOn = Boolean(s.driver_running && s.hub_enabled);

    row.innerHTML = `
      <div class="sensor-row-top">
        <span class="sensor-name">
          ${s.label}
          <span class="role-badge ${s.model_role}">${s.model_role === "required" ? "REQ" : s.model_role === "optional" ? "OPT" : "OFF"}</span>
        </span>
        <div class="sensor-actions">
          <button type="button" class="toggle-btn ${isOn ? "on" : ""}" id="tgl-${s.id}">${isOn ? "ON" : "MUTE"}</button>
          <button type="button" class="mini-restart" id="rst-${s.id}" title="Restart ${s.id}">↻</button>
        </div>
      </div>
      <div class="sensor-pills">
        <span class="pill ${fpsCls}" id="fps-${s.id}">${s.fps.toFixed(1)} Hz</span>
        <span class="pill" id="drop-${s.id}">drop ${s.drop_pct.toFixed(1)}%</span>
        <span class="pill ${skewCls}" id="skew-${s.id}">Δ${s.skew_ms.toFixed(0)}ms</span>
        <span class="pill">${s.unit_state}</span>
      </div>
    `;

    row.querySelector(`#tgl-${s.id}`).addEventListener("click", async () => {
      const wantOn = !isOn;
      try {
        await apiJson("PATCH", `/api/v1/sensors/${s.id}`, {
          hub_enabled: wantOn,
          driver_running: wantOn,
          force: false,
        });
        showToast(`${s.label} -> ${wantOn ? "ON" : "STOPPED"}`);
        await refreshSensors();
      } catch (err) {
        showToast(`Blocked (${s.id}): ${err.message}`, true);
      }
    });

    row.querySelector(`#rst-${s.id}`).addEventListener("click", async () => {
      try {
        await apiJson("POST", `/api/v1/units/${s.id}/restart`);
        showToast(`Restarted ${s.id}`);
        await refreshSensors();
      } catch (err) {
        showToast(err.message, true);
      }
    });

    list.appendChild(row);
  }
}

async function refreshSensors() {
  try {
    const data = await apiJson("GET", "/api/v1/sensors");
    renderSensorMatrix(data);
  } catch (err) {
    console.warn("sensors refresh failed", err);
  }
}

// ---------- DBW Interlock Bar (Req 2) ----------
function renderDbwStatus(st) {
  currentDbwStage = st.stage;
  currentSupState = st.supervisor_state;

  for (const btn of document.querySelectorAll(".stage-btn")) {
    btn.classList.toggle("active", btn.dataset.stage === st.stage);
  }
  for (const btn of document.querySelectorAll(".mode-btn")) {
    const m = btn.dataset.mode;
    btn.classList.toggle("active", m === st.supervisor_state);
    if (m === "AUTO") {
      btn.disabled = st.stage !== "ENGAGED" || !st.prearm_ok;
    }
  }

  const passed = (st.prearm || []).filter((c) => c.ok).length;
  const total = (st.prearm || []).length;
  $("prearm-summary").textContent = `PRE-ARM ${passed}/${total}`;
  $("prearm-dot").classList.toggle("ok", passed === total && total > 0);

  const list = $("prearm-list");
  list.innerHTML = "";
  for (const c of st.prearm || []) {
    const li = document.createElement("li");
    li.className = `check-item ${c.ok ? "ok" : ""}`;
    li.innerHTML = `<span>${c.label}</span><span class="check-val">${c.value}</span>`;
    li.title = c.reason || "";
    list.appendChild(li);
  }

  const ov = $("override-badge");
  if (st.override_latched || st.override_flags > 0) {
    ov.classList.remove("hidden");
    $("override-text").textContent =
      (st.override_flags & 1) ? "BRAKE OVERRIDE" :
      (st.override_flags & 2) ? "STEER OVERRIDE" : "OVERRIDE LATCHED";
  } else {
    ov.classList.add("hidden");
  }

  const rstBtn = $("btn-mrm-reset");
  rstBtn.classList.toggle("hidden", st.supervisor_state !== "MRM_STOP" && !st.override_latched);

  const banner = $("supervisor-banner");
  if (st.supervisor_state === "MRM_STOP") {
    banner.textContent = `MRM STOP (${st.mrm_profile || "ACTIVE"}) — ${st.mrm_reason || "FAIL-SAFE"}`;
    banner.classList.remove("hidden");
  } else {
    banner.classList.add("hidden");
  }
}

async function refreshDbw() {
  try {
    renderDbwStatus(await apiJson("GET", "/api/v1/dbw/status"));
  } catch (err) {
    console.warn("dbw refresh failed", err);
  }
}

async function setDbwStage(target, confirmToken = "") {
  try {
    const body = confirmToken ? { target, confirm_token: confirmToken } : { target };
    const st = await apiJson("POST", "/api/v1/dbw/stage", body);
    renderDbwStatus(st);
    showToast(`DBW Stage -> ${st.stage}`);
  } catch (err) {
    showToast(`DBW blocked: ${err.message}`, true);
  }
}

async function triggerEstop(source = "ui") {
  try {
    const res = await apiJson("POST", "/api/v1/dbw/estop", { source });
    showToast(`E-STOP ENGAGED (${source}) -> ${res.supervisor_state}`, true);
    await refreshDbw();
  } catch (err) {
    showToast(`E-STOP failed: ${err.message}`, true);
  }
}

// 1.0s press-and-hold safety confirm for ENGAGED
function cancelHoldEngage() {
  holdingEngage = false;
  cancelAnimationFrame(holdRaf);
  $("engage-hold-progress").style.width = "0%";
}

function startHoldEngage() {
  if (currentDbwStage === "ENGAGED") return;
  holdingEngage = true;
  holdStart = performance.now();
  const tick = (now) => {
    if (!holdingEngage) return;
    const pct = Math.min(100, ((now - holdStart) / HOLD_DURATION_MS) * 100);
    $("engage-hold-progress").style.width = `${pct}%`;
    if (pct >= 100) {
      holdingEngage = false;
      $("engage-hold-progress").style.width = "0%";
      setDbwStage("ENGAGED", "HOLD_CONFIRMED");
      return;
    }
    holdRaf = requestAnimationFrame(tick);
  };
  holdRaf = requestAnimationFrame(tick);
}

// ---------- Recorder & Shadow Studio (Req 3) ----------
function drawSparkline(values) {
  const canvas = $("ade-sparkline");
  if (!canvas) return;
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = "#0b0f14";
  ctx.fillRect(0, 0, w, h);

  // Threshold dashed line at 1.0m
  const maxVal = Math.max(2.0, ...values, 0.5);
  const yThr = h - (1.0 / maxVal) * (h - 6) - 3;
  ctx.strokeStyle = "rgba(235, 162, 46, 0.45)";
  ctx.setLineDash([4, 4]);
  ctx.beginPath();
  ctx.moveTo(0, yThr);
  ctx.lineTo(w, yThr);
  ctx.stroke();
  ctx.setLineDash([]);

  if (!values || values.length < 2) return;
  ctx.strokeStyle = "#2bb67e";
  ctx.lineWidth = 1.8;
  ctx.beginPath();
  values.forEach((v, i) => {
    const x = (i / (values.length - 1)) * w;
    const y = h - (Math.min(maxVal, v) / maxVal) * (h - 6) - 3;
    if (i === 0) ctx.moveTo(x, y);
    else ctx.lineTo(x, y);
  });
  ctx.stroke();
}

function renderRecorderStatus(st) {
  const badge = $("rec-state-badge");
  badge.textContent = st.recording ? `REC · ${st.mode}` : "STANDBY";
  badge.classList.toggle("live", Boolean(st.recording));
  $("btn-rec-start").disabled = Boolean(st.recording);
  $("btn-rec-stop").disabled = !st.recording;
  $("disk-stats-text").textContent =
    `${st.write_mbps.toFixed(1)} MB/s · Free ${st.free_gb.toFixed(1)} GB (${st.est_minutes_left.toFixed(0)}m)`;
  const pill = $("disk-level-pill");
  pill.textContent = st.disk_level;
  pill.className = `disk-pill ${st.disk_level === "OK" ? "" : st.disk_level === "WARN" ? "warn" : "crit"}`;
  $("ring-fill-bar").style.width = `${Math.min(100, st.ring_fill_pct)}%`;
  $("ring-window-text").textContent = `Ring ${st.ring_window_s}s (${st.ring_fill_pct.toFixed(0)}%)`;

  if (Array.isArray(st.ade_sparkline) && st.ade_sparkline.length > 0) {
    adeHistory = st.ade_sparkline;
    drawSparkline(adeHistory);
  }

  const clips = st.recent_clips || [];
  $("clip-count-text").textContent = `${clips.length} clip${clips.length === 1 ? "" : "s"}`;
  const ul = $("clip-list");
  ul.innerHTML = "";
  if (clips.length === 0) {
    ul.innerHTML = `<li class="clip-empty">No clips flushed yet.</li>`;
  } else {
    for (const c of clips.slice(0, 6)) {
      const li = document.createElement("li");
      li.innerHTML = `<span>${c.reason}</span><span>${(c.size_bytes / 1024).toFixed(1)} KB</span>`;
      li.title = c.path;
      ul.appendChild(li);
    }
  }
}

async function refreshRecorder() {
  try {
    renderRecorderStatus(await apiJson("GET", "/api/v1/recorder/status"));
  } catch (err) {
    console.warn("recorder refresh failed", err);
  }
}

async function triggerBookmark() {
  const tags = Array.from(document.querySelectorAll(".tag-chip.active")).map((b) => b.dataset.tag);
  const label = ($("input-bookmark-label").value || "manual_bookmark").trim();
  try {
    const res = await apiJson("POST", "/api/v1/recorder/bookmark", { label, tags, flush_clip: true });
    $("input-bookmark-label").value = "";
    showToast(`Flushed: ${res.clip.reason} (${(res.clip.size_bytes / 1024).toFixed(1)} KB)`);
    await refreshRecorder();
  } catch (err) {
    showToast(`Bookmark error: ${err.message}`, true);
  }
}

// ---------- Device & Model Spin-Up (Req 4) ----------
function populateModelSelectors(device) {
  const selModel = $("sel-model");
  const prevModel = selModel.value;
  selModel.innerHTML = "";
  const models = (device && device.models) || [];
  for (const m of models) {
    const opt = document.createElement("option");
    opt.value = m.model_id;
    opt.textContent = `${m.name || m.model_id} [${m.runtime}]`;
    selModel.appendChild(opt);
  }
  if (prevModel && models.some((m) => m.model_id === prevModel)) {
    selModel.value = prevModel;
  }
  populateCheckpoints();

  if (device && device.kind === "lan") {
    if ($("sel-transport").value === "local_cuda_ipc") {
      $("sel-transport").value = "lan_nvjpeg_q90";
    }
  } else {
    $("sel-transport").value = "local_cuda_ipc";
  }
}

function populateCheckpoints() {
  const dev = devicesCache.find((d) => d.id === selectedDeviceId);
  const model = dev && (dev.models || []).find((m) => m.model_id === $("sel-model").value);
  const selCkpt = $("sel-checkpoint");
  selCkpt.innerHTML = "";
  const ckpts = (model && model.checkpoints) || ["default.plan"];
  for (const c of ckpts) {
    const opt = document.createElement("option");
    opt.value = c;
    opt.textContent = c;
    selCkpt.appendChild(opt);
  }
}

function renderDevices(payload) {
  devicesCache = payload.devices || [];
  if (!devicesCache.some((d) => d.id === selectedDeviceId) && devicesCache.length > 0) {
    selectedDeviceId = devicesCache[0].id;
  }
  const wrap = $("device-cards");
  wrap.innerHTML = "";
  for (const d of devicesCache) {
    const card = document.createElement("div");
    card.className = `device-card ${d.id === selectedDeviceId ? "selected" : ""}`;
    card.id = `dev-card-${d.id}`;
    const vramPct = d.vram_total_mb ? Math.round((d.vram_used_mb / d.vram_total_mb) * 100) : 0;
    const linkStr = d.kind === "local" ? "SHM/IPC" : `${d.link_mbps} Mbps`;
    card.innerHTML = `
      <div class="dev-top">
        <span class="dev-name">${d.id}</span>
        <span class="dev-kind">${d.kind.toUpperCase()}</span>
      </div>
      <div class="dev-meta">
        <span>${linkStr}</span>
        <span>RTT ${d.rtt_ms.toFixed(1)}ms</span>
        <span>PTP ${d.ptp_offset_us}us</span>
        <span>VRAM ${vramPct}%</span>
        <span>${d.gpu_temp_c}°C</span>
        <span>${(d.models || []).length} models</span>
      </div>
    `;
    card.addEventListener("click", () => {
      selectedDeviceId = d.id;
      renderDevices(payload);
      populateModelSelectors(d);
    });
    wrap.appendChild(card);
  }
  const selected = devicesCache.find((d) => d.id === selectedDeviceId);
  if ($("sel-model").options.length === 0 || !devicesCache.some((d) => (d.models || []).some((m) => m.model_id === $("sel-model").value))) {
    populateModelSelectors(selected);
  }

  if (payload.active_session) {
    activeSessionId = payload.active_session.session_id;
    $("btn-stop-session").disabled = false;
    updateStepper(payload.active_session.state);
  } else {
    activeSessionId = null;
    $("btn-stop-session").disabled = true;
    updateStepper("STOPPED");
  }
}

function updateStepper(state) {
  const order = ["ALLOCATING", "LOADING", "WARMING", "HEALTHY"];
  const idx = state === "HEALTHY" ? 4 : state === "WARMING" ? 2 : state === "STARTING" ? 1 : state === "DEGRADED" ? 3 : -1;
  document.querySelectorAll("#warmup-stepper .step").forEach((el, i) => {
    el.classList.remove("active", "done");
    if (i < idx) el.classList.add("done");
    else if (i === idx) el.classList.add("active");
  });
}

async function refreshDevices() {
  try {
    renderDevices(await apiJson("GET", "/api/v1/devices"));
  } catch (err) {
    console.warn("devices refresh failed", err);
  }
}

// ---------- WebSockets ----------
function wsUrl(path) {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${location.host}${path}`;
}

function connectTelemetryWs() {
  const ws = new WebSocket(wsUrl("/ws/telemetry"));
  ws.binaryType = "arraybuffer";
  ws.onopen = () => {
    $("conn-status-text").textContent = "LIVE 20Hz BIN";
    $("conn-status-text").style.color = "#2bb67e";
  };
  ws.onmessage = (ev) => {
    if (ev.data instanceof ArrayBuffer) decodeBinaryFrame(ev.data, store);
  };
  ws.onclose = () => {
    $("conn-status-text").textContent = "RECONNECTING…";
    $("conn-status-text").style.color = "#f0a52d";
    setTimeout(connectTelemetryWs, 1000);
  };
}

function connectBevWs() {
  const ws = new WebSocket(wsUrl("/ws/bev"));
  ws.binaryType = "arraybuffer";
  ws.onmessage = (ev) => {
    if (ev.data instanceof ArrayBuffer) decodeBinaryFrame(ev.data, store);
  };
  ws.onclose = () => setTimeout(connectBevWs, 1200);
}

function connectEventsWs() {
  const ws = new WebSocket(wsUrl("/ws/events"));
  ws.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data);
      if (msg.type === "clip_flushed" || msg.type === "recorder_started" || msg.type === "recorder_stopped") {
        refreshRecorder();
      } else if (msg.type === "dbw_changed" || msg.type === "mrm_triggered") {
        refreshDbw();
        if (msg.type === "mrm_triggered") {
          showToast(`MRM_STOP triggered: ${msg.data?.reason || "fault"}`, true);
        }
      } else if (msg.type === "sensor_updated" || msg.type === "preset_applied" || msg.type === "unit_restarted") {
        refreshSensors();
      } else if (msg.type === "session_changed") {
        refreshDevices();
        refreshSensors();
      }
    } catch {
      // ignore malformed
    }
  };
  ws.onclose = () => setTimeout(connectEventsWs, 1500);
}

function connectLogStream(target) {
  if (logSocket) {
    try { logSocket.close(); } catch {}
    logSocket = null;
  }
  const el = $("log-stream");
  el.textContent = `Connecting to ${target} logs…\n`;
  logSocket = new WebSocket(wsUrl(`/ws/logs/${encodeURIComponent(target)}`));
  logSocket.onmessage = (ev) => {
    el.textContent += ev.data + "\n";
    if (el.textContent.length > 24000) {
      el.textContent = el.textContent.slice(-18000);
    }
    el.scrollTop = el.scrollHeight;
  };
}

// ---------- 4 Hz Throttled React-free DOM Sync ----------
function startUiSyncLoop() {
  setInterval(() => {
    const e = store.ego;
    $("hud-speed").textContent = (e.vx * 3.6).toFixed(1);
    $("hud-accel").textContent = e.ax.toFixed(2);
    $("hud-steer").textContent = ((e.steerRad * 180) / Math.PI).toFixed(1);
    $("hud-gear").textContent = GEARS[e.gear] || "NONE";
    const sName = SUPERVISOR_STATES[e.supervisorState] || "UNKNOWN";
    $("hud-state").textContent = sName;

    // Shadow gauges
    const t = store.traj;
    $("gauge-ade").textContent = `${t.adeM.toFixed(2)}m`;
    $("gauge-fde1").textContent = `${t.fde1.toFixed(2)}m`;
    $("gauge-fde2").textContent = `${t.fde2.toFixed(2)}m`;
    $("gauge-fde3").textContent = `${t.fde3.toFixed(2)}m`;
    const sf = $("shadow-flag-text");
    sf.textContent = t.shadowDiverged ? "DIVERGED" : "ALIGNED";
    sf.style.color = t.shadowDiverged ? "#f0a52d" : "#2bb67e";

    // Latency bar
    const l = store.latency;
    const budget = Math.max(100, l.budgetMs || 500);
    $("latency-total-text").textContent = `${l.totalMs.toFixed(1)} / ${budget.toFixed(0)} ms`;
    $("lat-seg-sync").style.width = `${(l.syncMs / budget) * 100}%`;
    $("lat-seg-encode").style.width = `${(l.encodeMs / budget) * 100}%`;
    $("lat-seg-rtt").style.width = `${(l.rttMs / budget) * 100}%`;
    $("lat-seg-infer").style.width = `${(l.inferMs / budget) * 100}%`;
    $("lat-seg-decode").style.width = `${(l.decodeMs / budget) * 100}%`;
    $("lat-seg-bridge").style.width = `${(l.bridgeMs / budget) * 100}%`;
    $("latency-legend").textContent =
      `sync ${l.syncMs.toFixed(0)} · enc ${l.encodeMs.toFixed(0)} · rtt ${l.rttMs.toFixed(0)} · inf ${l.inferMs.toFixed(0)} · dec ${l.decodeMs.toFixed(0)} · br ${l.bridgeMs.toFixed(0)} ms`;

    // Disk quick sync
    const rd = store.recDev;
    $("ring-fill-bar").style.width = `${Math.min(100, rd.ringFillPct)}%`;
    $("disk-stats-text").textContent = `${rd.writeMbps.toFixed(1)} MB/s · Free ${rd.freeGb.toFixed(1)} GB`;
    const dPill = $("disk-level-pill");
    dPill.textContent = DISK_LEVELS[rd.diskLevel] || "OK";

    // Sensor live pills without full list rebuild
    for (let i = 0; i < store.sensors.count && i < sensorsCache.length; i++) {
      const s = sensorsCache[i];
      const it = store.sensors.items[i];
      const fpsEl = $(`fps-${s.id}`);
      const skewEl = $(`skew-${s.id}`);
      if (fpsEl) fpsEl.textContent = `${it.fps.toFixed(1)} Hz`;
      if (skewEl) skewEl.textContent = `Δ${it.skewMs.toFixed(0)}ms`;
    }
  }, 250);
}

// ---------- Wire DOM Events & Hotkeys ----------
function bindEvents() {
  // Stage switch
  $("btn-stage-disconnected").addEventListener("click", () => setDbwStage("DISCONNECTED"));
  $("btn-stage-standby").addEventListener("click", () => setDbwStage("STANDBY"));
  const holdBtn = $("btn-stage-engaged");
  holdBtn.addEventListener("pointerdown", startHoldEngage);
  holdBtn.addEventListener("pointerup", cancelHoldEngage);
  holdBtn.addEventListener("pointerleave", cancelHoldEngage);
  holdBtn.addEventListener("pointercancel", cancelHoldEngage);

  // Mode switch
  for (const btn of document.querySelectorAll(".mode-btn")) {
    btn.addEventListener("click", async () => {
      try {
        const st = await apiJson("POST", "/api/v1/dbw/mode", { mode: btn.dataset.mode });
        renderDbwStatus(st);
        showToast(`Mode -> ${st.supervisor_state}`);
      } catch (err) {
        showToast(`Mode blocked: ${err.message}`, true);
      }
    });
  }

  // E-Stop & Reset
  $("btn-estop").addEventListener("click", () => triggerEstop("ui_button"));
  $("btn-mrm-reset").addEventListener("click", async () => {
    try {
      const st = await apiJson("POST", "/api/v1/dbw/mrm/reset");
      renderDbwStatus(st);
      showToast("MRM / override reset complete");
    } catch (err) {
      showToast(`Reset blocked: ${err.message}`, true);
    }
  });

  // Pre-Arm popover
  $("btn-prearm-toggle").addEventListener("click", () => {
    const pop = $("prearm-popover");
    const open = pop.classList.toggle("hidden");
    $("btn-prearm-toggle").setAttribute("aria-expanded", String(!open));
  });
  $("btn-prearm-close").addEventListener("click", () => {
    $("prearm-popover").classList.add("hidden");
    $("btn-prearm-toggle").setAttribute("aria-expanded", "false");
  });

  // Drawer toggles
  $("btn-toggle-sensor-drawer").addEventListener("click", () => $("sensor-drawer").classList.add("collapsed"));
  $("btn-open-sensors").addEventListener("click", () => $("sensor-drawer").classList.toggle("collapsed"));
  $("btn-toggle-device-drawer").addEventListener("click", () => $("device-drawer").classList.add("collapsed"));
  $("btn-open-devices").addEventListener("click", () => $("device-drawer").classList.toggle("collapsed"));

  // Viewport layout switch (BEV / Split / Cam Wall)
  for (const btn of document.querySelectorAll(".view-btn")) {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".view-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      const content = $("viewport-content");
      content.classList.remove("layout-split", "layout-bev", "layout-cam");
      content.classList.add(`layout-${btn.dataset.layout}`);
      setCameraStreamsEnabled(btn.dataset.layout !== "bev");
      window.dispatchEvent(new Event("resize"));
    });
  }

  // Model / Checkpoint / Preflight / Spin-Up / Stop
  $("sel-model").addEventListener("change", populateCheckpoints);
  $("btn-preflight").addEventListener("click", async () => {
    try {
      const res = await apiJson("POST", "/api/v1/sessions/preflight", {
        device_id: selectedDeviceId,
        model_id: $("sel-model").value,
        checkpoint: $("sel-checkpoint").value,
        transport_profile: $("sel-transport").value,
      });
      const box = $("preflight-box");
      box.classList.remove("hidden");
      box.textContent = (res.checks || []).map((c) => `${c.ok ? "[OK]" : "[FAIL]"} ${c.id}: ${c.message}`).join("\n");
    } catch (err) {
      showToast(err.message, true);
    }
  });

  $("btn-spinup").addEventListener("click", async () => {
    updateStepper("STARTING");
    try {
      const res = await apiJson("POST", "/api/v1/sessions", {
        device_id: selectedDeviceId,
        model_id: $("sel-model").value,
        checkpoint: $("sel-checkpoint").value,
        transport_profile: $("sel-transport").value,
      });
      activeSessionId = res.session_id;
      showToast(`Session ${res.session_id} -> ${res.state}`);
      await refreshDevices();
      await refreshSensors();
      await refreshDbw();
    } catch (err) {
      updateStepper("STOPPED");
      showToast(`Spin-up failed: ${err.message}`, true);
    }
  });

  $("btn-stop-session").addEventListener("click", async () => {
    if (!activeSessionId) return;
    try {
      await apiJson("DELETE", `/api/v1/sessions/${activeSessionId}`);
      showToast("Model session stopped");
      await refreshDevices();
      await refreshDbw();
    } catch (err) {
      showToast(`Stop blocked: ${err.message}`, true);
    }
  });

  // Static IP Modal
  const openModal = () => $("static-ip-modal").classList.remove("hidden");
  const closeModal = () => $("static-ip-modal").classList.add("hidden");
  $("btn-open-static-modal").addEventListener("click", openModal);
  $("btn-close-static-modal").addEventListener("click", closeModal);
  $("btn-cancel-static").addEventListener("click", closeModal);
  $("btn-save-static").addEventListener("click", async () => {
    const host = ($("input-static-host").value || "").trim();
    const port = Number($("input-static-port").value || 8420);
    if (!host) return showToast("Enter host/IP address", true);
    try {
      await apiJson("POST", "/api/v1/devices/static", { host, port });
      closeModal();
      showToast(`Registered static agent ${host}:${port}`);
      await refreshDevices();
    } catch (err) {
      showToast(err.message, true);
    }
  });

  // Log target selector
  $("sel-log-target").addEventListener("change", (ev) => connectLogStream(ev.target.value));

  // Recorder controls
  $("btn-rec-start").addEventListener("click", async () => {
    try {
      const tags = Array.from(document.querySelectorAll(".tag-chip.active")).map((b) => b.dataset.tag);
      renderRecorderStatus(await apiJson("POST", "/api/v1/recorder/start", {
        mode: $("sel-rec-mode").value,
        profile: $("sel-rec-profile").value,
        tags,
      }));
      showToast("Recording started");
    } catch (err) {
      showToast(err.message, true);
    }
  });
  $("btn-rec-stop").addEventListener("click", async () => {
    try {
      const res = await apiJson("POST", "/api/v1/recorder/stop");
      showToast(`Saved MCAP: ${res.path}`);
      await refreshRecorder();
    } catch (err) {
      showToast(err.message, true);
    }
  });
  $("btn-bookmark").addEventListener("click", triggerBookmark);
  document.querySelectorAll(".tag-chip").forEach((chip) => {
    chip.addEventListener("click", () => chip.classList.toggle("active"));
  });

  // HIL Fault Injection
  document.querySelectorAll(".hil-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      try {
        const res = await apiJson("POST", "/api/v1/sim/fault", { fault: btn.dataset.fault });
        showToast(`HIL Faults: ${res.faults.length ? res.faults.join(", ") : "cleared"}`);
        await refreshDbw();
      } catch (err) {
        showToast(err.message, true);
      }
    });
  });

  // Keyboard hotkeys — STRICTLY guarded against focused form controls!
  window.addEventListener("keydown", (ev) => {
    const active = document.activeElement;
    const tag = active ? active.tagName : "";
    const typing = tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || (active && active.isContentEditable);
    if (typing) return;

    if (ev.key === "Escape") {
      ev.preventDefault();
      triggerEstop("hotkey_esc");
    } else if (ev.code === "Space") {
      ev.preventDefault();
      triggerEstop("hotkey_space");
    } else if (ev.key === "b" || ev.key === "B") {
      ev.preventDefault();
      triggerBookmark();
    }
  });
}

// ---------- Bootstrap ----------
async function init() {
  const renderer = new BevRenderer($("bev-canvas"), store, $("bev-fps"));
  renderer.start();

  bindEvents();
  setCameraStreamsEnabled(true);
  await Promise.all([refreshSensors(), refreshDbw(), refreshRecorder(), refreshDevices()]);
  connectTelemetryWs();
  connectBevWs();
  connectEventsWs();
  connectLogStream($("sel-log-target").value);
  startUiSyncLoop();

  // Periodic background reconciliation for non-hot-path state
  setInterval(refreshDbw, 1500);
  setInterval(refreshRecorder, 3000);
  setInterval(refreshDevices, 5000);
}

init();
