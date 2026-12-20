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

// Canonical wire order matching e2e_orchestrator/server.py /ws/cams
const CAM_IDS = ["cam_front", "cam_fl", "cam_fr", "cam_back", "cam_bl", "cam_br"];
const CAM_WIRE_INDEX = {
  cam_front: 0,
  cam_fl: 1,
  cam_fr: 2,
  cam_back: 3,
  cam_bl: 4,
  cam_br: 5,
};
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
let systemStatusCache = null;
let sensorConfigCache = null;
let recTopicsCatalog = null;
let selectedRecTopics = new Set();
let vimbaxDefaultsLoadedFor = {};
let activeCamIds = [];
let soloCamId = null;
let initialLayoutApplied = false;
let currentLayout = "split-side";
const expandedProcParams = new Set();
const selectedBuildPkgs = new Set();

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

function activeCamWireIndices() {
  if (soloCamId && activeCamIds.includes(soloCamId) && CAM_WIRE_INDEX[soloCamId] !== undefined) {
    return [CAM_WIRE_INDEX[soloCamId]];
  }
  const indices = activeCamIds
    .map((id) => CAM_WIRE_INDEX[id])
    .filter((i) => typeof i === "number");
  return indices;
}

function sendCamControl() {
  if (camSocket && camSocket.readyState === WebSocket.OPEN) {
    const cams = activeCamWireIndices();
    camSocket.send(JSON.stringify({ active: camsEnabled && cams.length > 0, cams }));
  }
}

function applyViewportLayout(layout) {
  const valid = ["split-side", "split", "bev", "cam"];
  const target = valid.includes(layout) ? layout : "split-side";
  currentLayout = target;
  document.querySelectorAll(".view-btn[data-layout]").forEach((b) => {
    b.classList.toggle("active", b.dataset.layout === target);
  });
  const content = $("viewport-content");
  if (content) {
    content.classList.remove("layout-split-side", "layout-split", "layout-bev", "layout-cam");
    content.classList.add(`layout-${target}`);
  }
  setCameraStreamsEnabled(target !== "bev");
  window.dispatchEvent(new Event("resize"));
}

function syncCamStripGrid(cams) {
  const content = $("viewport-content");
  const strip = $("cam-strip");
  if (!content || !strip) return;
  const count = cams.length;
  content.classList.toggle("no-cams", count === 0);
  // Adaptive column counts per layout mode.
  const sideCols = count <= 2 ? 1 : 2;
  const bottomCols = count <= 1 ? 1 : count <= 3 ? count : Math.ceil(count / 2);
  const wallCols = count <= 1 ? 1 : count <= 4 ? 2 : 3;
  content.style.setProperty("--cam-side-cols", String(sideCols));
  content.style.setProperty("--cam-cols", String(bottomCols));
  content.style.setProperty("--cam-wall-cols", String(wallCols));

  const nextIds = cams.map((c) => c.id);
  if (soloCamId && !nextIds.includes(soloCamId)) soloCamId = null;

  const sameSet =
    nextIds.length === activeCamIds.length &&
    nextIds.every((id, idx) => id === activeCamIds[idx]);
  activeCamIds = nextIds;

  if (!sameSet || strip.children.length === 0) {
    strip.innerHTML = "";
    if (count === 0) {
      const empty = document.createElement("div");
      empty.className = "cam-empty mono";
      empty.textContent = "No cameras enabled in sensor profile";
      strip.appendChild(empty);
    } else {
      for (const cam of cams) {
        const tile = document.createElement("div");
        tile.className = `cam-tile${soloCamId === cam.id ? " is-solo" : ""}`;
        tile.dataset.cam = cam.id;
        tile.title = cams.length > 1 ? "Click to toggle solo focus" : cam.label;

        const canvas = document.createElement("canvas");
        canvas.id = `canvas-${cam.id}`;
        canvas.width = 480;
        canvas.height = 270;
        canvas.setAttribute("aria-label", `${cam.label} camera feed`);

        const hud = document.createElement("div");
        hud.className = "cam-tile-hud mono";
        const lbl = document.createElement("span");
        lbl.className = "cam-hud-label";
        lbl.id = `cam-lbl-${cam.id}`;
        lbl.textContent = cam.label;
        const fps = document.createElement("span");
        fps.className = "cam-hud-fps";
        fps.id = `cam-fps-${cam.id}`;
        fps.textContent = `${Number(cam.fps || 0).toFixed(1)} Hz`;
        hud.appendChild(lbl);
        hud.appendChild(fps);

        tile.appendChild(canvas);
        tile.appendChild(hud);
        tile.addEventListener("click", () => {
          if (activeCamIds.length <= 1) return;
          soloCamId = soloCamId === cam.id ? null : cam.id;
          strip.classList.toggle("has-solo", Boolean(soloCamId));
          strip.querySelectorAll(".cam-tile").forEach((t) => {
            t.classList.toggle("is-solo", t.dataset.cam === soloCamId);
          });
          sendCamControl();
          window.dispatchEvent(new Event("resize"));
        });
        strip.appendChild(tile);
      }
    }
    sendCamControl();
  } else {
    for (const cam of cams) {
      const lbl = $(`cam-lbl-${cam.id}`);
      if (lbl) lbl.textContent = cam.label;
    }
  }
  strip.classList.toggle("has-solo", Boolean(soloCamId));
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
function statePillTone(unitState) {
  const st = String(unitState || "").toUpperCase();
  if (st === "HEALTHY") return "ok";
  if (st === "STARTING" || st === "WARMING" || st === "DEGRADED") return "warn";
  if (st === "FAILED") return "err";
  return "muted";
}

function renderSensorMatrix(payload) {
  sensorsCache = payload.sensors || [];
  activePreset = payload.active_preset || "custom";

  const profileBadge = $("sensor-profile-badge");
  if (profileBadge && payload.profile_name) {
    profileBadge.textContent = String(payload.profile_name).slice(0, 14);
    profileBadge.title = payload.config_path ? `Profile: ${payload.config_path}` : `Profile: ${payload.profile_name}`;
  }

  $("mask-readout").textContent =
    `EN 0x${(payload.stream_enabled_mask >>> 0).toString(16).padStart(5, "0")} · ` +
    `VAL 0x${(payload.modality_valid_mask >>> 0).toString(16).padStart(5, "0")}`;

  // Apply configured default viewport layout on first load.
  if (!initialLayoutApplied && payload.viewport && payload.viewport.default_layout) {
    initialLayoutApplied = true;
    applyViewportLayout(payload.viewport.default_layout);
  }

  // Sync dynamic camera strip in the center viewport.
  const camSensors = sensorsCache.filter((s) => s.kind === "camera");
  syncCamStripGrid(camSensors);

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
        await refreshSystemStatus();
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
    const fpsCls = !s.hub_enabled ? "" : s.fps >= s.target_fps * 0.8 ? "ok" : (s.fps > 0 ? "warn" : "");
    const stateCls = statePillTone(s.unit_state);
    const isOn = Boolean(s.driver_running && s.hub_enabled);

    row.innerHTML = `
      <div class="sensor-row-top">
        <span class="sensor-name" title="${s.topic || s.id}${s.process_id ? ` · driver: ${s.process_id}` : ""}">
          ${s.label}
          <span class="role-badge ${s.model_role}">${s.model_role === "required" ? "REQ" : s.model_role === "optional" ? "OPT" : "OFF"}</span>
        </span>
        <div class="sensor-actions">
          <button type="button" class="toggle-btn ${isOn ? "on" : ""}" id="tgl-${s.id}">${isOn ? "ON" : "MUTE"}</button>
          <button type="button" class="mini-restart" id="rst-${s.id}" title="Restart ${s.process_id || s.id}">↻</button>
        </div>
      </div>
      <div class="sensor-pills">
        <span class="pill ${fpsCls}" id="fps-${s.id}">${s.fps.toFixed(1)} Hz</span>
        <span class="pill" id="drop-${s.id}">drop ${s.drop_pct.toFixed(1)}%</span>
        <span class="pill ${skewCls}" id="skew-${s.id}">Δ${s.skew_ms.toFixed(0)}ms</span>
        <span class="pill ${stateCls}" id="state-${s.id}">${s.unit_state}</span>
      </div>
    `;

    row.querySelector(`#tgl-${s.id}`).addEventListener("click", async () => {
      const btn = row.querySelector(`#tgl-${s.id}`);
      const wantOn = !btn.classList.contains("on");
      try {
        await apiJson("PATCH", `/api/v1/sensors/${s.id}`, {
          hub_enabled: wantOn,
          driver_running: wantOn,
          force: false,
        });
        showToast(`${s.label} -> ${wantOn ? "STARTING" : "STOPPED"}`);
        await refreshSensors();
        await refreshSystemStatus();
      } catch (err) {
        showToast(`Blocked (${s.id}): ${err.message}`, true);
      }
    });

    row.querySelector(`#rst-${s.id}`).addEventListener("click", async () => {
      try {
        await apiJson("POST", `/api/v1/units/${s.id}/restart`);
        showToast(`Restarted ${s.process_id || s.id}`);
        await refreshSensors();
        await refreshSystemStatus();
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
  const isRos = st.backend === "ros2";
  const online = st.recorder_online !== false;
  const subCount = Array.isArray(st.subscribed_topics) ? st.subscribed_topics.length : 0;
  const customCount = Array.isArray(st.custom_topics) ? st.custom_topics.length : 0;
  if (customCount > 0 && selectedRecTopics.size === 0) {
    selectedRecTopics = new Set(st.custom_topics);
  }

  const topicsBtn = $("btn-rec-topics");
  if (topicsBtn) {
    topicsBtn.textContent = customCount > 0 ? `Topics (${customCount})` : "Topics";
  }

  const badge = $("rec-state-badge");
  if (st.recording) {
    badge.textContent = isRos ? `REC · ${subCount}T · ${st.mode}` : `REC · ${st.mode}`;
  } else if (isRos && !online) {
    badge.textContent = "ROS2 STANDBY";
  } else {
    badge.textContent = isRos ? `READY · ${subCount}T` : "STANDBY";
  }
  badge.classList.toggle("live", Boolean(st.recording));
  badge.title = st.active_continuous_path || st.last_continuous_path || "";
  $("btn-rec-start").disabled = Boolean(st.recording);
  $("btn-rec-stop").disabled = !st.recording;

  const writeMb = Number(st.write_mbps ?? st.write_rate_mb_s ?? 0);
  const freeGb = Number(st.free_gb ?? st.disk_free_gb ?? 0);
  const estMin = Number(st.est_minutes_left ?? 0);
  if (isRos && !online) {
    $("disk-stats-text").textContent = `Free ${freeGb.toFixed(1)} GB · Auto-starts e2e_recorder on REC`;
  } else {
    const minStr = estMin >= 9000 ? "∞" : `${estMin.toFixed(0)}m`;
    $("disk-stats-text").textContent =
      `${writeMb.toFixed(2)} MB/s · ${subCount} topics · Free ${freeGb.toFixed(1)} GB (${minStr})`;
  }
  const diskLvl = String(st.disk_level || st.disk_health || "OK");
  const pill = $("disk-level-pill");
  pill.textContent = diskLvl;
  pill.className = `disk-pill ${diskLvl === "OK" ? "" : diskLvl.includes("WARN") ? "warn" : "crit"}`;
  const ringFill = Number(st.ring_fill_pct ?? 0);
  const ringWin = Number(st.ring_window_s ?? 30);
  $("ring-fill-bar").style.width = `${Math.min(100, ringFill)}%`;
  $("ring-window-text").textContent = `Ring ${ringWin}s (${ringFill.toFixed(0)}%)`;

  if (Array.isArray(st.ade_sparkline) && st.ade_sparkline.length > 0) {
    adeHistory = st.ade_sparkline;
    drawSparkline(adeHistory);
  }

  const clips = st.recent_clips || st.clips || [];
  $("clip-count-text").textContent = `${clips.length} clip${clips.length === 1 ? "" : "s"}`;
  const ul = $("clip-list");
  ul.innerHTML = "";
  if (clips.length === 0) {
    if (st.active_continuous_path) {
      const li = document.createElement("li");
      const name = String(st.active_continuous_path).split("/").pop();
      li.innerHTML = `<span>${name}</span><span>${(Number(st.total_bytes_written || 0) / 1024).toFixed(1)} KB</span>`;
      li.title = st.active_continuous_path;
      ul.appendChild(li);
    } else {
      ul.innerHTML = `<li class="clip-empty">No clips flushed yet.</li>`;
    }
  } else {
    for (const c of clips.slice(0, 6)) {
      const li = document.createElement("li");
      const sz = Number(c.size_bytes ?? c.byte_size ?? 0);
      li.innerHTML = `<span>${c.reason}</span><span>${(sz / 1024).toFixed(1)} KB</span>`;
      li.title = c.path || "";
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
    if (res.clip) {
      showToast(`Flushed: ${res.clip.reason} (${(res.clip.size_bytes / 1024).toFixed(1)} KB)`);
    } else {
      showToast(`Bookmark sent: ${res.label || label}`);
    }
    await refreshRecorder();
  } catch (err) {
    showToast(`Bookmark error: ${err.message}`, true);
  }
}

// ---------- Manual Recording Topic Picker ----------
function renderRecTopicsList() {
  const container = $("rec-topics-list");
  if (!container || !recTopicsCatalog) return;
  const filter = ($("input-rec-topic-filter").value || "").trim().toLowerCase();
  const allTopics = recTopicsCatalog.topics || [];
  const filtered = filter
    ? allTopics.filter((t) => t.topic.toLowerCase().includes(filter) || (t.msg_type || "").toLowerCase().includes(filter))
    : allTopics;

  const summary = $("rec-topics-summary");
  if (summary) {
    summary.textContent = `${selectedRecTopics.size} selected · ${recTopicsCatalog.live_count || 0} live ROS 2 topics`;
  }

  container.innerHTML = "";
  const groups = recTopicsCatalog.categories || [];
  for (const cat of groups) {
    const rows = filtered.filter((t) => t.category === cat);
    if (!rows.length) continue;

    const grp = document.createElement("div");
    grp.className = "rec-topic-group";
    const head = document.createElement("div");
    head.className = "rec-topic-group-head";
    const hTitle = document.createElement("span");
    hTitle.textContent = `${cat} (${rows.length})`;
    const hBtn = document.createElement("button");
    hBtn.type = "button";
    hBtn.className = "chip-btn chip-btn-sm";
    const allSel = rows.every((r) => selectedRecTopics.has(r.topic));
    hBtn.textContent = allSel ? "Uncheck Group" : "Check Group";
    hBtn.addEventListener("click", () => {
      for (const r of rows) {
        if (allSel) selectedRecTopics.delete(r.topic);
        else selectedRecTopics.add(r.topic);
      }
      renderRecTopicsList();
    });
    head.appendChild(hTitle);
    head.appendChild(hBtn);
    grp.appendChild(head);

    const grid = document.createElement("div");
    grid.className = "rec-topic-group-items";
    for (const r of rows) {
      const row = document.createElement("label");
      row.className = `rec-topic-row${selectedRecTopics.has(r.topic) ? " is-selected" : ""}`;
      const left = document.createElement("span");
      left.className = "rec-topic-check";
      const chk = document.createElement("input");
      chk.type = "checkbox";
      chk.checked = selectedRecTopics.has(r.topic);
      chk.addEventListener("change", () => {
        if (chk.checked) selectedRecTopics.add(r.topic);
        else selectedRecTopics.delete(r.topic);
        row.classList.toggle("is-selected", chk.checked);
        if (summary) {
          summary.textContent = `${selectedRecTopics.size} selected · ${recTopicsCatalog.live_count || 0} live ROS 2 topics`;
        }
      });
      const txt = document.createElement("span");
      txt.className = "rec-topic-text";
      const nm = document.createElement("span");
      nm.className = "rec-topic-name mono";
      nm.textContent = r.topic;
      nm.title = r.topic;
      txt.appendChild(nm);
      if (r.msg_type) {
        const tp = document.createElement("span");
        tp.className = "rec-topic-type mono";
        tp.textContent = r.msg_type;
        txt.appendChild(tp);
      }
      left.appendChild(chk);
      left.appendChild(txt);

      const badges = document.createElement("span");
      badges.className = "rec-topic-badges mono";
      if (r.live) {
        const b = document.createElement("span");
        b.className = "rec-badge-live";
        b.textContent = "LIVE";
        badges.appendChild(b);
      }
      if (r.subscribed) {
        const b = document.createElement("span");
        b.className = "rec-badge-rec";
        b.textContent = "REC";
        badges.appendChild(b);
      }

      row.appendChild(left);
      row.appendChild(badges);
      grid.appendChild(row);
    }
    grp.appendChild(grid);
    container.appendChild(grp);
  }
  if (!container.children.length) {
    const empty = document.createElement("div");
    empty.className = "cam-empty mono";
    empty.style.padding = "24px";
    empty.textContent = "No topics match the current filter.";
    container.appendChild(empty);
  }
}

async function openRecTopicsModal(seedFromServer = true) {
  $("recorder-topics-modal").classList.remove("hidden");
  try {
    recTopicsCatalog = await apiJson("GET", "/api/v1/recorder/topics");
    if (seedFromServer) {
      if ((recTopicsCatalog.custom_topics || []).length > 0) {
        selectedRecTopics = new Set(recTopicsCatalog.custom_topics);
      } else if (selectedRecTopics.size === 0) {
        const presetKey = $("sel-rec-profile").value;
        const presetList = (recTopicsCatalog.presets || {})[presetKey] || (recTopicsCatalog.presets || {}).training_full || [];
        selectedRecTopics = new Set(presetList);
      }
    }
    renderRecTopicsList();
  } catch (err) {
    showToast(`Failed to load topics: ${err.message}`, true);
  }
}

async function applyRecTopicsSelection() {
  const topics = Array.from(selectedRecTopics).sort();
  if (!topics.length) {
    return showToast("Select at least one topic", true);
  }
  try {
    recTopicsCatalog = await apiJson("PUT", "/api/v1/recorder/topics", { topics });
    $("sel-rec-profile").value = "custom";
    $("btn-rec-topics").textContent = `Topics (${topics.length})`;
    $("recorder-topics-modal").classList.add("hidden");
    showToast(`Custom topic selection applied (${topics.length} topics)`);
    await refreshRecorder();
  } catch (err) {
    showToast(`Topic update failed: ${err.message}`, true);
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
      } else if (msg.type === "sensor_config_updated") {
        refreshSensors();
        refreshSystemStatus();
        refreshSensorConfig();
        if (msg.data && msg.data.viewport && msg.data.viewport.default_layout) {
          applyViewportLayout(msg.data.viewport.default_layout);
        }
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
    const thrEl = $("hud-throttle");
    if (thrEl) thrEl.textContent = String(Math.round(e.throttlePct || 0));
    const brkEl = $("hud-brake");
    if (brkEl) brkEl.textContent = String(Math.round(e.brakePct || 0));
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

    // Sensor live pills matched by maskBit (handles dynamic configured subsets cleanly)
    const byMask = new Map();
    for (let i = 0; i < store.sensors.count; i++) {
      const it = store.sensors.items[i];
      if (it && it.maskBit) byMask.set(it.maskBit, it);
    }
    for (const s of sensorsCache) {
      const it = byMask.get(s.mask_bit);
      if (!it) continue;
      const unitState = UNIT_STATES[it.stateCode] || "STOPPED";
      const driverRunning = Boolean(it.flags & 1);
      const hubEnabled = Boolean(it.flags & 2);
      const isOn = driverRunning && hubEnabled;
      const fpsEl = $(`fps-${s.id}`);
      const skewEl = $(`skew-${s.id}`);
      const stateEl = $(`state-${s.id}`);
      const tglEl = $(`tgl-${s.id}`);
      const camFpsEl = $(`cam-fps-${s.id}`);
      if (fpsEl) {
        fpsEl.textContent = `${it.fps.toFixed(1)} Hz`;
        fpsEl.className = `pill ${!hubEnabled ? "" : it.fps >= s.target_fps * 0.8 ? "ok" : (it.fps > 0 ? "warn" : "")}`;
      }
      if (skewEl) {
        skewEl.textContent = `Δ${it.skewMs.toFixed(0)}ms`;
        skewEl.className = `pill ${!hubEnabled ? "" : it.skewMs <= 20 ? "ok" : it.skewMs <= 50 ? "warn" : "err"}`;
      }
      if (stateEl) {
        stateEl.textContent = unitState;
        stateEl.className = `pill ${statePillTone(unitState)}`;
      }
      if (tglEl) {
        tglEl.classList.toggle("on", isOn);
        tglEl.textContent = isOn ? "ON" : "MUTE";
      }
      if (camFpsEl) {
        camFpsEl.textContent = `${it.fps.toFixed(1)} Hz · ${unitState}`;
        camFpsEl.className = `cam-hud-fps ${statePillTone(unitState)}`;
      }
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

  // Viewport layout switch (scoped strictly to [data-layout] so mode switches stay separate!)
  for (const btn of document.querySelectorAll(".view-btn[data-layout]")) {
    btn.addEventListener("click", () => applyViewportLayout(btn.dataset.layout));
  }

  // Profile badge in left drawer opens System Control Center to Sensor Profile config
  const profBadge = $("sensor-profile-badge");
  if (profBadge) {
    profBadge.addEventListener("click", () => {
      $("system-modal").classList.remove("hidden");
      refreshSystemStatus();
      refreshSensorConfig();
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
  $("btn-rec-topics").addEventListener("click", () => openRecTopicsModal(true));
  const closeRecModal = () => $("recorder-topics-modal").classList.add("hidden");
  $("btn-close-rec-topics-modal").addEventListener("click", closeRecModal);
  $("btn-cancel-rec-topics").addEventListener("click", closeRecModal);
  $("recorder-topics-modal").addEventListener("click", (ev) => {
    if (ev.target === $("recorder-topics-modal")) closeRecModal();
  });
  $("input-rec-topic-filter").addEventListener("input", renderRecTopicsList);
  $("btn-rt-refresh").addEventListener("click", () => openRecTopicsModal(false));
  $("btn-rt-clear").addEventListener("click", () => {
    selectedRecTopics.clear();
    renderRecTopicsList();
  });
  $("btn-rt-select-live").addEventListener("click", () => {
    if (!recTopicsCatalog) return;
    selectedRecTopics = new Set((recTopicsCatalog.topics || []).filter((t) => t.live).map((t) => t.topic));
    renderRecTopicsList();
  });
  $("btn-rt-preset-live").addEventListener("click", () => {
    if (!recTopicsCatalog) return;
    const liveSensorCats = new Set(["Camera", "LiDAR", "Radar", "IMU / GNSS", "Vehicle CAN (PACMod3)"]);
    selectedRecTopics = new Set(
      (recTopicsCatalog.topics || []).filter((t) => t.live && liveSensorCats.has(t.category)).map((t) => t.topic)
    );
    renderRecTopicsList();
  });
  $("btn-rt-preset-train").addEventListener("click", () => {
    if (!recTopicsCatalog) return;
    selectedRecTopics = new Set((recTopicsCatalog.presets || {}).training_full || []);
    renderRecTopicsList();
  });
  $("btn-rt-preset-debug").addEventListener("click", () => {
    if (!recTopicsCatalog) return;
    selectedRecTopics = new Set((recTopicsCatalog.presets || {}).debug_raw || []);
    renderRecTopicsList();
  });
  $("btn-add-custom-topic").addEventListener("click", () => {
    const inp = $("input-custom-topic");
    let t = (inp.value || "").trim();
    if (!t) return;
    if (!t.startsWith("/")) t = "/" + t;
    selectedRecTopics.add(t);
    if (recTopicsCatalog && !(recTopicsCatalog.topics || []).some((x) => x.topic === t)) {
      recTopicsCatalog.topics.push({
        topic: t,
        category: "Other Live Topics",
        msg_type: "",
        live: false,
        subscribed: false,
        selected: true,
      });
    }
    inp.value = "";
    renderRecTopicsList();
  });
  $("btn-apply-rec-topics").addEventListener("click", applyRecTopicsSelection);

  $("btn-rec-start").addEventListener("click", async () => {
    try {
      const profile = $("sel-rec-profile").value;
      const tags = Array.from(document.querySelectorAll(".tag-chip.active")).map((b) => b.dataset.tag);
      const body = {
        mode: $("sel-rec-mode").value,
        profile,
        tags,
      };
      if (profile === "custom") {
        body.topics = Array.from(selectedRecTopics);
      }
      renderRecorderStatus(await apiJson("POST", "/api/v1/recorder/start", body));
      showToast(`Recording started (${profile})`);
    } catch (err) {
      showToast(err.message, true);
    }
  });
  $("btn-rec-stop").addEventListener("click", async () => {
    try {
      const res = await apiJson("POST", "/api/v1/recorder/stop");
      showToast(res.path ? `Saved MCAP: ${res.path}` : "Recording stopped");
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

  // System Control Center (Sensor Profile, Mode Switch, Rebuild, Process Launcher, VimbaX Tuning)
  const openSysModal = () => {
    $("system-modal").classList.remove("hidden");
    refreshSystemStatus();
    refreshSensorConfig();
  };
  const closeSysModal = () => $("system-modal").classList.add("hidden");
  $("btn-open-system-modal").addEventListener("click", openSysModal);
  $("btn-close-system-modal").addEventListener("click", closeSysModal);
  $("system-modal").addEventListener("click", (ev) => {
    if (ev.target === $("system-modal")) closeSysModal();
  });

  $("btn-cfg-save").addEventListener("click", saveSensorConfig);
  $("btn-cfg-reload").addEventListener("click", reloadSensorConfig);

  document.querySelectorAll("[data-sys-mode]").forEach((btn) => {
    btn.addEventListener("click", () => switchRuntimeMode(btn.dataset.sysMode));
  });

  $("chk-sys-detach").addEventListener("change", async (ev) => {
    try {
      await apiJson("POST", "/api/v1/system/detach", { detach_on_exit: ev.target.checked });
      showToast(`Detach nodes on UI exit: ${ev.target.checked ? "ON" : "OFF"}`);
      await refreshSystemStatus();
    } catch (err) {
      showToast(err.message, true);
    }
  });

  $("btn-sys-build").addEventListener("click", triggerWorkspaceBuild);
  $("btn-sys-view-build-log").addEventListener("click", () => {
    closeSysModal();
    $("sel-log-target").value = "build";
    connectLogStream("build");
  });

  $("sel-vimbax-cam").addEventListener("change", (ev) => populateVimbaxForm(ev.target.value, true));
  $("btn-vimbax-apply").addEventListener("click", applyVimbaxFeatures);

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

// ---------- System Control Center (Mode Switch, Rebuild, Process Launcher, VimbaX) ----------
function statePillClass(state) {
  const s = String(state || "").toUpperCase();
  if (s === "RUNNING" || s === "SUCCEEDED") return "is-running";
  if (s === "BUILDING" || s === "STARTING") return "is-building";
  if (s === "FAILED") return "is-failed";
  return "";
}

function populateVimbaxForm(camNs, force = false) {
  const defaults = (systemStatusCache && systemStatusCache.vimbax_defaults) || {};
  const d = defaults[camNs];
  if (!d) return;
  if (!force && vimbaxDefaultsLoadedFor[camNs]) return;
  $("vb-exposure-auto").value = d.ExposureAuto || "Off";
  $("vb-exposure-time").value = d.ExposureTimeAbs ?? 5000;
  $("vb-gain-auto").value = d.GainAuto || "Off";
  $("vb-gain").value = d.Gain ?? 13;
  $("vb-wb-auto").value = d.BalanceWhiteAuto || "Continuous";
  $("vb-fps").value = d.AcquisitionFrameRateAbs ?? 11.3;
  $("vb-stream-bps").value = d.StreamBytesPerSecond ?? 115000000;
  $("vimbax-xml-hint").textContent = d.exists ? `XML: ${d.xml_path}` : "Default profile (XML not found)";
  vimbaxDefaultsLoadedFor[camNs] = true;
}

function collectProcParams(procId) {
  const container = document.getElementById(`sys-params-${procId}`);
  if (!container) return undefined;
  const params = {};
  container.querySelectorAll("[data-param-key]").forEach((el) => {
    const key = el.dataset.paramKey;
    const ptype = el.dataset.paramType;
    if (ptype === "bool") {
      params[key] = el.checked;
    } else if (ptype === "int") {
      params[key] = parseInt(el.value, 10);
    } else if (ptype === "float") {
      params[key] = parseFloat(el.value);
    } else {
      params[key] = el.value;
    }
  });
  return params;
}

function renderSystemPanel(data) {
  systemStatusCache = data;
  const mode = data.mode || "hil";
  const procs = data.processes || [];
  const runningCount = procs.filter((p) => p.state === "RUNNING" || p.state === "STARTING").length;
  const build = data.build || { state: "IDLE", duration_s: 0, packages: [] };

  // Update top toolbar & mode switches
  document.querySelectorAll("[data-sys-mode]").forEach((btn) => {
    btn.classList.toggle("active", btn.dataset.sysMode === mode);
  });
  const sysBtn = $("btn-open-system-modal");
  const sysBadge = $("sys-badge-text");
  if (build.state === "BUILDING") {
    sysBtn.classList.add("is-building");
    sysBadge.textContent = `BUILDING… ${build.duration_s || 0}s`;
  } else {
    sysBtn.classList.remove("is-building");
    sysBadge.textContent = `SYSTEM · ${runningCount} ON`;
  }
  const hilBar = $("hil-bar");
  const hilLabel = hilBar ? hilBar.querySelector(".hil-label") : null;
  if (hilBar) hilBar.classList.toggle("is-ros2-mode", mode === "ros2");
  if (hilLabel) hilLabel.textContent = mode === "ros2" ? "HIL TEST (SIM ONLY)" : "HIL TEST";

  // Modal header & detach toggle
  $("sys-modal-sub").textContent = `Mode: ${mode.toUpperCase()} · Detach: ${data.detach_on_exit ? "ON" : "OFF"} · Running: ${runningCount}/${procs.length}`;
  $("chk-sys-detach").checked = Boolean(data.detach_on_exit);

  // Build status & package checkboxes
  const bBadge = $("sys-build-badge");
  bBadge.textContent = build.state || "IDLE";
  bBadge.className = `sys-status-pill mono ${statePillClass(build.state)}`;
  $("btn-sys-build").disabled = build.state === "BUILDING";
  $("sys-build-meta").textContent = build.packages && build.packages.length
    ? `${build.packages.join(", ")} · ${build.duration_s || 0}s${build.exit_code !== null && build.exit_code !== undefined ? ` (rc=${build.exit_code})` : ""}`
    : "";

  const pkgGrid = $("sys-pkg-grid");
  const allPkgs = data.buildable_packages || [];
  if (selectedBuildPkgs.size === 0) {
    allPkgs.forEach((p) => selectedBuildPkgs.add(p));
  }
  if (pkgGrid.children.length === 0) {
    allPkgs.forEach((pkg) => {
      const lbl = document.createElement("label");
      lbl.className = "sys-pkg-item mono";
      const chk = document.createElement("input");
      chk.type = "checkbox";
      chk.checked = selectedBuildPkgs.has(pkg);
      chk.addEventListener("change", () => {
        if (chk.checked) selectedBuildPkgs.add(pkg);
        else selectedBuildPkgs.delete(pkg);
      });
      lbl.appendChild(chk);
      lbl.appendChild(document.createTextNode(pkg));
      pkgGrid.appendChild(lbl);
    });
  }

  // Presets bar
  const pBar = $("sys-preset-bar");
  pBar.innerHTML = "";
  (data.presets || []).forEach((preset) => {
    const btn = document.createElement("button");
    btn.type = "button";
    btn.className = preset.id === "stop_all" ? "btn-danger-outline" : "chip-btn";
    btn.textContent = preset.label;
    btn.title = preset.description || "";
    btn.addEventListener("click", () => applySystemPreset(preset.id));
    pBar.appendChild(btn);
  });

  // ROS nodes liveness summary
  const rn = data.ros_nodes || {};
  const rnKeys = Object.keys(rn);
  $("sys-ros-live-summary").textContent = rnKeys.length
    ? `ROS live: ${rnKeys.map((k) => `${k}:${rn[k] ? "OK" : "—"}`).join(" · ")}`
    : "ROS bridge inactive (HIL mode)";

  // Process list grouped by sensor vs e2e (skip re-rendering params DOM while user is typing in an input)
  const listEl = $("sys-proc-list");
  const focusedInList = listEl.contains(document.activeElement) &&
    ["INPUT", "SELECT", "TEXTAREA"].includes((document.activeElement || {}).tagName || "");
  if (!focusedInList) {
    listEl.innerHTML = "";
    const groups = [
      { key: "sensor", label: "Vehicle Sensor Drivers & DBW" },
      { key: "e2e", label: "E2E Middleware Nodes" },
    ];
    groups.forEach((grp) => {
      const items = procs.filter((p) => p.group === grp.key);
      if (!items.length) return;
      const gLbl = document.createElement("div");
      gLbl.className = "sys-proc-group-label";
      gLbl.textContent = grp.label;
      listEl.appendChild(gLbl);

      items.forEach((p) => {
        const row = document.createElement("div");
        row.className = "sys-proc-row";

        const main = document.createElement("div");
        main.className = "sys-proc-main";

        const info = document.createElement("div");
        info.className = "sys-proc-info";
        const title = document.createElement("div");
        title.className = "sys-proc-title";
        title.textContent = p.label;
        const pill = document.createElement("span");
        pill.className = `sys-status-pill mono ${statePillClass(p.state)}`;
        pill.textContent = p.pid ? `${p.state} · PID ${p.pid}` : p.state;
        title.appendChild(pill);
        const desc = document.createElement("div");
        desc.className = "sys-proc-desc";
        desc.textContent = p.description || p.id;
        info.appendChild(title);
        info.appendChild(desc);

        const actions = document.createElement("div");
        actions.className = "sys-proc-actions";
        const hasParams = p.params && Object.keys(p.params).length > 0;
        if (hasParams) {
          const btnP = document.createElement("button");
          btnP.type = "button";
          btnP.className = "chip-btn chip-btn-sm";
          btnP.textContent = expandedProcParams.has(p.id) ? "Hide Params" : "Params";
          btnP.addEventListener("click", () => {
            if (expandedProcParams.has(p.id)) expandedProcParams.delete(p.id);
            else expandedProcParams.add(p.id);
            renderSystemPanel(systemStatusCache);
          });
          actions.appendChild(btnP);
        }

        const isRunning = p.state === "RUNNING" || p.state === "STARTING";
        const btnStart = document.createElement("button");
        btnStart.type = "button";
        btnStart.className = isRunning ? "btn-secondary" : "btn-primary";
        btnStart.textContent = isRunning ? "Stop" : "Start";
        btnStart.addEventListener("click", () =>
          controlProcess(p.id, isRunning ? "stop" : "start", isRunning ? undefined : collectProcParams(p.id))
        );
        actions.appendChild(btnStart);

        const btnRestart = document.createElement("button");
        btnRestart.type = "button";
        btnRestart.className = "btn-secondary";
        btnRestart.textContent = "Restart";
        btnRestart.addEventListener("click", () => controlProcess(p.id, "restart", collectProcParams(p.id)));
        actions.appendChild(btnRestart);

        const btnLog = document.createElement("button");
        btnLog.type = "button";
        btnLog.className = "chip-btn chip-btn-sm";
        btnLog.textContent = "Log";
        btnLog.addEventListener("click", () => {
          $("system-modal").classList.add("hidden");
          const target = `proc:${p.id}`;
          const sel = $("sel-log-target");
          if (!Array.from(sel.options).some((o) => o.value === target)) {
            const opt = document.createElement("option");
            opt.value = target;
            opt.textContent = target;
            sel.appendChild(opt);
          }
          sel.value = target;
          connectLogStream(target);
        });
        actions.appendChild(btnLog);

        main.appendChild(info);
        main.appendChild(actions);
        row.appendChild(main);

        if (hasParams && expandedProcParams.has(p.id)) {
          const pGrid = document.createElement("div");
          pGrid.className = "sys-proc-params";
          pGrid.id = `sys-params-${p.id}`;
          Object.entries(p.params).forEach(([k, v]) => {
            const f = document.createElement("div");
            f.className = "sys-param-field";
            const l = document.createElement("label");
            l.textContent = k;
            let inp;
            if (typeof v === "boolean") {
              inp = document.createElement("input");
              inp.type = "checkbox";
              inp.checked = v;
              inp.dataset.paramType = "bool";
            } else if (typeof v === "number") {
              inp = document.createElement("input");
              inp.type = "number";
              inp.step = Number.isInteger(v) ? "1" : "any";
              inp.value = String(v);
              inp.dataset.paramType = Number.isInteger(v) ? "int" : "float";
            } else {
              inp = document.createElement("input");
              inp.type = "text";
              inp.value = String(v ?? "");
              inp.dataset.paramType = "str";
            }
            inp.dataset.paramKey = k;
            f.appendChild(l);
            f.appendChild(inp);
            pGrid.appendChild(f);
          });
          row.appendChild(pGrid);
        }

        listEl.appendChild(row);
      });
    });
  }

  populateVimbaxForm($("sel-vimbax-cam").value, false);
}

function renderSensorConfigPanel(cfg) {
  sensorConfigCache = cfg;
  const pathEl = $("sys-cfg-path");
  if (pathEl) {
    pathEl.textContent = cfg.config_path ? `${cfg.profile_name} · ${cfg.config_path}` : `${cfg.profile_name} (in-memory)`;
  }
  const layoutSel = $("sel-cfg-layout");
  if (layoutSel && cfg.viewport && cfg.viewport.default_layout) {
    layoutSel.value = cfg.viewport.default_layout;
  }
  const reloadBtn = $("btn-cfg-reload");
  if (reloadBtn) reloadBtn.disabled = !cfg.config_path;

  const grid = $("sys-sensor-cfg-grid");
  if (!grid) return;
  grid.innerHTML = "";
  for (const s of cfg.sensors || []) {
    const item = document.createElement("div");
    item.className = `sys-cfg-item${s.enabled ? "" : " disabled"}`;
    const lbl = document.createElement("label");
    lbl.className = "sys-cfg-check";
    const chk = document.createElement("input");
    chk.type = "checkbox";
    chk.checked = Boolean(s.enabled);
    chk.dataset.cfgSensorId = s.id;
    chk.addEventListener("change", () => item.classList.toggle("disabled", !chk.checked));
    lbl.appendChild(chk);
    const txt = document.createElement("span");
    txt.textContent = s.label || s.id;
    lbl.appendChild(txt);

    const meta = document.createElement("span");
    meta.className = "sys-cfg-meta mono";
    meta.textContent = s.process_id || s.kind;
    meta.title = s.topic || s.id;

    item.appendChild(lbl);
    item.appendChild(meta);
    grid.appendChild(item);
  }
}

async function refreshSensorConfig() {
  try {
    renderSensorConfigPanel(await apiJson("GET", "/api/v1/sensors/config"));
  } catch (err) {
    // non-fatal
  }
}

async function saveSensorConfig() {
  const sensorsPatch = {};
  document.querySelectorAll("[data-cfg-sensor-id]").forEach((chk) => {
    sensorsPatch[chk.dataset.cfgSensorId] = { enabled: chk.checked };
  });
  const defaultLayout = $("sel-cfg-layout").value;
  try {
    const res = await apiJson("PUT", "/api/v1/sensors/config", {
      viewport: { default_layout: defaultLayout },
      sensors: sensorsPatch,
      save: true,
    });
    if (res.config) renderSensorConfigPanel(res.config);
    if (res.sensors) renderSensorMatrix(res.sensors);
    applyViewportLayout(defaultLayout);
    await refreshSystemStatus();
    showToast(res.saved_path ? `Saved & applied ${res.saved_path.split("/").pop()}` : "Sensor profile applied");
  } catch (err) {
    showToast(`Config save failed: ${err.message}`, true);
  }
}

async function reloadSensorConfig() {
  try {
    const res = await apiJson("POST", "/api/v1/sensors/config/reload");
    if (res.config) renderSensorConfigPanel(res.config);
    if (res.sensors) renderSensorMatrix(res.sensors);
    if (res.config && res.config.viewport && res.config.viewport.default_layout) {
      applyViewportLayout(res.config.viewport.default_layout);
    }
    await refreshSystemStatus();
    showToast("Reloaded sensor config YAML");
  } catch (err) {
    showToast(`Reload failed: ${err.message}`, true);
  }
}

async function refreshSystemStatus() {
  try {
    renderSystemPanel(await apiJson("GET", "/api/v1/system/status"));
  } catch (err) {
    // Non-fatal background refresh
  }
}

async function switchRuntimeMode(mode) {
  try {
    await apiJson("POST", "/api/v1/system/mode", { mode });
    showToast(`Switched mode -> ${mode.toUpperCase()}`);
    await refreshSystemStatus();
  } catch (err) {
    showToast(`Mode switch blocked: ${err.message}`, true);
  }
}

async function triggerWorkspaceBuild() {
  const packages = Array.from(selectedBuildPkgs);
  if (!packages.length) return showToast("Select at least one package to rebuild", true);
  try {
    await apiJson("POST", "/api/v1/system/build", { packages });
    showToast(`Rebuilding: ${packages.join(", ")}`);
    $("sel-log-target").value = "build";
    connectLogStream("build");
    await refreshSystemStatus();
  } catch (err) {
    showToast(`Build blocked: ${err.message}`, true);
  }
}

async function controlProcess(procId, action, params = undefined) {
  try {
    const body = action === "stop" ? undefined : { params: params || undefined };
    await apiJson("POST", `/api/v1/system/processes/${procId}/${action}`, body);
    showToast(`${procId}: ${action} requested`);
    await refreshSystemStatus();
  } catch (err) {
    showToast(`${procId} ${action} failed: ${err.message}`, true);
  }
}

async function applySystemPreset(presetId) {
  try {
    const res = await apiJson("POST", `/api/v1/system/presets/${presetId}`);
    showToast(`Preset ${presetId} applied (mode: ${res.mode})`);
    await refreshSystemStatus();
  } catch (err) {
    showToast(`Preset failed: ${err.message}`, true);
  }
}

async function applyVimbaxFeatures() {
  const camNs = $("sel-vimbax-cam").value;
  const payload = {
    ExposureAuto: $("vb-exposure-auto").value,
    ExposureTimeAbs: parseFloat($("vb-exposure-time").value),
    GainAuto: $("vb-gain-auto").value,
    Gain: parseFloat($("vb-gain").value),
    BalanceWhiteAuto: $("vb-wb-auto").value,
    AcquisitionFrameRateAbs: parseFloat($("vb-fps").value),
    StreamBytesPerSecond: parseInt($("vb-stream-bps").value, 10),
  };
  const box = $("vimbax-result-box");
  box.classList.remove("hidden");
  box.textContent = `Applying GenICam features to /${camNs}…`;
  try {
    const res = await apiJson("POST", `/api/v1/system/vimbax/${camNs}/features`, payload);
    box.textContent = Object.entries(res.results || {})
      .map(([k, v]) => `${v.ok ? "[OK]" : "[ERR]"} ${k}: ${String(v.output || "").slice(0, 120)}`)
      .join("\n");
    showToast(`VimbaX ${camNs}: ${res.ok ? "applied" : "some features failed"}`, !res.ok);
  } catch (err) {
    box.textContent = `Error: ${err.message}`;
    showToast(err.message, true);
  }
}

// ---------- Bootstrap ----------
async function init() {
  const renderer = new BevRenderer($("bev-canvas"), store, $("bev-fps"));
  renderer.start();

  bindEvents();
  setCameraStreamsEnabled(true);
  await Promise.all([refreshSensors(), refreshDbw(), refreshRecorder(), refreshDevices(), refreshSystemStatus(), refreshSensorConfig()]);
  connectTelemetryWs();
  connectBevWs();
  connectEventsWs();
  connectLogStream($("sel-log-target").value);
  startUiSyncLoop();

  // Periodic background reconciliation for non-hot-path state
  setInterval(refreshDbw, 1500);
  setInterval(refreshRecorder, 3000);
  setInterval(refreshDevices, 5000);
  setInterval(() => {
    const open = !$("system-modal").classList.contains("hidden");
    const building = systemStatusCache && systemStatusCache.build && systemStatusCache.build.state === "BUILDING";
    if (open || building) refreshSystemStatus();
  }, 2000);
  setInterval(refreshSystemStatus, 5000);
}

init();
