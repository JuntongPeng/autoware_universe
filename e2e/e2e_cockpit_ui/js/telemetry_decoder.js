// Zero-GC binary decoder for 0xE2E1 little-endian WebSocket frames
// Matches e2e_orchestrator/telemetry_packer.py byte-for-byte.

export const TELEMETRY_MAGIC = 0xE2E1;
export const MSG_EGO_DBW = 0x01;
export const MSG_SENSOR_SYNC = 0x02;
export const MSG_TRAJECTORY = 0x03;
export const MSG_LATENCY = 0x04;
export const MSG_RECORDER_DEVICE = 0x05;
export const MSG_BEV_LIDAR = 0x10;
export const MSG_BEV_RADAR = 0x11;
export const MSG_BEV_TRAIL = 0x12;

export const UNIT_STATES = [
  "STOPPED",
  "STARTING",
  "WARMING",
  "HEALTHY",
  "DEGRADED",
  "STOPPING",
  "FAILED",
  "SOFT_MUTED",
];

export const DBW_STAGES = ["DISCONNECTED", "STANDBY", "ENGAGED"];
export const SUPERVISOR_STATES = ["DISCONNECTED", "MANUAL", "SHADOW", "AUTO", "MRM_STOP"];
export const GEARS = ["NONE", "NEUTRAL", "DRIVE", "REVERSE", "PARK"];
export const REC_MODES = ["IDLE", "MANUAL", "SHADOW_CONTINUOUS", "SHADOW_RING"];
export const DISK_LEVELS = ["OK", "WARN", "DOWNGRADE", "HARD_STOP"];

// Pre-allocated mutable store read directly by the 60 FPS Canvas loop.
export function createTelemetryStore() {
  return {
    ego: {
      x: 0, y: 0, yaw: 0, vx: 0, ax: 0,
      steerRad: 0, brakePct: 0, throttlePct: 0,
      dbwStage: 0, supervisorState: 0, gear: 0, mrmProfile: 0,
      aebTtcS: 99.9, radarTtcS: 99.9, overrideFlags: 0,
      captureAgeMs: 0, yawRate: 0,
    },
    sensors: {
      enabledMask: 0,
      validMask: 0,
      items: new Array(10).fill(null).map(() => ({
        maskBit: 0, stateCode: 0, roleCode: 0, flags: 0,
        fps: 0, dropPct: 0, skewMs: 0,
      })),
      count: 0,
    },
    traj: {
      count: 0,
      valid: false,
      shadowDiverged: false,
      gateReasonCode: 0,
      adeM: 0, fde1: 0, fde2: 0, fde3: 0, lat1: 0, lon1: 0,
      // x, y, yaw, vx, t packed flat (max 64 pts)
      points: new Float32Array(64 * 5),
    },
    latency: {
      syncMs: 0, encodeMs: 0, rttMs: 0, inferMs: 0,
      decodeMs: 0, bridgeMs: 0, totalMs: 0, budgetMs: 500, agentLeaseMs: 0,
    },
    recDev: {
      writeMbps: 0, freeGb: 0, ringFillPct: 0, gpuVramPct: 0,
      recMode: 0, recording: false, diskLevel: 0, linkState: 0,
      linkMbps: 0, ptpOffsetUs: 0,
    },
    bev: {
      lidarCount: 0,
      lidarXYZ: new Float32Array(30000 * 3),
      lidarInt: new Uint8Array(30000),
      radarCount: 0,
      radarData: new Float32Array(128 * 5), // x,y,vx,vy,rcs
      trailCount: 0,
      trailXY: new Float32Array(200 * 2),
    },
    lastSeq: 0,
    lastFrameTime: 0,
  };
}

export function decodeBinaryFrame(arrayBuffer, store) {
  if (arrayBuffer.byteLength < 28) return 0;
  const dv = new DataView(arrayBuffer);
  const magic = dv.getUint16(0, true);
  if (magic !== TELEMETRY_MAGIC) return 0;
  const msgType = dv.getUint16(4, true);
  const payloadLen = dv.getUint32(24, true);
  if (28 + payloadLen > arrayBuffer.byteLength) return 0;

  let off = 28;
  store.lastFrameTime = performance.now();

  if (msgType === MSG_EGO_DBW && payloadLen >= 56) {
    const e = store.ego;
    e.x = dv.getFloat32(off, true); off += 4;
    e.y = dv.getFloat32(off, true); off += 4;
    e.yaw = dv.getFloat32(off, true); off += 4;
    e.vx = dv.getFloat32(off, true); off += 4;
    e.ax = dv.getFloat32(off, true); off += 4;
    e.steerRad = dv.getFloat32(off, true); off += 4;
    e.brakePct = dv.getFloat32(off, true); off += 4;
    e.throttlePct = dv.getFloat32(off, true); off += 4;
    e.dbwStage = dv.getUint8(off++);
    e.supervisorState = dv.getUint8(off++);
    e.gear = dv.getUint8(off++);
    e.mrmProfile = dv.getUint8(off++);
    e.aebTtcS = dv.getFloat32(off, true); off += 4;
    e.radarTtcS = dv.getFloat32(off, true); off += 4;
    e.overrideFlags = dv.getUint32(off, true); off += 4;
    e.captureAgeMs = dv.getFloat32(off, true); off += 4;
    e.yawRate = dv.getFloat32(off, true);
  } else if (msgType === MSG_SENSOR_SYNC && payloadLen >= 12) {
    const s = store.sensors;
    s.enabledMask = dv.getUint32(off, true); off += 4;
    s.validMask = dv.getUint32(off, true); off += 4;
    const count = Math.min(dv.getUint16(off, true), 16); off += 4;
    s.count = count;
    for (let i = 0; i < count && off + 20 <= 28 + payloadLen; i++) {
      if (!s.items[i]) {
        s.items[i] = { maskBit: 0, stateCode: 0, roleCode: 0, flags: 0, fps: 0, dropPct: 0, skewMs: 0 };
      }
      const it = s.items[i];
      it.maskBit = dv.getUint32(off, true); off += 4;
      it.stateCode = dv.getUint8(off++);
      it.roleCode = dv.getUint8(off++);
      it.flags = dv.getUint8(off++);
      off++; // reserved
      it.fps = dv.getFloat32(off, true); off += 4;
      it.dropPct = dv.getFloat32(off, true); off += 4;
      it.skewMs = dv.getFloat32(off, true); off += 4;
    }
  } else if (msgType === MSG_TRAJECTORY && payloadLen >= 40) {
    const t = store.traj;
    const nPts = Math.min(dv.getUint16(off, true), 64); off += 2;
    t.valid = dv.getUint8(off++) !== 0;
    t.shadowDiverged = dv.getUint8(off++) !== 0;
    t.gateReasonCode = dv.getUint8(off++);
    off += 3; // rsv (u8) + rsv2 (u16)
    t.adeM = dv.getFloat32(off, true); off += 4;
    t.fde1 = dv.getFloat32(off, true); off += 4;
    t.fde2 = dv.getFloat32(off, true); off += 4;
    t.fde3 = dv.getFloat32(off, true); off += 4;
    t.lat1 = dv.getFloat32(off, true); off += 4;
    t.lon1 = dv.getFloat32(off, true); off += 4;
    off += 8; // reserved f32 x2
    t.count = nPts;
    for (let i = 0; i < nPts && off + 20 <= 28 + payloadLen; i++) {
      const b = i * 5;
      t.points[b] = dv.getFloat32(off, true); off += 4;
      t.points[b + 1] = dv.getFloat32(off, true); off += 4;
      t.points[b + 2] = dv.getFloat32(off, true); off += 4;
      t.points[b + 3] = dv.getFloat32(off, true); off += 4;
      t.points[b + 4] = dv.getFloat32(off, true); off += 4;
    }
  } else if (msgType === MSG_LATENCY && payloadLen >= 36) {
    const l = store.latency;
    l.syncMs = dv.getFloat32(off, true); off += 4;
    l.encodeMs = dv.getFloat32(off, true); off += 4;
    l.rttMs = dv.getFloat32(off, true); off += 4;
    l.inferMs = dv.getFloat32(off, true); off += 4;
    l.decodeMs = dv.getFloat32(off, true); off += 4;
    l.bridgeMs = dv.getFloat32(off, true); off += 4;
    l.totalMs = dv.getFloat32(off, true); off += 4;
    l.budgetMs = dv.getFloat32(off, true); off += 4;
    l.agentLeaseMs = dv.getFloat32(off, true);
  } else if (msgType === MSG_RECORDER_DEVICE && payloadLen >= 24) {
    const r = store.recDev;
    r.writeMbps = dv.getFloat32(off, true); off += 4;
    r.freeGb = dv.getFloat32(off, true); off += 4;
    r.ringFillPct = dv.getFloat32(off, true); off += 4;
    r.gpuVramPct = dv.getFloat32(off, true); off += 4;
    r.recMode = dv.getUint8(off++);
    r.recording = dv.getUint8(off++) !== 0;
    r.diskLevel = dv.getUint8(off++);
    r.linkState = dv.getUint8(off++);
    r.linkMbps = dv.getUint16(off, true) * 10; off += 2;
    r.ptpOffsetUs = dv.getUint16(off, true);
  } else if (msgType === MSG_BEV_LIDAR && payloadLen >= 4) {
    const count = Math.min(dv.getUint32(off, true), 30000); off += 4;
    const bev = store.bev;
    bev.lidarCount = count;
    for (let i = 0; i < count && off + 7 <= 28 + payloadLen; i++) {
      const b = i * 3;
      bev.lidarXYZ[b] = dv.getInt16(off, true) * 0.01; off += 2;
      bev.lidarXYZ[b + 1] = dv.getInt16(off, true) * 0.01; off += 2;
      bev.lidarXYZ[b + 2] = dv.getInt16(off, true) * 0.01; off += 2;
      bev.lidarInt[i] = dv.getUint8(off++);
    }
  } else if (msgType === MSG_BEV_RADAR && payloadLen >= 4) {
    const count = Math.min(dv.getUint32(off, true), 128); off += 4;
    const bev = store.bev;
    bev.radarCount = count;
    for (let i = 0; i < count && off + 20 <= 28 + payloadLen; i++) {
      const b = i * 5;
      bev.radarData[b] = dv.getFloat32(off, true); off += 4;
      bev.radarData[b + 1] = dv.getFloat32(off, true); off += 4;
      bev.radarData[b + 2] = dv.getFloat32(off, true); off += 4;
      bev.radarData[b + 3] = dv.getFloat32(off, true); off += 4;
      bev.radarData[b + 4] = dv.getFloat32(off, true); off += 4;
    }
  } else if (msgType === MSG_BEV_TRAIL && payloadLen >= 4) {
    const count = Math.min(dv.getUint32(off, true), 200); off += 4;
    const bev = store.bev;
    bev.trailCount = count;
    for (let i = 0; i < count && off + 8 <= 28 + payloadLen; i++) {
      const b = i * 2;
      bev.trailXY[b] = dv.getFloat32(off, true); off += 4;
      bev.trailXY[b + 1] = dv.getFloat32(off, true); off += 4;
    }
  }
  return msgType;
}
