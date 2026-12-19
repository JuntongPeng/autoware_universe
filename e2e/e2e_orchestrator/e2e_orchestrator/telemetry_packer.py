"""Binary 0xE2E1 WebSocket telemetry and BEV packer.

Wire format (little-endian):
  24-byte header: magic(u16=0xE2E1), version(u16=1), msg_type(u16), flags(u16),
                  seq(u64), capture_timestamp_ns(u64)
  4-byte payload_len(u32) + payload bytes

Message types:
  /ws/telemetry (20 Hz):
    0x01 Ego/DBW/Safety state
    0x02 Sensor sync/health vector (10 sensors)
    0x03 Trajectory waypoints (odom + Shadow metrics)
    0x04 Latency breakdown
    0x05 Recorder & Device summary
  /ws/bev (10 Hz, separate socket to prevent head-of-line blocking):
    0x10 Decimated LiDAR cloud (int16 cm xyz + uint8 intensity = 7 B/pt)
    0x11 Radar Doppler detections (float32 x, y, vx, vy, rcs = 20 B/pt)
    0x12 Ego odom trail (float32 x, y = 8 B/pt)
"""

from __future__ import annotations

import struct
from typing import Dict, List, Sequence, Tuple

TELEMETRY_MAGIC = 0xE2E1
TELEMETRY_VERSION = 1

MSG_EGO_DBW = 0x01
MSG_SENSOR_SYNC = 0x02
MSG_TRAJECTORY = 0x03
MSG_LATENCY = 0x04
MSG_RECORDER_DEVICE = 0x05

MSG_BEV_LIDAR = 0x10
MSG_BEV_RADAR = 0x11
MSG_BEV_TRAIL = 0x12

_HEADER_STRUCT = struct.Struct("<HHHHQQI")  # 28 bytes total: 24B header + 4B payload_len
assert _HEADER_STRUCT.size == 28

_EGO_STRUCT = struct.Struct("<ffffffffBBBBffIff")  # 56 bytes
# x, y, yaw, vx, ax, steer_rad, brake_pct, throttle_pct,
# dbw_stage, supervisor_state, gear, mrm_profile,
# aeb_ttc_s, radar_ttc_s, override_flags, capture_age_ms, ego_yaw_rate

_SENSOR_HEADER = struct.Struct("<IIHH")  # enabled_mask, valid_mask, count, reserved
_SENSOR_ITEM = struct.Struct("<IBBBBfff")  # mask_bit, state_code, role_code, flags, rsv, fps, drop_pct, skew_ms

_TRAJ_HEADER = struct.Struct("<HBBBBHffffffff")  # 40 bytes: n_pts, valid, shadow_diverged, gate_reason_code, rsv, rsv2, ade, fde1, fde2, fde3, lat1, lon1, rsv_f1, rsv_f2
_TRAJ_PT = struct.Struct("<fffff")  # x, y, yaw, vx, t

_LATENCY_STRUCT = struct.Struct("<fffffffff")  # sync, encode, rtt, infer, decode, bridge, total, budget, agent_lease_ms
_REC_DEV_STRUCT = struct.Struct("<ffffBBBBHH")  # write_mbps, free_gb, ring_fill_pct, gpu_vram_pct, rec_mode, recording, disk_level, link_state, link_mbps_div10, ptp_us_clamped

_RADAR_PT = struct.Struct("<fffff")  # x, y, vx, vy, rcs
_TRAIL_PT = struct.Struct("<ff")  # x, y

UNIT_STATE_CODE = {
    "STOPPED": 0,
    "STARTING": 1,
    "WARMING": 2,
    "HEALTHY": 3,
    "DEGRADED": 4,
    "STOPPING": 5,
    "FAILED": 6,
    "SOFT_MUTED": 7,
}

ROLE_CODE = {"unused": 0, "optional": 1, "required": 2}


def wrap_frame(msg_type: int, seq: int, capture_timestamp_ns: int, payload: bytes, flags: int = 0) -> bytes:
    """Wrap a typed payload inside the canonical 0xE2E1 binary frame."""
    header = _HEADER_STRUCT.pack(
        TELEMETRY_MAGIC,
        TELEMETRY_VERSION,
        int(msg_type),
        int(flags),
        int(seq) & 0xFFFFFFFFFFFFFFFF,
        int(capture_timestamp_ns) & 0xFFFFFFFFFFFFFFFF,
        len(payload),
    )
    return header + payload


def pack_ego_dbw(
    seq: int,
    capture_ts_ns: int,
    *,
    x: float,
    y: float,
    yaw: float,
    vx: float,
    ax: float,
    steer_rad: float,
    brake_pct: float,
    throttle_pct: float,
    dbw_stage: int,
    supervisor_state: int,
    gear: int,
    mrm_profile: int,
    aeb_ttc_s: float,
    radar_ttc_s: float,
    override_flags: int,
    capture_age_ms: float,
    yaw_rate: float = 0.0,
) -> bytes:
    payload = _EGO_STRUCT.pack(
        float(x),
        float(y),
        float(yaw),
        float(vx),
        float(ax),
        float(steer_rad),
        float(brake_pct),
        float(throttle_pct),
        int(dbw_stage) & 0xFF,
        int(supervisor_state) & 0xFF,
        int(gear) & 0xFF,
        int(mrm_profile) & 0xFF,
        float(aeb_ttc_s),
        float(radar_ttc_s),
        int(override_flags) & 0xFFFFFFFF,
        float(capture_age_ms),
        float(yaw_rate),
    )
    return wrap_frame(MSG_EGO_DBW, seq, capture_ts_ns, payload)


def pack_sensor_sync(
    seq: int,
    capture_ts_ns: int,
    enabled_mask: int,
    valid_mask: int,
    sensors: Sequence[Dict[str, object]],
) -> bytes:
    buf = bytearray(_SENSOR_HEADER.pack(enabled_mask & 0xFFFFFFFF, valid_mask & 0xFFFFFFFF, len(sensors), 0))
    for s in sensors:
        flags = (1 if s.get("driver_running") else 0) | (2 if s.get("hub_enabled") else 0)
        buf.extend(
            _SENSOR_ITEM.pack(
                int(s.get("mask_bit", 0)) & 0xFFFFFFFF,
                UNIT_STATE_CODE.get(str(s.get("unit_state", "STOPPED")), 0),
                ROLE_CODE.get(str(s.get("model_role", "unused")), 0),
                flags,
                0,
                float(s.get("fps", 0.0)),
                float(s.get("drop_pct", 0.0)),
                float(s.get("skew_ms", 0.0)),
            )
        )
    return wrap_frame(MSG_SENSOR_SYNC, seq, capture_ts_ns, bytes(buf))


def pack_trajectory(
    seq: int,
    capture_ts_ns: int,
    points: Sequence[Tuple[float, float, float, float, float]],
    *,
    valid: bool,
    shadow_diverged: bool,
    ade_m: float,
    fde_1s_m: float,
    fde_2s_m: float,
    fde_3s_m: float,
    lat_err_1s_m: float = 0.0,
    lon_err_1s_m: float = 0.0,
    gate_reason_code: int = 0,
) -> bytes:
    pts = points[:64]
    buf = bytearray(
        _TRAJ_HEADER.pack(
            len(pts),
            1 if valid else 0,
            1 if shadow_diverged else 0,
            int(gate_reason_code) & 0xFF,
            0,
            0,
            float(ade_m),
            float(fde_1s_m),
            float(fde_2s_m),
            float(fde_3s_m),
            float(lat_err_1s_m),
            float(lon_err_1s_m),
            0.0,
            0.0,
        )
    )
    for x, y, yaw, vx, t in pts:
        buf.extend(_TRAJ_PT.pack(float(x), float(y), float(yaw), float(vx), float(t)))
    return wrap_frame(MSG_TRAJECTORY, seq, capture_ts_ns, bytes(buf))


def pack_latency(
    seq: int,
    capture_ts_ns: int,
    *,
    sync_ms: float,
    encode_ms: float,
    lan_rtt_ms: float,
    infer_ms: float,
    decode_ms: float,
    bridge_ms: float,
    total_ms: float,
    budget_ms: float,
    agent_lease_ms: float,
) -> bytes:
    payload = _LATENCY_STRUCT.pack(
        float(sync_ms),
        float(encode_ms),
        float(lan_rtt_ms),
        float(infer_ms),
        float(decode_ms),
        float(bridge_ms),
        float(total_ms),
        float(budget_ms),
        float(agent_lease_ms),
    )
    return wrap_frame(MSG_LATENCY, seq, capture_ts_ns, payload)


def pack_recorder_device(
    seq: int,
    capture_ts_ns: int,
    *,
    write_mbps: float,
    free_gb: float,
    ring_fill_pct: float,
    gpu_vram_pct: float,
    rec_mode: int,
    recording: bool,
    disk_level: int,
    link_state: int,
    link_mbps: int,
    ptp_offset_us: int,
) -> bytes:
    payload = _REC_DEV_STRUCT.pack(
        float(write_mbps),
        float(free_gb),
        float(ring_fill_pct),
        float(gpu_vram_pct),
        int(rec_mode) & 0xFF,
        1 if recording else 0,
        int(disk_level) & 0xFF,
        int(link_state) & 0xFF,
        max(0, min(65535, int(link_mbps // 10))),
        max(0, min(65535, int(abs(ptp_offset_us)))),
    )
    return wrap_frame(MSG_RECORDER_DEVICE, seq, capture_ts_ns, payload)


def pack_bev_lidar(seq: int, capture_ts_ns: int, points_xyzi: Sequence[Tuple[float, float, float, int]]) -> bytes:
    """Quantize LiDAR points to int16 centimeters + uint8 intensity (7 B/pt)."""
    pts = points_xyzi[:30000]
    buf = bytearray(struct.pack("<I", len(pts)))
    pack_into = struct.Struct("<hhhB").pack
    for x, y, z, inten in pts:
        xi = max(-32767, min(32767, int(round(x * 100.0))))
        yi = max(-32767, min(32767, int(round(y * 100.0))))
        zi = max(-32767, min(32767, int(round(z * 100.0))))
        buf.extend(pack_into(xi, yi, zi, max(0, min(255, int(inten)))))
    return wrap_frame(MSG_BEV_LIDAR, seq, capture_ts_ns, bytes(buf))


def pack_bev_radar(
    seq: int,
    capture_ts_ns: int,
    targets: Sequence[Tuple[float, float, float, float, float]],
) -> bytes:
    pts = targets[:128]
    buf = bytearray(struct.pack("<I", len(pts)))
    for x, y, vx, vy, rcs in pts:
        buf.extend(_RADAR_PT.pack(float(x), float(y), float(vx), float(vy), float(rcs)))
    return wrap_frame(MSG_BEV_RADAR, seq, capture_ts_ns, bytes(buf))


def pack_bev_trail(seq: int, capture_ts_ns: int, trail_xy: Sequence[Tuple[float, float]]) -> bytes:
    pts = trail_xy[-200:]
    buf = bytearray(struct.pack("<I", len(pts)))
    for x, y in pts:
        buf.extend(_TRAIL_PT.pack(float(x), float(y)))
    return wrap_frame(MSG_BEV_TRAIL, seq, capture_ts_ns, bytes(buf))


def unpack_header(frame: bytes) -> Tuple[int, int, int, int, int, int, int]:
    """Decode header for tests and diagnostics."""
    return _HEADER_STRUCT.unpack_from(frame, 0)
