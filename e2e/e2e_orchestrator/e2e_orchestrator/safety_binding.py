"""ctypes binding for /tmp/e2e_build/lib/libe2e_safety_supervisor.so with full Python parity fallback.

Matches e2e/e2e_safety_supervisor/include/e2e_safety_supervisor/c_api.h field-for-field.
"""

from __future__ import annotations

import ctypes
import math
from pathlib import Path
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

DEFAULT_LIB_PATH = "/tmp/e2e_build/lib/libe2e_safety_supervisor.so"

DBW_STAGE_NAMES = {0: "DISCONNECTED", 1: "STANDBY", 2: "ENGAGED"}
DBW_STAGE_IDS = {v: k for k, v in DBW_STAGE_NAMES.items()}

SUP_STATE_NAMES = {0: "DISCONNECTED", 1: "MANUAL", 2: "SHADOW", 3: "AUTO", 4: "MRM_STOP"}
SUP_STATE_IDS = {v: k for k, v in SUP_STATE_NAMES.items()}

MRM_PROFILE_NAMES = {0: "NONE", 1: "MODERATE", 2: "EMERGENCY"}
MRM_PROFILE_IDS = {v: k for k, v in MRM_PROFILE_NAMES.items()}

# Gear enum matching Autoware GearCommand
GEAR_NONE = 0
GEAR_NEUTRAL = 1
GEAR_DRIVE = 2
GEAR_REVERSE = 20
GEAR_PARK = 22

# Gate source IDs
GATE_BUILTIN = 0
GATE_STOP = 11
GATE_MAIN = 12
GATE_IN_LANE_STOP = 22

PREARM_ITEMS = [
    (1 << 0, "dbw_standby", "DBW Standby Active"),
    (1 << 1, "odom_fresh", "Local Odom Fresh (<100ms)"),
    (1 << 2, "aeb_healthy", "AEB Diagnostics Healthy"),
    (1 << 3, "model_traj_fresh", "Model Warm & Traj Fresh"),
    (1 << 4, "agent_lease_ok", "LAN Lease OK (<300ms)"),
    (1 << 5, "modalities_valid", "Required Modalities Valid"),
    (1 << 6, "gate_ready", "Command Gate TimeoutDiag OK"),
    (1 << 7, "stop_streaming", "Stop Hold Decel Streaming"),
    (1 << 8, "no_latched_fault", "No Override / MRM Latch"),
]
PREARM_ALL_MASK = 0x1FF


class E2EWaypointC(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("yaw", ctypes.c_float),
        ("vx", ctypes.c_float),
        ("ax", ctypes.c_float),
        ("time_from_start_s", ctypes.c_float),
    ]


class E2ESupervisorSnapshot(ctypes.Structure):
    _fields_ = [
        ("dbw_stage", ctypes.c_uint8),
        ("state", ctypes.c_uint8),
        ("mrm_profile", ctypes.c_uint8),
        ("relay_on", ctypes.c_uint8),
        ("gate_source_id", ctypes.c_uint16),
        ("transition_filter", ctypes.c_uint8),
        ("in_lane_stop_trigger", ctypes.c_uint8),
        ("op_mode", ctypes.c_uint8),
        ("op_mode_autoware_enabled", ctypes.c_uint8),
        ("gear_cmd", ctypes.c_uint8),
        ("hazard_lights_cmd", ctypes.c_uint8),
        ("turn_indicators_cmd", ctypes.c_uint8),
        ("override_latched", ctypes.c_uint8),
        ("estop_latched", ctypes.c_uint8),
        ("pre_arm_ok", ctypes.c_uint8),
        ("pre_arm_mask", ctypes.c_uint32),
        ("warn_flags", ctypes.c_uint32),
        ("aeb_emerg_active", ctypes.c_uint8),
        ("radar_ttc_warn", ctypes.c_uint8),
        ("radar_ttc_emerg", ctypes.c_uint8),
        ("traj_valid", ctypes.c_uint8),
        ("stop_cmd_velocity", ctypes.c_float),
        ("stop_cmd_acceleration", ctypes.c_float),
        ("stop_cmd_steering", ctypes.c_float),
        ("last_traj_age_ms", ctypes.c_float),
        ("min_radar_ttc_s", ctypes.c_float),
        ("max_traj_curvature", ctypes.c_float),
        ("ego_lat_offset_m", ctypes.c_float),
        ("ego_yaw_dev_rad", ctypes.c_float),
        ("accepted_traj_count", ctypes.c_uint64),
        ("rejected_traj_count", ctypes.c_uint64),
        ("last_accepted_traj_ns", ctypes.c_uint64),
        ("last_capture_timestamp_ns", ctypes.c_uint64),
        ("fault_reason", ctypes.c_char * 64),
        ("traj_reject_reason", ctypes.c_char * 64),
    ]


class _PythonSafetyFallback:
    """Pure-Python parity fallback implementing the same 5-state machine & 9-item pre-arm logic."""

    def __init__(self) -> None:
        self.dbw_stage = 0
        self.state = 0
        self.mrm_profile = 0
        self.relay_on = 0
        self.gate_source_id = GATE_BUILTIN
        self.transition_filter = 0
        self.in_lane_stop_trigger = 0
        self.op_mode = 1
        self.op_mode_autoware_enabled = 0
        self.gear_cmd = GEAR_NONE
        self.hazard_lights_cmd = 1
        self.override_latched = 0
        self.estop_latched = 0
        self.fault_reason = ""
        self.traj_reject_reason = ""
        self.traj_valid = 0
        self.accepted_traj_count = 0
        self.rejected_traj_count = 0
        self.last_accepted_traj_ns = 0
        self.last_capture_timestamp_ns = 0
        self.last_traj_age_ms = 9999.0
        self.min_radar_ttc_s = 999.0
        self.aeb_emerg_active = 0
        self.radar_ttc_warn = 0
        self.radar_ttc_emerg = 0
        self.warn_flags = 0

        self._ego_ns = 0
        self._vx = 0.0
        self._steer = 0.0
        self._control_mode = 4
        self._warmed_up = False
        self._agent_lease_ok = True
        self._valid_mask = 0
        self._req_mask = 0
        self._aeb_ns = 0
        self._aeb_level = 0
        self._aeb_present = False
        self._gate_ready = False
        self._stop_streaming = False
        self._engage_ns = 0
        self._pre_arm_mask = 0

    def update_ego(self, stamp_ns: int, x: float, y: float, yaw: float, vx: float, steer_rad: float, ctrl_mode: int) -> None:
        self._ego_ns = stamp_ns
        self._vx = vx
        self._steer = steer_rad
        self._control_mode = ctrl_mode

    def update_gate_ready(self, t_stop: bool, t_main: bool, t_inlane: bool, tick_ok: bool, src_id: int, stop_ok: bool) -> None:
        self._gate_ready = bool(t_stop and t_main and t_inlane and tick_ok)
        self._stop_streaming = bool(stop_ok)

    def update_model_health(self, warmed: bool, lease_ok: bool, valid_mask: int, req_mask: int) -> None:
        self._warmed_up = bool(warmed)
        self._agent_lease_ok = bool(lease_ok)
        self._valid_mask = valid_mask
        self._req_mask = req_mask

    def feed_trajectory(self, now_ns: int, cap_ns: int, points: Sequence[Tuple[float, float, float, float, float, float]]) -> bool:
        age_ms = max(0.0, (now_ns - cap_ns) / 1e6)
        self.last_traj_age_ms = age_ms
        self.last_capture_timestamp_ns = cap_ns
        if len(points) < 2:
            self.traj_valid = 0
            self.rejected_traj_count += 1
            self.traj_reject_reason = "too_few_points"
            return False
        for x, y, yaw, vx, ax, _t in points:
            if not all(math.isfinite(v) for v in (x, y, yaw, vx, ax)):
                self.traj_valid = 0
                self.rejected_traj_count += 1
                self.traj_reject_reason = "non_finite"
                return False
            if vx < -3.0 or vx > 25.0 or abs(ax) > 5.0:
                self.traj_valid = 0
                self.rejected_traj_count += 1
                self.traj_reject_reason = "vel_or_accel_limit"
                return False
        if age_ms > 500.0:
            self.traj_valid = 0
            self.rejected_traj_count += 1
            self.traj_reject_reason = "trajectory_stale"
            return False
        self.traj_valid = 1
        self.accepted_traj_count += 1
        self.last_accepted_traj_ns = now_ns
        self.traj_reject_reason = ""
        return True

    def feed_radar_target(self, pos_x: float, pos_y: float, vel_x: float) -> None:
        if 0.0 < pos_x < 30.0 and abs(pos_y) < 1.5 and vel_x < -0.5:
            ttc = pos_x / abs(vel_x)
            self.min_radar_ttc_s = min(self.min_radar_ttc_s, ttc)
            if ttc < 2.2:
                self.radar_ttc_warn = 1
            if ttc < 1.2 and pos_x < 15.0:
                self.radar_ttc_emerg = 1

    def set_aeb_status(self, stamp_ns: int, level: int, present: bool) -> None:
        self._aeb_ns = stamp_ns
        self._aeb_level = level
        self._aeb_present = present
        self.aeb_emerg_active = 1 if (present and level >= 2) else 0

    def set_human_override(self, now_ns: int, active: bool, ctrl_mode: int) -> None:
        self._control_mode = ctrl_mode
        if active and self.state in (3, 4):
            self.state = 1
            self.relay_on = 0
            self.gate_source_id = GATE_STOP
            self.op_mode = 1
            self.op_mode_autoware_enabled = 0
            self.in_lane_stop_trigger = 0
            self.mrm_profile = 0
            self.override_latched = 1
            self.fault_reason = "human_override"

    def _compute_prearm(self, now_ns: int) -> int:
        m = 0
        if self.dbw_stage >= 1:
            m |= 1 << 0
        if self._ego_ns > 0 and (now_ns - self._ego_ns) < 100_000_000:
            m |= 1 << 1
        if self._aeb_present and self._aeb_level < 2 and (now_ns - self._aeb_ns) < 500_000_000:
            m |= 1 << 2
        if self._warmed_up and self.traj_valid and self.last_traj_age_ms < 350.0:
            m |= 1 << 3
        if self._agent_lease_ok:
            m |= 1 << 4
        if (self._valid_mask & self._req_mask) == self._req_mask:
            m |= 1 << 5
        if self._gate_ready:
            m |= 1 << 6
        if self._stop_streaming:
            m |= 1 << 7
        if not self.override_latched and not self.estop_latched and self.state != 4:
            m |= 1 << 8
        return m

    def request_dbw_stage(self, now_ns: int, target: int, confirm: bool) -> bool:
        self._pre_arm_mask = self._compute_prearm(now_ns)
        if target == 0:
            self.dbw_stage = 0
            self.state = 0
            self.relay_on = 0
            self.gate_source_id = GATE_BUILTIN
            self.op_mode = 1
            self.op_mode_autoware_enabled = 0
            self.in_lane_stop_trigger = 0
            self.gear_cmd = GEAR_NONE
            return True
        if target == 1:
            self.dbw_stage = 1
            if self.state in (0, 3):
                self.state = 1
            self.relay_on = 0
            self.gate_source_id = GATE_STOP
            self.op_mode = 1
            self.op_mode_autoware_enabled = 0
            return True
        if target == 2:
            if not confirm or (self._pre_arm_mask & PREARM_ALL_MASK) != PREARM_ALL_MASK:
                return False
            self.dbw_stage = 2
            self.relay_on = 1
            self.transition_filter = 1
            self._engage_ns = now_ns
            return True
        return False

    def request_mode(self, now_ns: int, target: int) -> bool:
        if target == 1:
            self.state = 1
            self.relay_on = 0
            self.gate_source_id = GATE_STOP if self.dbw_stage >= 1 else GATE_BUILTIN
            self.op_mode = 1
            self.op_mode_autoware_enabled = 0
            self.in_lane_stop_trigger = 0
            return True
        if target == 2:
            if self.dbw_stage == 0:
                return False
            self.state = 2
            self.relay_on = 0
            self.gate_source_id = GATE_STOP
            self.op_mode = 1
            self.op_mode_autoware_enabled = 0
            return True
        if target == 3:
            self._pre_arm_mask = self._compute_prearm(now_ns)
            if self.dbw_stage != 2 or (self._pre_arm_mask & PREARM_ALL_MASK) != PREARM_ALL_MASK:
                return False
            self.state = 3
            self.relay_on = 1
            self.gate_source_id = GATE_MAIN
            self.op_mode = 2
            self.op_mode_autoware_enabled = 1
            self.gear_cmd = GEAR_DRIVE
            self.hazard_lights_cmd = 1
            self.transition_filter = 1
            self._engage_ns = now_ns
            return True
        return False

    def trigger_estop(self, profile: int = 2, reason: str = "estop") -> None:
        if self.dbw_stage == 0:
            return
        self.state = 4
        self.mrm_profile = profile if profile in (1, 2) else 2
        self.relay_on = 1
        self.in_lane_stop_trigger = 1
        self.gate_source_id = GATE_IN_LANE_STOP
        self.transition_filter = 0
        self.op_mode = 1
        self.op_mode_autoware_enabled = 0
        self.hazard_lights_cmd = 2
        self.gear_cmd = GEAR_NONE
        self.estop_latched = 1
        self.fault_reason = reason

    def reset_mrm(self, now_ns: int) -> bool:
        if abs(self._vx) >= 0.05 or self.aeb_emerg_active or self.radar_ttc_emerg:
            return False
        self.override_latched = 0
        self.estop_latched = 0
        self.mrm_profile = 0
        self.in_lane_stop_trigger = 0
        self.hazard_lights_cmd = 1
        self.fault_reason = ""
        self.state = 1 if self.dbw_stage >= 1 else 0
        self.relay_on = 0
        self.gate_source_id = GATE_STOP if self.dbw_stage >= 1 else GATE_BUILTIN
        return True

    def step(self, now_ns: int) -> None:
        if self.state == 3:
            if not self._agent_lease_ok:
                self.trigger_estop(1, "agent_lease_lost")
            elif self.aeb_emerg_active:
                self.trigger_estop(2, "aeb_emergency_stop")
            elif self.radar_ttc_emerg:
                self.trigger_estop(2, "radar_ttc_critical")
            elif self.transition_filter and (now_ns - self._engage_ns) >= 1_200_000_000:
                self.transition_filter = 0
        self._pre_arm_mask = self._compute_prearm(now_ns)
        self.min_radar_ttc_s = 999.0
        self.radar_ttc_warn = 0
        self.radar_ttc_emerg = 0


class SafetyBinding:
    """Thread-safe wrapper loading libe2e_safety_supervisor.so via ctypes, falling back to Python parity."""

    def __init__(self, lib_path: str = DEFAULT_LIB_PATH) -> None:
        self._lock = threading.RLock()
        self.backend = "python_fallback"
        self._lib = None
        self._handle = None
        self._py: Optional[_PythonSafetyFallback] = None
        self._mrm_reason_override = ""

        e2e_root = Path(__file__).resolve().parent.parent.parent
        candidates = [
            Path(lib_path),
            e2e_root / "build" / "lib" / "libe2e_safety_supervisor.so",
            e2e_root / "build" / "e2e_safety_supervisor" / "libe2e_safety_supervisor.so",
            e2e_root / "install" / "e2e_safety_supervisor" / "lib" / "libe2e_safety_supervisor.so",
        ]
        seen = set()
        for p in candidates:
            key = str(p)
            if key in seen:
                continue
            seen.add(key)
            if p.exists():
                try:
                    lib = ctypes.CDLL(str(p))
                    self._configure_ctypes(lib)
                    handle = lib.e2e_sup_create()
                    if handle:
                        self._lib = lib
                        self._handle = handle
                        self.backend = f"ctypes:{p}"
                        break
                except Exception:
                    self._lib = None
                    self._handle = None

        if self._handle is None:
            self._py = _PythonSafetyFallback()

    def _configure_ctypes(self, lib) -> None:
        c_u8, c_u16, c_u32, c_u64, c_i32, c_d = (
            ctypes.c_uint8,
            ctypes.c_uint16,
            ctypes.c_uint32,
            ctypes.c_uint64,
            ctypes.c_int32,
            ctypes.c_double,
        )
        lib.e2e_sup_create.restype = ctypes.c_void_p
        lib.e2e_sup_destroy.argtypes = [ctypes.c_void_p]
        lib.e2e_sup_update_ego.argtypes = [ctypes.c_void_p, c_u64, c_d, c_d, c_d, c_d, c_d, c_u8]
        lib.e2e_sup_update_gate_ready.argtypes = [ctypes.c_void_p, c_u8, c_u8, c_u8, c_u8, c_u16, c_u8]
        lib.e2e_sup_update_model_health.argtypes = [ctypes.c_void_p, c_u8, c_u8, c_u32, c_u32]
        lib.e2e_sup_feed_trajectory.argtypes = [ctypes.c_void_p, c_u64, c_u64, ctypes.POINTER(E2EWaypointC), ctypes.c_size_t]
        lib.e2e_sup_feed_trajectory.restype = c_i32
        lib.e2e_sup_feed_radar_target.argtypes = [ctypes.c_void_p, c_u64, c_u64, c_d, c_d, c_d, c_d, c_d, c_d, c_d]
        lib.e2e_sup_set_aeb_status.argtypes = [ctypes.c_void_p, c_u64, c_u8, c_u8]
        lib.e2e_sup_set_human_override.argtypes = [ctypes.c_void_p, c_u64, c_u8, c_u8]
        lib.e2e_sup_request_dbw_stage.argtypes = [ctypes.c_void_p, c_u64, c_u8, c_u8]
        lib.e2e_sup_request_dbw_stage.restype = c_i32
        lib.e2e_sup_request_mode.argtypes = [ctypes.c_void_p, c_u64, c_u8]
        lib.e2e_sup_request_mode.restype = c_i32
        lib.e2e_sup_trigger_estop.argtypes = [ctypes.c_void_p, c_u64, c_u8]
        lib.e2e_sup_reset_mrm.argtypes = [ctypes.c_void_p, c_u64]
        lib.e2e_sup_reset_mrm.restype = c_i32
        lib.e2e_sup_step.argtypes = [ctypes.c_void_p, c_u64]
        lib.e2e_sup_get_snapshot.argtypes = [ctypes.c_void_p, ctypes.POINTER(E2ESupervisorSnapshot)]

    def close(self) -> None:
        with self._lock:
            if self._lib is not None and self._handle is not None:
                self._lib.e2e_sup_destroy(self._handle)
                self._handle = None

    def update_ego(self, stamp_ns: int, x: float, y: float, yaw: float, vx: float, steer_rad: float, ctrl_mode: int) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_update_ego(self._handle, stamp_ns, x, y, yaw, vx, steer_rad, ctrl_mode)
            else:
                self._py.update_ego(stamp_ns, x, y, yaw, vx, steer_rad, ctrl_mode)

    def update_gate_ready(self, t_stop: bool, t_main: bool, t_inlane: bool, tick_ok: bool, src_id: int, stop_ok: bool) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_update_gate_ready(
                    self._handle, int(t_stop), int(t_main), int(t_inlane), int(tick_ok), src_id, int(stop_ok)
                )
            else:
                self._py.update_gate_ready(t_stop, t_main, t_inlane, tick_ok, src_id, stop_ok)

    def update_model_health(self, warmed: bool, lease_ok: bool, valid_mask: int, req_mask: int) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_update_model_health(
                    self._handle, int(warmed), int(lease_ok), valid_mask & 0xFFFFFFFF, req_mask & 0xFFFFFFFF
                )
            else:
                self._py.update_model_health(warmed, lease_ok, valid_mask, req_mask)

    def feed_trajectory(self, now_ns: int, cap_ns: int, points: Sequence[Tuple[float, float, float, float, float, float]]) -> bool:
        with self._lock:
            if self._handle is not None:
                n = len(points)
                arr_t = E2EWaypointC * n
                arr = arr_t()
                for i, (x, y, yaw, vx, ax, t) in enumerate(points):
                    arr[i] = E2EWaypointC(float(x), float(y), float(yaw), float(vx), float(ax), float(t))
                return self._lib.e2e_sup_feed_trajectory(self._handle, now_ns, cap_ns, arr, n) != 0
            return self._py.feed_trajectory(now_ns, cap_ns, points)

    def feed_radar_target(self, frame_id: int, stamp_ns: int, px: float, py: float, pz: float, vx: float, vy: float, vz: float, v_rad: float) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_feed_radar_target(self._handle, frame_id, stamp_ns, px, py, pz, vx, vy, vz, v_rad)
            else:
                self._py.feed_radar_target(px, py, vx)

    def set_aeb_status(self, stamp_ns: int, diag_level: int, present: bool) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_set_aeb_status(self._handle, stamp_ns, diag_level, int(present))
            else:
                self._py.set_aeb_status(stamp_ns, diag_level, present)

    def set_human_override(self, now_ns: int, override_active: bool, ctrl_mode: int) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_set_human_override(self._handle, now_ns, int(override_active), ctrl_mode)
            else:
                self._py.set_human_override(now_ns, override_active, ctrl_mode)

    def request_dbw_stage(self, now_ns: int, stage: str, confirm: bool = False) -> bool:
        tid = DBW_STAGE_IDS[stage]
        with self._lock:
            if self._handle is not None:
                return self._lib.e2e_sup_request_dbw_stage(self._handle, now_ns, tid, int(confirm)) != 0
            return self._py.request_dbw_stage(now_ns, tid, confirm)

    def request_mode(self, now_ns: int, mode: str) -> bool:
        tid = SUP_STATE_IDS[mode]
        with self._lock:
            if self._handle is not None:
                return self._lib.e2e_sup_request_mode(self._handle, now_ns, tid) != 0
            return self._py.request_mode(now_ns, tid)

    def trigger_estop(self, now_ns: int, profile: str = "EMERGENCY", reason: str = "estop") -> None:
        pid = MRM_PROFILE_IDS.get(profile, 2)
        with self._lock:
            self._mrm_reason_override = reason
            if self._handle is not None:
                self._lib.e2e_sup_trigger_estop(self._handle, now_ns, pid)
            else:
                self._py.trigger_estop(pid, reason)

    def reset_mrm(self, now_ns: int) -> bool:
        with self._lock:
            ok = (self._lib.e2e_sup_reset_mrm(self._handle, now_ns) != 0) if self._handle is not None else self._py.reset_mrm(now_ns)
            if ok:
                self._mrm_reason_override = ""
            return ok

    def step(self, now_ns: int) -> None:
        with self._lock:
            if self._handle is not None:
                self._lib.e2e_sup_step(self._handle, now_ns)
            else:
                self._py.step(now_ns)

    def snapshot(self) -> Dict[str, object]:
        with self._lock:
            if self._handle is not None:
                s = E2ESupervisorSnapshot()
                self._lib.e2e_sup_get_snapshot(self._handle, ctypes.byref(s))
                fault_r = s.fault_reason.decode("utf-8", errors="ignore").strip("\x00") or self._mrm_reason_override
                reject_r = s.traj_reject_reason.decode("utf-8", errors="ignore").strip("\x00")
                mask = int(s.pre_arm_mask)
                pre_ok = bool(s.pre_arm_ok)
                dbw_id, st_id, mrm_id = int(s.dbw_stage), int(s.state), int(s.mrm_profile)
                relay_on, gate_src = bool(s.relay_on), int(s.gate_source_id)
                gear_cmd, ov_lat, estop_lat = int(s.gear_cmd), bool(s.override_latched), bool(s.estop_latched)
                aeb_act, ttc_s = bool(s.aeb_emerg_active), float(s.min_radar_ttc_s)
                traj_val, age_ms = bool(s.traj_valid), float(s.last_traj_age_ms)
                in_lane = bool(s.in_lane_stop_trigger)
            else:
                p = self._py
                mask = int(p._pre_arm_mask)
                pre_ok = (mask & PREARM_ALL_MASK) == PREARM_ALL_MASK
                dbw_id, st_id, mrm_id = p.dbw_stage, p.state, p.mrm_profile
                relay_on, gate_src = bool(p.relay_on), int(p.gate_source_id)
                gear_cmd, ov_lat, estop_lat = p.gear_cmd, bool(p.override_latched), bool(p.estop_latched)
                aeb_act, ttc_s = bool(p.aeb_emerg_active), float(p.min_radar_ttc_s)
                traj_val, age_ms = bool(p.traj_valid), float(p.last_traj_age_ms)
                fault_r, reject_r = p.fault_reason or self._mrm_reason_override, p.traj_reject_reason
                in_lane = bool(p.in_lane_stop_trigger)

        prearm_list: List[Dict[str, object]] = []
        for bit, cid, label in PREARM_ITEMS:
            ok = bool(mask & bit)
            val = "PASS" if ok else "FAIL"
            if cid == "model_traj_fresh":
                val = f"{age_ms:.0f}ms" if age_ms < 5000 else "NO TRAJ"
            prearm_list.append({"id": cid, "label": label, "ok": ok, "value": val, "reason": "" if ok else label})

        return {
            "backend": self.backend,
            "stage_code": dbw_id,
            "stage": DBW_STAGE_NAMES.get(dbw_id, "DISCONNECTED"),
            "supervisor_state_code": st_id,
            "supervisor_state": SUP_STATE_NAMES.get(st_id, "DISCONNECTED"),
            "mrm_profile_code": mrm_id,
            "mrm_profile": MRM_PROFILE_NAMES.get(mrm_id, "NONE"),
            "mrm_reason": fault_r,
            "relay_on": relay_on,
            "gate_source": gate_src,
            "in_lane_stop_trigger": in_lane,
            "gear_cmd": gear_cmd,
            "override_latched": ov_lat,
            "estop_latched": estop_lat,
            "prearm_ok": pre_ok,
            "prearm_mask": mask,
            "prearm": prearm_list,
            "aeb_ok": not aeb_act,
            "aeb_emerg_active": aeb_act,
            "min_radar_ttc_s": ttc_s,
            "traj_valid": traj_val,
            "traj_reject_reason": reject_r,
            "last_traj_age_ms": age_ms,
        }
