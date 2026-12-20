"""Process Unit DAG Supervisor for e2e_orchestrator.

Manages Tier 0-4 units (10 sensors, local_odom, e2e_sensor_hub, dbw_bridge,
model_session, e2e_runtime_bridge, e2e_recorder) with dependency checks (409
Conflict guards), live sensor presets, health states, and per-unit ring logs.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import os
import threading
import time
from typing import Deque, Dict, List, Optional, Set, Tuple

# Canonical ModalityMask matching e2e/e2e_proto/include/e2e_proto/e2e_proto.hpp
MODALITY_MASK: Dict[str, int] = {
    "cam_front": 1 << 0,
    "cam_back": 1 << 1,
    "cam_fl": 1 << 2,
    "cam_bl": 1 << 3,
    "cam_fr": 1 << 4,
    "cam_br": 1 << 5,
    "lidar_main": 1 << 8,
    "radar_front": 1 << 12,
    "imu_raw": 1 << 16,
    "local_odom": 1 << 17,
    "gnss_rx": 1 << 18,
    "vehicle_can": 1 << 19,
}

ALL_CAMS_6 = 0x3F

SENSOR_SPECS: List[Dict[str, object]] = [
    {"id": "cam_front", "label": "CAM Front", "kind": "camera", "target_fps": 20.0, "mask_bit": 1 << 0, "default_on": True},
    {"id": "cam_back", "label": "CAM Back", "kind": "camera", "target_fps": 20.0, "mask_bit": 1 << 1, "default_on": True},
    {"id": "cam_fl", "label": "CAM Front-Left", "kind": "camera", "target_fps": 20.0, "mask_bit": 1 << 2, "default_on": True},
    {"id": "cam_bl", "label": "CAM Back-Left", "kind": "camera", "target_fps": 20.0, "mask_bit": 1 << 3, "default_on": True},
    {"id": "cam_fr", "label": "CAM Front-Right", "kind": "camera", "target_fps": 20.0, "mask_bit": 1 << 4, "default_on": True},
    {"id": "cam_br", "label": "CAM Back-Right", "kind": "camera", "target_fps": 20.0, "mask_bit": 1 << 5, "default_on": True},
    {"id": "lidar_main", "label": "LiDAR Main", "kind": "lidar", "target_fps": 10.0, "mask_bit": 1 << 8, "default_on": True},
    {"id": "radar_front", "label": "Radar Front", "kind": "radar", "target_fps": 15.0, "mask_bit": 1 << 12, "default_on": True},
    {"id": "imu_raw", "label": "IMU Raw", "kind": "imu", "target_fps": 100.0, "mask_bit": 1 << 16, "default_on": True},
    {"id": "gnss_rx", "label": "GNSS Rx", "kind": "gnss", "target_fps": 10.0, "mask_bit": 1 << 18, "default_on": True},
]

SENSOR_PRESETS: Dict[str, Dict[str, object]] = {
    "full_multimodal": {
        "id": "full_multimodal",
        "label": "Full Multi-Modal",
        "description": "6 cameras + LiDAR + Radar + IMU + GNSS",
        "enabled": [s["id"] for s in SENSOR_SPECS],
    },
    "vision_6cam": {
        "id": "vision_6cam",
        "label": "6-Cam Vision",
        "description": "All 6 cameras + IMU (LiDAR/Radar muted)",
        "enabled": ["cam_front", "cam_back", "cam_fl", "cam_bl", "cam_fr", "cam_br", "imu_raw"],
    },
    "front_only": {
        "id": "front_only",
        "label": "Front Only",
        "description": "Front camera + Radar + IMU (minimal bandwidth)",
        "enabled": ["cam_front", "radar_front", "imu_raw"],
    },
    "lidar_imu": {
        "id": "lidar_imu",
        "label": "LiDAR + IMU",
        "description": "LiDAR + IMU + GNSS (bench/localization check)",
        "enabled": ["lidar_main", "imu_raw", "gnss_rx"],
    },
}


class ConflictError(Exception):
    """Raised when a unit/sensor mutation violates active DAG or safety rules."""

    def __init__(self, code: str, message: str, blockers: Optional[List[str]] = None):
        super().__init__(message)
        self.code = code
        self.message = message
        self.blockers = blockers or []


@dataclass
class UnitRecord:
    unit_id: str
    tier: int
    label: str
    kind: str
    requires: List[str] = field(default_factory=list)
    wants: List[str] = field(default_factory=list)
    state: str = "STOPPED"
    driver_running: bool = False
    hub_enabled: bool = False
    restart_count: int = 0
    started_at: float = 0.0
    last_transition_ts: float = field(default_factory=time.time)
    cpu_pct: float = 0.0
    rss_mb: float = 0.0
    last_error: str = ""
    logs: Deque[str] = field(default_factory=lambda: deque(maxlen=2000))

    def append_log(self, line: str) -> None:
        stamp = time.strftime("%H:%M:%S", time.localtime())
        self.logs.append(f"[{stamp}] [{self.unit_id}] {line}")


class DagSupervisor:
    """Thread-safe DAG unit supervisor with dependency guards and ring logs."""

    def __init__(
        self,
        available_specs: Optional[List[Dict[str, object]]] = None,
        initial_sensors_running: bool = True,
    ) -> None:
        self._lock = threading.RLock()
        self.units: Dict[str, UnitRecord] = {}
        self.active_specs: List[Dict[str, object]] = (
            [dict(s) for s in available_specs] if available_specs is not None else [dict(s) for s in SENSOR_SPECS]
        )
        self.active_presets: Dict[str, Dict[str, object]] = {}
        self._initial_sensors_running = bool(initial_sensors_running)
        self.active_preset: str = "full_multimodal"
        self.model_required_mask: int = ALL_CAMS_6 | MODALITY_MASK["imu_raw"] | MODALITY_MASK["local_odom"]
        self.model_optional_mask: int = (
            MODALITY_MASK["lidar_main"]
            | MODALITY_MASK["radar_front"]
            | MODALITY_MASK["gnss_rx"]
            | MODALITY_MASK["vehicle_can"]
        )
        self.auto_mode_active: bool = False
        self._event_cb = None
        self._init_default_dag()
        self._rebuild_presets()

    def set_event_callback(self, cb) -> None:
        self._event_cb = cb

    def _emit_event(self, kind: str, data: Dict[str, object]) -> None:
        if self._event_cb is not None:
            try:
                self._event_cb(kind, data)
            except Exception:
                pass

    def _init_default_dag(self) -> None:
        now = time.time()
        run_init = self._initial_sensors_running
        # Tier 0: all canonical sensors plus any extra sensors in active_specs (e.g. vehicle_can).
        spec_by_id = {str(s["id"]): s for s in self.active_specs}
        all_tier0_ids = list(dict.fromkeys([str(b["id"]) for b in SENSOR_SPECS] + list(spec_by_id.keys())))
        base_by_id = {str(b["id"]): b for b in SENSOR_SPECS}
        for uid in all_tier0_ids:
            spec = spec_by_id[uid] if uid in spec_by_id else base_by_id[uid]
            is_avail = uid in spec_by_id
            running = bool(run_init and is_avail)
            rec = UnitRecord(
                unit_id=uid,
                tier=0,
                label=str(spec["label"]),
                kind="sensor",
                state="HEALTHY" if running else "STOPPED",
                driver_running=running,
                hub_enabled=bool(spec.get("default_on", True)) if is_avail else False,
                started_at=now if running else 0.0,
                last_transition_ts=now,
                cpu_pct=(2.2 if spec["kind"] == "camera" else (4.5 if spec["kind"] == "lidar" else 0.8)) if running else 0.0,
                rss_mb=(48.0 if spec["kind"] == "camera" else (112.0 if spec["kind"] == "lidar" else 22.0)) if running else 0.0,
            )
            if running:
                rec.append_log(f"Unit online (target {spec['target_fps']:.0f} Hz, loopback DDS)")
            else:
                rec.append_log("Standby (driver stopped)" if is_avail else "Disabled by sensor profile")
            self.units[uid] = rec

        # Tier 1: local_odom
        odom = UnitRecord(
            unit_id="local_odom",
            tier=1,
            label="Local Wheel-IMU Odom",
            kind="ego",
            requires=["imu_raw"],
            wants=["gnss_rx", "dbw_bridge"],
            state="HEALTHY",
            driver_running=True,
            hub_enabled=True,
            started_at=now,
            cpu_pct=3.1,
            rss_mb=42.0,
        )
        odom.append_log("LocalOdomIntegrator 200Hz running (NDT-free, gyro bias tracker active)")
        self.units["local_odom"] = odom

        # Tier 2: e2e_sensor_hub
        hub = UnitRecord(
            unit_id="e2e_sensor_hub",
            tier=2,
            label="E2E Sensor Hub",
            kind="data_plane",
            requires=["local_odom"],
            wants=[str(s["id"]) for s in SENSOR_SPECS],
            state="HEALTHY",
            driver_running=True,
            hub_enabled=True,
            started_at=now,
            cpu_pct=8.4,
            rss_mb=245.0,
        )
        hub.append_log("Anchor soft-sync active (LIDAR_MAIN -> CAM_FRONT fallback), /dev/shm ring ready")
        self.units["e2e_sensor_hub"] = hub

        # Tier 3: dbw_bridge (starts DISCONNECTED/STOPPED for bench safety!)
        dbw = UnitRecord(
            unit_id="dbw_bridge",
            tier=3,
            label="DBW Bridge & Safety",
            kind="actuation",
            requires=["local_odom"],
            state="STOPPED",
            driver_running=False,
            hub_enabled=False,
            cpu_pct=0.0,
            rss_mb=0.0,
        )
        dbw.append_log("Stage DISCONNECTED: CAN TX stopped, actuation_relay muted")
        self.units["dbw_bridge"] = dbw

        # Tier 4: model_session, e2e_runtime_bridge, e2e_recorder
        model_u = UnitRecord(
            unit_id="model_session",
            tier=4,
            label="E2E Model Session",
            kind="model",
            requires=["e2e_sensor_hub"],
            state="STOPPED",
            driver_running=False,
            hub_enabled=False,
        )
        model_u.append_log("No active model session")
        self.units["model_session"] = model_u

        bridge = UnitRecord(
            unit_id="e2e_runtime_bridge",
            tier=4,
            label="E2E Runtime Bridge",
            kind="runtime",
            requires=["e2e_sensor_hub", "local_odom"],
            wants=["model_session"],
            state="HEALTHY",
            driver_running=True,
            hub_enabled=True,
            started_at=now,
            cpu_pct=2.0,
            rss_mb=38.0,
        )
        bridge.append_log("SE(3) trajectory transformer & Shadow ADE/FDE evaluator online")
        self.units["e2e_runtime_bridge"] = bridge

        rec_u = UnitRecord(
            unit_id="e2e_recorder",
            tier=4,
            label="MCAP Ring Recorder",
            kind="recorder",
            wants=["e2e_sensor_hub", "local_odom", "e2e_runtime_bridge"],
            state="HEALTHY",
            driver_running=True,
            hub_enabled=True,
            started_at=now,
            cpu_pct=1.4,
            rss_mb=96.0,
        )
        rec_u.append_log("McapLiteWriter standby (30s 1-sec segment ring ready)")
        self.units["e2e_recorder"] = rec_u

    def set_model_requirements(self, required_mask: int, optional_mask: int) -> None:
        with self._lock:
            self.model_required_mask = int(required_mask)
            self.model_optional_mask = int(optional_mask)
            self._reconcile_model_health()

    def set_auto_mode(self, active: bool) -> None:
        with self._lock:
            self.auto_mode_active = bool(active)

    def set_unit_state(self, unit_id: str, state: str, message: str = "", running: Optional[bool] = None) -> None:
        with self._lock:
            rec = self.units.get(unit_id)
            if not rec:
                return
            changed = rec.state != state
            rec.state = state
            rec.last_transition_ts = time.time()
            if running is not None:
                rec.driver_running = running
                if running and rec.started_at == 0.0:
                    rec.started_at = time.time()
                elif not running:
                    rec.cpu_pct = 0.0
                    rec.rss_mb = 0.0
            if message:
                rec.append_log(message)
            if changed:
                self._emit_event("unit_state", {"unit_id": unit_id, "state": state, "message": message})

    def _rebuild_presets(self) -> None:
        avail_ids = [str(s["id"]) for s in self.active_specs]
        avail_set = set(avail_ids)
        rebuilt: Dict[str, Dict[str, object]] = {}
        seen_sets: List[frozenset[str]] = []

        if len(avail_ids) < len(SENSOR_SPECS) and avail_ids:
            rebuilt["all_available"] = {
                "id": "all_available",
                "label": "All Available",
                "description": f"All {len(avail_ids)} configured sensors",
                "enabled": list(avail_ids),
            }
            seen_sets.append(frozenset(avail_ids))

        for pid, preset in SENSOR_PRESETS.items():
            filtered = [str(sid) for sid in preset["enabled"] if sid in avail_set]  # type: ignore[union-attr]
            if not filtered:
                continue
            fs = frozenset(filtered)
            if fs in seen_sets:
                continue
            seen_sets.append(fs)
            rebuilt[pid] = {
                "id": pid,
                "label": preset["label"],
                "description": preset["description"],
                "enabled": filtered,
            }

        self.active_presets = rebuilt
        if self.active_preset not in self.active_presets:
            self.active_preset = next(iter(self.active_presets.keys()), "custom")

    def reconfigure_sensors(
        self,
        available_specs: List[Dict[str, object]],
        initial_running: Optional[bool] = None,
    ) -> None:
        with self._lock:
            self.active_specs = [dict(s) for s in available_specs]
            avail_by_id = {str(s["id"]): s for s in self.active_specs}
            now = time.time()
            all_ids = list(
                dict.fromkeys([str(b["id"]) for b in SENSOR_SPECS] + list(avail_by_id.keys()))
            )
            for uid in all_ids:
                u = self.units.get(uid)
                if u is None and uid in avail_by_id:
                    spec = avail_by_id[uid]
                    run = bool(initial_running) if initial_running is not None else False
                    u = UnitRecord(
                        unit_id=uid,
                        tier=0,
                        label=str(spec["label"]),
                        kind="sensor",
                        state="HEALTHY" if run else "STOPPED",
                        driver_running=run,
                        hub_enabled=bool(spec.get("default_on", True)),
                        started_at=now if run else 0.0,
                        last_transition_ts=now,
                    )
                    self.units[uid] = u
                    continue
                if u is None:
                    continue
                if uid in avail_by_id:
                    spec = avail_by_id[uid]
                    u.label = str(spec["label"])
                    if initial_running is not None:
                        u.driver_running = bool(initial_running)
                        u.hub_enabled = bool(spec.get("default_on", True))
                        u.state = "HEALTHY" if initial_running else "STOPPED"
                        u.started_at = now if initial_running else 0.0
                        u.last_transition_ts = now
                else:
                    u.driver_running = False
                    u.hub_enabled = False
                    u.state = "STOPPED"
                    u.cpu_pct = 0.0
                    u.rss_mb = 0.0
                    u.last_transition_ts = now
            self._rebuild_presets()
            self._reconcile_model_health()

    def set_all_sensors_state(self, running: bool) -> None:
        with self._lock:
            now = time.time()
            for spec in self.active_specs:
                uid = str(spec["id"])
                u = self.units.get(uid)
                if u is None:
                    continue
                u.driver_running = bool(running)
                u.state = "HEALTHY" if (running and u.hub_enabled) else ("SOFT_MUTED" if running else "STOPPED")
                if running:
                    u.started_at = u.started_at or now
                    u.cpu_pct = 2.2 if spec["kind"] == "camera" else (4.5 if spec["kind"] == "lidar" else 0.8)
                    u.rss_mb = 48.0 if spec["kind"] == "camera" else (112.0 if spec["kind"] == "lidar" else 22.0)
                else:
                    u.cpu_pct = 0.0
                    u.rss_mb = 0.0
                u.last_transition_ts = now
            self._reconcile_model_health()

    def sync_live_sensor_state(
        self,
        sensor_id: str,
        *,
        state: str,
        driver_running: bool,
        hub_enabled: Optional[bool] = None,
        note: str = "",
    ) -> None:
        with self._lock:
            u = self.units.get(sensor_id)
            if u is None:
                return
            changed = (u.state != state) or (u.driver_running != driver_running)
            u.state = state
            u.driver_running = bool(driver_running)
            if hub_enabled is not None:
                u.hub_enabled = bool(hub_enabled)
            if changed:
                u.last_transition_ts = time.time()
                if driver_running and u.started_at == 0.0:
                    u.started_at = u.last_transition_ts
                elif not driver_running:
                    u.started_at = 0.0
                if note:
                    u.append_log(note)

    def stream_enabled_mask(self) -> int:
        with self._lock:
            mask = 0
            for spec in self.active_specs:
                uid = str(spec["id"])
                u = self.units[uid]
                if u.driver_running and u.hub_enabled:
                    mask |= int(spec["mask_bit"])
            return mask

    def modality_valid_mask(self, simulated_drop_ids: Optional[Set[str]] = None) -> int:
        drops = simulated_drop_ids or set()
        with self._lock:
            mask = 0
            for spec in self.active_specs:
                uid = str(spec["id"])
                u = self.units[uid]
                if u.driver_running and u.hub_enabled and u.state == "HEALTHY" and uid not in drops:
                    mask |= int(spec["mask_bit"])
            if self.units["local_odom"].state == "HEALTHY":
                mask |= MODALITY_MASK["local_odom"]
            return mask

    def model_role_for(self, sensor_id: str) -> str:
        bit = MODALITY_MASK.get(sensor_id, 0)
        if not bit:
            return "unused"
        if self.model_required_mask & bit:
            return "required"
        if self.model_optional_mask & bit:
            return "optional"
        return "unused"

    def _active_dependents(self, unit_id: str) -> List[str]:
        blockers: List[str] = []
        for u in self.units.values():
            if u.unit_id == unit_id:
                continue
            if unit_id in u.requires and u.driver_running and u.state not in ("STOPPED", "FAILED"):
                blockers.append(u.unit_id)
        return blockers

    def _reconcile_model_health(self) -> None:
        m = self.units["model_session"]
        if not m.driver_running or m.state in ("STOPPED", "STARTING", "WARMING", "FAILED"):
            return
        missing = self.missing_required_modalities()
        if missing:
            if m.state != "DEGRADED":
                m.state = "DEGRADED"
                m.append_log(f"DEGRADED: missing required modalities {missing}")
                self._emit_event("unit_state", {"unit_id": "model_session", "state": "DEGRADED", "missing": missing})
        elif m.state == "DEGRADED":
            m.state = "HEALTHY"
            m.append_log("All required modalities restored -> HEALTHY")
            self._emit_event("unit_state", {"unit_id": "model_session", "state": "HEALTHY"})

    def missing_required_modalities(self) -> List[str]:
        with self._lock:
            valid = self.modality_valid_mask()
            missing: List[str] = []
            for spec in self.active_specs:
                bit = int(spec["mask_bit"])
                if (self.model_required_mask & bit) and not (valid & bit):
                    missing.append(str(spec["id"]))
            if (self.model_required_mask & MODALITY_MASK["local_odom"]) and not (valid & MODALITY_MASK["local_odom"]):
                missing.append("local_odom")
            return missing

    def patch_sensor(
        self,
        sensor_id: str,
        hub_enabled: Optional[bool] = None,
        driver_running: Optional[bool] = None,
        force: bool = False,
    ) -> Dict[str, object]:
        spec = next((s for s in self.active_specs if s["id"] == sensor_id), None)
        if spec is None:
            raise KeyError(sensor_id)

        with self._lock:
            u = self.units[sensor_id]
            new_driver = u.driver_running if driver_running is None else bool(driver_running)
            new_hub = u.hub_enabled if hub_enabled is None else bool(hub_enabled)

            disabling = (u.driver_running and not new_driver) or (u.hub_enabled and not new_hub)
            if disabling:
                blockers: List[str] = []
                if not new_driver:
                    blockers.extend(self._active_dependents(sensor_id))
                role = self.model_role_for(sensor_id)
                model_active = self.units["model_session"].driver_running and self.units["model_session"].state in (
                    "HEALTHY",
                    "DEGRADED",
                    "WARMING",
                )
                if role == "required" and self.auto_mode_active and not force:
                    raise ConflictError(
                        "AUTO_MODE_LOCKED",
                        f"Cannot disable required sensor '{sensor_id}' while in AUTO mode.",
                        blockers=["AUTO_MODE", "model_session"],
                    )
                if blockers and not force:
                    raise ConflictError(
                        "DEPENDENCY_BLOCKED",
                        f"Unit '{sensor_id}' is required by active units: {', '.join(blockers)}.",
                        blockers=blockers,
                    )
                if role == "required" and model_active and not force:
                    raise ConflictError(
                        "MODEL_REQUIRED_MODALITY",
                        f"Sensor '{sensor_id}' is required by the active model manifest.",
                        blockers=["model_session"],
                    )

            u.driver_running = new_driver
            u.hub_enabled = new_hub
            if not new_driver:
                u.state = "STOPPED"
                u.cpu_pct = 0.0
                u.rss_mb = 0.0
                u.append_log("Driver stopped (hot-unplugged from hub)")
            elif not new_hub:
                u.state = "SOFT_MUTED"
                u.cpu_pct = 1.1
                u.rss_mb = 28.0 if spec["kind"] == "camera" else 32.0
                u.append_log("Hub subscription muted (driver remains warm)")
            else:
                u.state = "HEALTHY"
                u.started_at = time.time()
                u.cpu_pct = 2.2 if spec["kind"] == "camera" else (4.5 if spec["kind"] == "lidar" else 0.8)
                u.rss_mb = 48.0 if spec["kind"] == "camera" else (112.0 if spec["kind"] == "lidar" else 22.0)
                u.append_log("Driver active & hub streaming enabled")
            u.last_transition_ts = time.time()
            self.active_preset = "custom"
            self._reconcile_model_health()
            self._emit_event(
                "sensor_updated",
                {"id": sensor_id, "state": u.state, "driver_running": u.driver_running, "hub_enabled": u.hub_enabled},
            )
            return self.sensor_dict(spec, {})

    def apply_preset(self, preset_id: str, force: bool = False) -> List[Dict[str, object]]:
        preset = self.active_presets.get(preset_id) or SENSOR_PRESETS.get(preset_id)
        if preset is None:
            raise KeyError(preset_id)
        enabled_set = set(preset["enabled"])  # type: ignore[arg-type]

        with self._lock:
            missing_req: List[str] = []
            blockers: List[str] = []
            for spec in self.active_specs:
                sid = str(spec["id"])
                if sid not in enabled_set:
                    if self.model_role_for(sid) == "required":
                        missing_req.append(sid)
                    blockers.extend(self._active_dependents(sid))
            blockers = sorted(set(blockers))

            if missing_req and self.auto_mode_active and not force:
                raise ConflictError(
                    "AUTO_MODE_LOCKED",
                    f"Preset '{preset_id}' disables required sensors in AUTO mode: {', '.join(missing_req)}",
                    blockers=["AUTO_MODE", *missing_req],
                )
            if blockers and not force:
                raise ConflictError(
                    "DEPENDENCY_BLOCKED",
                    f"Preset '{preset_id}' conflicts with required active units: {', '.join(blockers)}",
                    blockers=blockers,
                )
            model_active = self.units["model_session"].driver_running and self.units["model_session"].state in (
                "HEALTHY",
                "DEGRADED",
                "WARMING",
            )
            if missing_req and model_active and not force:
                raise ConflictError(
                    "MODEL_REQUIRED_MODALITY",
                    f"Preset '{preset_id}' drops model-required sensors: {', '.join(missing_req)}",
                    blockers=missing_req,
                )

            for spec in self.active_specs:
                sid = str(spec["id"])
                want_on = sid in enabled_set
                u = self.units[sid]
                if want_on:
                    u.driver_running = True
                    u.hub_enabled = True
                    u.state = "HEALTHY"
                    u.cpu_pct = 2.2 if spec["kind"] == "camera" else (4.5 if spec["kind"] == "lidar" else 0.8)
                    u.rss_mb = 48.0 if spec["kind"] == "camera" else (112.0 if spec["kind"] == "lidar" else 22.0)
                else:
                    # Preserve Tier-0 unit if another active unit hard-requires it (force case)
                    u.hub_enabled = False
                    u.driver_running = bool(self._active_dependents(sid))
                    u.state = "SOFT_MUTED" if u.driver_running else "STOPPED"
                    if not u.driver_running:
                        u.cpu_pct = 0.0
                        u.rss_mb = 0.0
                u.last_transition_ts = time.time()
                u.append_log(f"Preset '{preset_id}' -> {u.state}")

            self.active_preset = preset_id
            self._reconcile_model_health()
            self._emit_event("preset_applied", {"preset_id": preset_id})
            return [self.sensor_dict(spec, {}) for spec in self.active_specs]

    def restart_unit(self, unit_id: str, force: bool = False) -> Dict[str, object]:
        with self._lock:
            u = self.units.get(unit_id)
            if u is None:
                raise KeyError(unit_id)
            if self.auto_mode_active and unit_id in ("local_odom", "e2e_sensor_hub", "dbw_bridge") and not force:
                raise ConflictError(
                    "AUTO_MODE_LOCKED",
                    f"Cannot restart critical unit '{unit_id}' while in AUTO mode.",
                    blockers=["AUTO_MODE"],
                )
            u.restart_count += 1
            u.last_transition_ts = time.time()
            u.append_log(f"Graceful SIGTERM -> restart #{u.restart_count}")
            if u.unit_id == "dbw_bridge" and not u.driver_running:
                u.state = "STOPPED"
                u.append_log("Unit remains STOPPED (DBW_DISCONNECTED)")
            else:
                u.driver_running = True
                u.state = "HEALTHY"
                u.started_at = time.time()
                u.append_log("Restart complete -> HEALTHY")
            self._reconcile_model_health()
            self._emit_event("unit_restarted", {"unit_id": unit_id, "restart_count": u.restart_count, "state": u.state})
            return self.unit_dict(u)

    def sensor_dict(self, spec: Dict[str, object], telemetry_override: Dict[str, Dict[str, float]]) -> Dict[str, object]:
        sid = str(spec["id"])
        u = self.units[sid]
        ov = telemetry_override.get(sid, {})
        active = u.driver_running and u.hub_enabled and u.state == "HEALTHY"
        return {
            "id": sid,
            "label": spec["label"],
            "kind": spec["kind"],
            "mask_bit": spec["mask_bit"],
            "process_id": str(spec.get("process_id", "") or ""),
            "topic": str(spec.get("topic", "") or ""),
            "unit_state": u.state,
            "driver_running": u.driver_running,
            "hub_enabled": u.hub_enabled,
            "target_fps": spec["target_fps"],
            "fps": ov.get("fps", float(spec["target_fps"]) if active else 0.0),
            "drop_pct": ov.get("drop_pct", 0.0 if active else 0.0),
            "skew_ms": ov.get("skew_ms", 0.0),
            "last_stamp_ns": int(ov.get("last_stamp_ns", time.monotonic_ns() if active else 0)),
            "model_role": self.model_role_for(sid),
            "restart_count": u.restart_count,
        }

    def list_sensors(self, telemetry_override: Optional[Dict[str, Dict[str, float]]] = None) -> Dict[str, object]:
        ov = telemetry_override or {}
        with self._lock:
            return {
                "active_preset": self.active_preset,
                "stream_enabled_mask": self.stream_enabled_mask(),
                "modality_valid_mask": self.modality_valid_mask(),
                "sensors": [self.sensor_dict(spec, ov) for spec in self.active_specs],
                "presets": list(self.active_presets.values()),
            }

    def unit_dict(self, u: UnitRecord) -> Dict[str, object]:
        return {
            "unit_id": u.unit_id,
            "tier": u.tier,
            "label": u.label,
            "kind": u.kind,
            "requires": list(u.requires),
            "wants": list(u.wants),
            "state": u.state,
            "driver_running": u.driver_running,
            "hub_enabled": u.hub_enabled,
            "restart_count": u.restart_count,
            "cpu_pct": round(u.cpu_pct, 1),
            "rss_mb": round(u.rss_mb, 1),
            "uptime_s": round(max(0.0, time.time() - u.started_at), 1) if u.driver_running and u.started_at else 0.0,
            "blockers": self._active_dependents(u.unit_id),
            "last_error": u.last_error,
        }

    def dag_snapshot(self) -> Dict[str, object]:
        with self._lock:
            nodes = [self.unit_dict(u) for u in self.units.values()]
            edges = []
            for u in self.units.values():
                for dep in u.requires:
                    edges.append({"from": dep, "to": u.unit_id, "type": "requires"})
                for dep in u.wants:
                    edges.append({"from": dep, "to": u.unit_id, "type": "wants"})
            return {
                "pid": os.getpid(),
                "timestamp": time.time(),
                "active_preset": self.active_preset,
                "stream_enabled_mask": self.stream_enabled_mask(),
                "modality_valid_mask": self.modality_valid_mask(),
                "nodes": nodes,
                "edges": edges,
            }

    def append_log(self, unit_id: str, line: str) -> None:
        with self._lock:
            u = self.units.get(unit_id)
            if u is not None:
                u.append_log(line)

    def get_logs(self, unit_id: str, tail: int = 500) -> List[str]:
        with self._lock:
            u = self.units.get(unit_id)
            if u is None:
                return []
            items = list(u.logs)
            return items[-tail:]
