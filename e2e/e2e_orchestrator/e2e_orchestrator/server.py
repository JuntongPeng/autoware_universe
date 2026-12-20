"""FastAPI control-plane server for e2e_orchestrator.

Serves:
  - Static e2e_cockpit_ui SPA at /
  - REST /api/v1/{sensors,units,dag,dbw,recorder,devices,sessions,sim,streams}
  - WebSockets /ws/telemetry (20Hz 0xE2E1 bin), /ws/bev (10Hz 0xE2E1 bin),
               /ws/events (JSON), /ws/logs/{target} (local ring or proxied e2e-agentd)
"""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import struct
import time
from typing import Any, Dict, List, Optional, Set

from fastapi import FastAPI, HTTPException, Query, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .agent_client import AgentClient
from .dag_supervisor import ConflictError, DagSupervisor
from .hil_simulator import HilSimulator
from .process_manager import BUILDABLE_PACKAGES, ProcessManager
from .recorder_engine import RecorderEngine, REC_MODE_CODE
from .ros_bridge import Ros2Bridge
from .sensor_config import load_sensor_config, save_sensor_config
from .safety_binding import (
    DEFAULT_LIB_PATH,
    GATE_IN_LANE_STOP,
    GATE_MAIN,
    GATE_STOP,
    GEAR_DRIVE,
    GEAR_NONE,
    GEAR_PARK,
    GEAR_REVERSE,
    SafetyBinding,
)
from .telemetry_packer import (
    pack_bev_lidar,
    pack_bev_radar,
    pack_bev_trail,
    pack_ego_dbw,
    pack_latency,
    pack_recorder_device,
    pack_sensor_sync,
    pack_trajectory,
)

UI_DIR = Path(__file__).resolve().parent.parent.parent / "e2e_cockpit_ui"


def _gear_ui_code(gear_cmd: int) -> int:
    # Map Autoware GearCommand enum -> compact UI enum (0=NONE,1=N,2=D,3=R,4=P)
    if gear_cmd == GEAR_DRIVE:
        return 2
    if gear_cmd == GEAR_REVERSE:
        return 3
    if gear_cmd == GEAR_PARK:
        return 4
    if gear_cmd == 1:
        return 1
    return 0


class SensorPatchReq(BaseModel):
    hub_enabled: Optional[bool] = None
    driver_running: Optional[bool] = None
    force: bool = False


class SensorConfigPatchReq(BaseModel):
    profile_name: Optional[str] = None
    viewport: Optional[Dict[str, Any]] = None
    sensors: Optional[Any] = None
    save: bool = True


class ForceReq(BaseModel):
    force: bool = False


class DbwStageReq(BaseModel):
    target: str
    confirm_token: str = ""


class DbwModeReq(BaseModel):
    mode: str


class EstopReq(BaseModel):
    source: str = "ui"
    profile: str = "EMERGENCY"


class RecorderStartReq(BaseModel):
    mode: str = "SHADOW_RING"
    profile: str = "minimal_shadow"
    tags: List[str] = []
    topics: Optional[List[str]] = None


class RecorderTopicsReq(BaseModel):
    topics: List[str]


class BookmarkReq(BaseModel):
    label: str = "bookmark"
    tags: List[str] = []
    flush_clip: bool = True


class TriggerPatchReq(BaseModel):
    ade_thresh_m: Optional[float] = None
    fde_3s_thresh_m: Optional[float] = None
    on_override: Optional[bool] = None
    on_aeb: Optional[bool] = None
    pre_s: Optional[float] = None
    post_s: Optional[float] = None


class StaticDeviceReq(BaseModel):
    host: str
    port: int = 8420


class SessionReq(BaseModel):
    device_id: str = "local-gpu0"
    model_id: str = "vad_carla_tiny_v1"
    checkpoint: str = ""
    transport_profile: str = "local_cuda_ipc"


class FaultReq(BaseModel):
    fault: str


class SystemModeReq(BaseModel):
    mode: str


class SystemDetachReq(BaseModel):
    detach_on_exit: bool


class SystemBuildReq(BaseModel):
    packages: Optional[List[str]] = None


class ProcessActionReq(BaseModel):
    params: Optional[Dict[str, Any]] = None


class VimbaxFeaturesReq(BaseModel):
    ExposureAuto: Optional[str] = None
    ExposureTimeAbs: Optional[float] = None
    GainAuto: Optional[str] = None
    Gain: Optional[float] = None
    BalanceWhiteAuto: Optional[str] = None
    AcquisitionFrameRateAbs: Optional[float] = None
    PixelFormat: Optional[str] = None
    StreamBytesPerSecond: Optional[int] = None


class OrchestratorRuntime:
    """Owns background simulation/safety/telemetry loop and connected WS clients."""

    def __init__(
        self,
        *,
        agent_url: str = "http://127.0.0.1:8420",
        bag_dir: str = "/tmp/e2e_bags",
        safety_lib_path: str = DEFAULT_LIB_PATH,
        mode: str = "hil",
        lidar_topic: str = "/sensing/lidar/top/pointcloud_before_sync",
        camera_compressed: bool = False,
        sensor_config: Optional[str] = None,
    ) -> None:
        self.mode = mode if mode in ("hil", "ros2") else "hil"
        self.lidar_topic = lidar_topic
        self.camera_compressed = camera_compressed
        self.sensor_cfg = load_sensor_config(sensor_config)
        self.dag = DagSupervisor(
            available_specs=self.sensor_cfg.enabled_specs(),
            initial_sensors_running=(self.mode == "hil"),
        )
        self.safety = SafetyBinding(safety_lib_path)
        self.recorder = RecorderEngine(bag_dir=bag_dir)
        self.recorder_profile: str = "training_full"
        self.recorder_custom_topics: List[str] = []
        self.agent = AgentClient(default_agent_url=agent_url)
        self.sim = HilSimulator()
        self.proc_mgr = ProcessManager(bag_dir=bag_dir, sensor_config=self.sensor_cfg)
        self.ros_bridge: Optional[Ros2Bridge] = (
            Ros2Bridge(
                lidar_topic=lidar_topic,
                camera_compressed=camera_compressed,
                sensor_config=self.sensor_cfg,
            )
            if self.mode == "ros2"
            else None
        )

        self.telemetry_clients: Set[WebSocket] = set()
        self.bev_clients: Set[WebSocket] = set()
        self.event_clients: Set[WebSocket] = set()
        self._event_loop: Optional[asyncio.AbstractEventLoop] = None
        self._bg_task: Optional[asyncio.Task[None]] = None
        self._seq: int = 0
        self._radar_frame_id: int = 0
        self._last_sim_snapshot: Dict[str, object] = {}
        self._last_sensor_override: Dict[str, Dict[str, float]] = {}
        self._last_sup_state: str = "DISCONNECTED"
        self._override_flags: int = 0
        self._agent_lease_lost_latched: bool = False
        self._start_ns = time.monotonic_ns()

        self.dag.set_event_callback(self.emit_event)
        self.recorder.set_event_callback(self.emit_event)
        self.agent.configure_callbacks(
            on_traj=self._on_remote_traj,
            on_lease_lost=self._on_agent_lease_lost,
            ego_provider=self._ego_provider_for_agent,
            log_cb=lambda msg: self.dag.append_log("model_session", msg),
        )

    def _ego_provider_for_agent(self):
        s = self._last_sim_snapshot
        return (
            float(s.get("x", 0.0)),
            float(s.get("y", 0.0)),
            float(s.get("yaw", 0.0)),
            float(s.get("vx", 0.0)),
            float(s.get("ax", 0.0)),
            float(s.get("yaw_rate", 0.0)),
            self.dag.stream_enabled_mask(),
            self.dag.modality_valid_mask(),
        )

    def _on_remote_traj(self, traj: Dict[str, object], e2e_ms: float) -> None:
        pts_raw = traj.get("points", [])
        pts_for_sup = []
        pts_for_sim = []
        ego_x = float(self._last_sim_snapshot.get("x", 0.0))
        ego_y = float(self._last_sim_snapshot.get("y", 0.0))
        ego_yaw = float(self._last_sim_snapshot.get("yaw", 0.0))
        import math
        c, s = math.cos(ego_yaw), math.sin(ego_yaw)
        for p in pts_raw:
            lx, ly, lyaw, vx, ax, t = p
            # Transform base_link -> odom frame
            ox = ego_x + c * lx - s * ly
            oy = ego_y + s * lx + c * ly
            oyaw = ego_yaw + lyaw
            pts_for_sup.append((ox, oy, oyaw, vx, ax, t))
            pts_for_sim.append((ox, oy, oyaw, vx, t))
        cap_ns = int(traj.get("capture_timestamp_ns", 0))
        now_ns = max(time.monotonic_ns(), cap_ns)
        if cap_ns == 0:
            cap_ns = now_ns
        infer_ms = float(traj.get("infer_ms", 25.0))
        self.sim.set_external_trajectory(pts_for_sim, cap_ns, infer_ms, max(0.2, e2e_ms - infer_ms))
        self.safety.feed_trajectory(now_ns, cap_ns, pts_for_sup)

    def _on_agent_lease_lost(self, reason: str) -> None:
        self._agent_lease_lost_latched = True
        self.dag.set_unit_state("model_session", "DEGRADED", f"Lease lost: {reason}")
        snap = self.safety.snapshot()
        if snap["supervisor_state"] == "AUTO":
            self.safety.trigger_estop(time.monotonic_ns(), "MODERATE", reason)
            self.emit_event("mrm_triggered", {"reason": reason, "profile": "MODERATE"})
            if self.recorder.triggers.get("on_aeb"):
                self.recorder.bookmark(label=reason, tags=["auto-trigger", "lan-lease"], flush_clip=True)

    def emit_event(self, event_type: str, data: Dict[str, object]) -> None:
        if self._event_loop is None or not self.event_clients:
            return
        payload = json.dumps({"type": event_type, "ts": time.time(), "data": data})
        for ws in list(self.event_clients):
            try:
                self._event_loop.call_soon_threadsafe(
                    lambda w=ws, p=payload: asyncio.create_task(self._safe_send_text(w, p))
                )
            except Exception:
                pass

    @staticmethod
    async def _safe_send_text(ws: WebSocket, text: str) -> None:
        try:
            await ws.send_text(text)
        except Exception:
            pass

    @staticmethod
    async def _safe_send_bytes(ws: WebSocket, data: bytes) -> None:
        try:
            await ws.send_bytes(data)
        except Exception:
            pass

    async def start(self) -> None:
        self._event_loop = asyncio.get_running_loop()
        if self.ros_bridge is not None:
            self.ros_bridge.start()
            self.dag.append_log("e2e_sensor_hub", "Live ROS 2 bridge attached (--mode ros2)")
            self._reconcile_ros2_sensors()
        self._bg_task = asyncio.create_task(self._tick_loop())

    def set_mode(self, target_mode: str) -> str:
        target = target_mode.lower().strip()
        if target not in ("hil", "ros2"):
            raise ValueError(f"Invalid mode '{target_mode}'. Expected 'hil' or 'ros2'.")
        if target == self.mode:
            return self.mode
        if target == "ros2":
            if self.ros_bridge is None:
                self.ros_bridge = Ros2Bridge(
                    lidar_topic=self.lidar_topic,
                    camera_compressed=self.camera_compressed,
                    sensor_config=self.sensor_cfg,
                )
            self.ros_bridge.start()
            self.mode = "ros2"
            self._reconcile_ros2_sensors()
            self.dag.append_log("e2e_sensor_hub", "Switched runtime mode -> ROS 2 Live")
        else:
            if self.ros_bridge is not None:
                self.ros_bridge.stop()
                self.ros_bridge = None
            self.mode = "hil"
            self.dag.set_all_sensors_state(True)
            self.dag.set_unit_state("local_odom", "HEALTHY", "HIL local odom resumed", running=True)
            self.dag.set_unit_state("e2e_sensor_hub", "HEALTHY", "HIL sensor hub resumed", running=True)
            self.dag.append_log("e2e_sensor_hub", "Switched runtime mode -> HIL Simulation")
        self.emit_event("system_mode", {"mode": self.mode})
        return self.mode

    def _sync_sensor_process(self, sensor_id: str, want_running: bool) -> Optional[str]:
        """Start or stop the real driver subprocess backing a sensor in ROS 2 mode."""
        if self.mode != "ros2":
            return None
        s2p = self.sensor_cfg.sensor_to_process()
        proc_id = s2p.get(sensor_id)
        if not proc_id:
            return None
        if want_running:
            self.proc_mgr.start_process(proc_id)
            return proc_id
        # Refcount shared drivers (e.g. imu_raw and gnss_rx both backed by novatel_oem7).
        peers = self.sensor_cfg.process_to_sensors().get(proc_id, [])
        still_needed = False
        for peer_id in peers:
            if peer_id == sensor_id:
                continue
            u = self.dag.units.get(peer_id)
            if u is not None and u.driver_running and u.hub_enabled:
                still_needed = True
                break
        if not still_needed:
            self.proc_mgr.stop_process(proc_id)
        return proc_id

    def _reconcile_ros2_sensors(
        self,
        ros_live: Optional[Dict[str, bool]] = None,
        ros_snap: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Dict[str, float]]:
        """Update DAG unit states and telemetry overrides from live ROS 2 + ProcessManager."""
        if ros_live is None:
            ros_live = self.ros_bridge.node_liveness() if self.ros_bridge is not None else {}
        if ros_snap is None:
            ros_snap = self.ros_bridge.snapshot_state() if self.ros_bridge is not None else {}
        hub_live = ros_snap.get("sensor_hub") if ros_live.get("sensor_hub") else None
        hub_streams = hub_live["streams"] if (hub_live and isinstance(hub_live.get("streams"), dict)) else {}
        direct_sensors = ros_snap.get("direct_sensors") if isinstance(ros_snap.get("direct_sensors"), dict) else {}
        s2p = self.sensor_cfg.sensor_to_process()

        # Reflect real liveness of hub/odom in ROS 2 mode so DAG guards never falsely block on HIL stubs.
        odom_ok = bool(ros_live.get("odom") or (hub_live and hub_live.get("odom_has_sample")))
        hub_ok = bool(ros_live.get("sensor_hub"))
        self.dag.sync_live_sensor_state(
            "local_odom",
            state="HEALTHY" if odom_ok else "STOPPED",
            driver_running=odom_ok,
        )
        hub_proc = self.proc_mgr.processes.get("e2e_sensor_hub")
        hub_running = bool(hub_ok or (hub_proc and hub_proc.state in ("RUNNING", "STARTING")))
        self.dag.sync_live_sensor_state(
            "e2e_sensor_hub",
            state="HEALTHY" if hub_ok else ("STARTING" if hub_running else "STOPPED"),
            driver_running=hub_running,
        )

        ov: Dict[str, Dict[str, float]] = {}
        for spec in self.dag.active_specs:
            sid = str(spec["id"])
            u = self.dag.units[sid]
            h_row = hub_streams.get(sid) or {}
            d_row = direct_sensors.get(sid) or {}
            h_fps = float(h_row.get("fps", 0.0))
            d_fps = float(d_row.get("fps", 0.0))

            if h_fps > 0.0:
                ov[sid] = dict(h_row)
                fps = h_fps
            elif d_fps > 0.0:
                ov[sid] = dict(d_row)
                fps = d_fps
            else:
                ov[sid] = {
                    "fps": 0.0,
                    "drop_pct": float(h_row.get("drop_pct", 0.0)),
                    "skew_ms": float(h_row.get("skew_ms", 0.0)),
                    "last_stamp_ns": 0,
                }
                fps = 0.0

            proc_id = s2p.get(sid, "")
            proc_st = self.proc_mgr.processes.get(proc_id) if proc_id else None
            proc_state = proc_st.state if proc_st is not None else "STOPPED"

            if fps > 0.0:
                live_state = "HEALTHY" if u.hub_enabled else "SOFT_MUTED"
                self.dag.sync_live_sensor_state(
                    sid,
                    state=live_state,
                    driver_running=True,
                    note=f"Live topic active ({fps:.1f} Hz)",
                )
            elif proc_state in ("RUNNING", "STARTING"):
                self.dag.sync_live_sensor_state(
                    sid,
                    state="STARTING",
                    driver_running=True,
                    note=f"Driver {proc_id} {proc_state} (waiting for messages)",
                )
            elif proc_state == "FAILED":
                self.dag.sync_live_sensor_state(
                    sid,
                    state="FAILED",
                    driver_running=False,
                    note=f"Driver {proc_id} FAILED (rc={proc_st.exit_code if proc_st else '?'})",
                )
            else:
                self.dag.sync_live_sensor_state(
                    sid,
                    state="STOPPED",
                    driver_running=False,
                )

        self._last_sensor_override = ov
        return ov

    def _apply_sensor_config_live(self, *, restart_bridge: bool = True) -> None:
        self.dag.reconfigure_sensors(
            self.sensor_cfg.enabled_specs(),
            initial_running=True if self.mode == "hil" else None,
        )
        self.proc_mgr.set_sensor_config(self.sensor_cfg)
        if self.mode == "ros2" and restart_bridge:
            if self.ros_bridge is not None:
                self.ros_bridge.stop()
            self.ros_bridge = Ros2Bridge(
                lidar_topic=self.lidar_topic,
                camera_compressed=self.camera_compressed,
                sensor_config=self.sensor_cfg,
            )
            self.ros_bridge.start()
            self._reconcile_ros2_sensors()
        self.emit_event("sensor_config_updated", self.sensor_cfg.to_dict())

    async def stop(self) -> None:
        if self._bg_task is not None:
            self._bg_task.cancel()
            try:
                await self._bg_task
            except asyncio.CancelledError:
                pass
        if self.ros_bridge is not None:
            self.ros_bridge.stop()
        self.proc_mgr.shutdown()
        self.agent.stop_session(force=True)
        self.safety.close()

    def _step_safety_and_sim(self) -> Dict[str, object]:
        now_ns = time.monotonic_ns()
        snap_before = self.safety.snapshot()
        sup_state_str = str(snap_before["supervisor_state"])
        sess = self.agent.active_session
        model_healthy = sess is not None and sess.state == "HEALTHY" and not sess.lease_lost

        sim_st = self.sim.step(sup_state_str, int(snap_before["mrm_profile_code"]), model_healthy)
        self._last_sim_snapshot = sim_st

        # Fault inputs
        brake_ov = self.sim.has_fault("brake_override")
        aeb_obs = self.sim.has_fault("aeb_obstacle")
        unplug = self.sim.has_fault("unplug_lan_cable")
        self._override_flags = 1 if brake_ov else 0

        # Update safety supervisor inputs
        ctrl_mode = 4 if brake_ov else (1 if sup_state_str in ("AUTO", "MRM_STOP") else 4)
        self.safety.update_ego(
            now_ns,
            float(sim_st["x"]),
            float(sim_st["y"]),
            float(sim_st["yaw"]),
            float(sim_st["vx"]),
            float(sim_st["steer_rad"]),
            ctrl_mode,
        )
        # Gate diagnostics & stop source ready once in STANDBY/ENGAGED and >0.5s elapsed
        tick_elapsed = (now_ns - self._start_ns) >= 500_000_000
        gate_ok = snap_before["stage_code"] >= 1 and tick_elapsed
        self.safety.update_gate_ready(
            gate_ok,
            gate_ok,
            gate_ok,
            tick_elapsed,
            int(snap_before["gate_source"]),
            gate_ok,
        )

        lease_ok = True
        if sess is not None and sess.is_remote:
            lease_ok = (not sess.lease_lost) and (not self._agent_lease_lost_latched) and (self.agent.lease_age_ms() < 300.0)
            if unplug:
                lease_ok = False
        elif unplug:
            lease_ok = False

        self.safety.update_model_health(
            model_healthy,
            lease_ok,
            self.dag.modality_valid_mask(),
            self.dag.model_required_mask,
        )

        # Feed AEB diagnostic
        self.safety.set_aeb_status(now_ns, 2 if aeb_obs else 0, True)

        # Feed radar targets (2 frames per tick for instant TTC trigger when fault active)
        for _ in range(2 if self.sim.has_fault("radar_cutin") else 1):
            self._radar_frame_id += 1
            for rx, ry, rvx, rvy, _rcs in sim_st["radar_targets"]:  # type: ignore[union-attr]
                self.safety.feed_radar_target(self._radar_frame_id, now_ns, rx, ry, 0.0, rvx, rvy, 0.0, rvx)

        # Feed local model trajectory when not receiving live TCP remote trajs
        if model_healthy and (sess is None or not sess.is_remote):
            pts6 = [(x, y, yaw, vx, 0.0, t) for (x, y, yaw, vx, t) in sim_st["traj_odom"]]  # type: ignore[union-attr]
            if len(pts6) >= 2:
                cap_ns = int(sim_st["traj_ts_ns"])
                feed_now_ns = max(time.monotonic_ns(), cap_ns)
                self.safety.feed_trajectory(feed_now_ns, cap_ns, pts6)
                now_ns = feed_now_ns

        if brake_ov:
            self.safety.set_human_override(now_ns, True, 4)

        self.safety.step(now_ns)
        snap = self.safety.snapshot()
        new_state = str(snap["supervisor_state"])
        self.dag.set_auto_mode(new_state == "AUTO")

        # Record ring samples & auto-trigger clip flushes
        self.recorder.push_sample(
            "/localization/kinematic_state",
            now_ns,
            {"x": sim_st["x"], "y": sim_st["y"], "yaw": sim_st["yaw"], "vx": sim_st["vx"], "state": new_state},
        )
        self.recorder.push_sample(
            "/e2e/shadow/metrics",
            now_ns,
            {"ade_m": sim_st["ade_m"], "fde_1s_m": sim_st["fde_1s_m"], "fde_2s_m": sim_st["fde_2s_m"], "fde_3s_m": sim_st["fde_3s_m"]},
        )
        if model_healthy:
            self.recorder.record_shadow_metric(float(sim_st["ade_m"]), float(sim_st["fde_3s_m"]))

        if new_state != self._last_sup_state:
            self.dag.append_log("dbw_bridge", f"Supervisor state: {self._last_sup_state} -> {new_state}")
            if new_state == "MRM_STOP":
                self.emit_event("mrm_triggered", {"reason": snap["mrm_reason"], "profile": snap["mrm_profile"]})
                if self.recorder.triggers.get("on_aeb"):
                    self.recorder.bookmark(
                        label=str(snap["mrm_reason"] or "mrm_stop"),
                        tags=["auto-trigger", "mrm"],
                        flush_clip=True,
                        ade_m=float(sim_st["ade_m"]),
                        fde_3s_m=float(sim_st["fde_3s_m"]),
                    )
            else:
                self.emit_event("dbw_changed", snap)
            self._last_sup_state = new_state

        return {"sim": sim_st, "snap": snap}

    async def _tick_loop(self) -> None:
        """20 Hz telemetry/sim loop + 10 Hz BEV broadcast."""
        tick = 0
        while True:
            t0 = time.monotonic()
            tick += 1
            now_ns = time.monotonic_ns()
            try:
                bundle = self._step_safety_and_sim()
                sim_st = bundle["sim"]
                snap = bundle["snap"]
                self._seq += 1

                # Refresh sensor live pills (real ROS 2 + direct topic FPS + ProcessManager in ros2 mode)
                ros_live = self.ros_bridge.node_liveness() if self.ros_bridge is not None else {}
                ros_snap = self.ros_bridge.snapshot_state() if self.ros_bridge is not None else {}
                hub_live = ros_snap.get("sensor_hub") if ros_live.get("sensor_hub") else None
                if self.mode == "ros2":
                    ov = self._reconcile_ros2_sensors(ros_live=ros_live, ros_snap=ros_snap)
                else:
                    ov = {}
                    for spec in self.dag.active_specs:
                        sid = str(spec["id"])
                        u = self.dag.units[sid]
                        active = u.driver_running and u.hub_enabled and u.state == "HEALTHY"
                        ov[sid] = {
                            "fps": float(spec["target_fps"]) * (0.98 + 0.02 * ((tick % 5) / 4.0)) if active else 0.0,
                            "drop_pct": 0.0,
                            "skew_ms": 4.0 + (tick % 6) if active else 0.0,
                            "last_stamp_ns": now_ns if active else 0,
                        }
                    self._last_sensor_override = ov

                # Override displayed ego/CAN/recorder/supervisor telemetry when live ROS 2 topics are fresh.
                can_live = bool(ros_live.get("vehicle_can"))
                odom_live = bool(ros_live.get("odom"))
                if self.mode == "ros2":
                    tel_x = float(ros_snap["x"]) if odom_live else 0.0
                    tel_y = float(ros_snap["y"]) if odom_live else 0.0
                    tel_yaw = float(ros_snap["yaw"]) if odom_live else 0.0
                    tel_vx = float(ros_snap["vx"]) if odom_live else (float(ros_snap.get("can_vx", 0.0)) if can_live else 0.0)
                    tel_ax = float(ros_snap["ax"]) if odom_live else 0.0
                    tel_yr = float(ros_snap["yaw_rate"]) if odom_live else 0.0
                    tel_steer = float(ros_snap.get("steer_rad", 0.0)) if can_live else 0.0
                    tel_brake = float(ros_snap.get("brake_pct", 0.0)) if can_live else 0.0
                    tel_throttle = float(ros_snap.get("throttle_pct", 0.0)) if can_live else 0.0
                    can_override_flag = 4 if (can_live and ros_snap.get("can_override")) else 0
                else:
                    tel_x = float(sim_st["x"])
                    tel_y = float(sim_st["y"])
                    tel_yaw = float(sim_st["yaw"])
                    tel_vx = float(sim_st["vx"])
                    tel_ax = float(sim_st["ax"])
                    tel_yr = float(sim_st["yaw_rate"])
                    tel_steer = float(sim_st["steer_rad"])
                    tel_brake = float(sim_st["brake_pct"])
                    tel_throttle = float(sim_st["throttle_pct"])
                    can_override_flag = 0
                sup_live = ros_snap.get("supervisor") if ros_live.get("supervisor") else None
                rec_live = ros_snap.get("recorder") if ros_live.get("recorder") else None
                tel_gear = (
                    _gear_ui_code(int(sup_live["gear_cmd"]))
                    if sup_live
                    else (int(ros_snap.get("can_gear", 0)) if (self.mode == "ros2" and can_live) else _gear_ui_code(int(snap["gear_cmd"])))
                )

                # Broadcast 20 Hz binary telemetry
                if self.telemetry_clients:
                    sess = self.agent.active_session
                    infer_ms = sess.infer_ms if sess else 0.0
                    rtt_ms = sess.lan_rtt_ms if (sess and sess.is_remote) else 0.0
                    sync_ms = 6.5 if sess else 0.0
                    enc_ms = 5.2 if (sess and sess.is_remote) else 0.5
                    dec_ms = 1.8 if (sess and sess.is_remote) else 0.4
                    br_ms = 1.1 if sess else 0.0
                    total_ms = sync_ms + enc_ms + rtt_ms + infer_ms + dec_ms + br_ms
                    budget_ms = sess.age_budget_ms if sess else 500.0
                    lease_ms = self.agent.lease_age_ms()

                    free_gb, _, _, disk_code = self.recorder.disk_stats()
                    sensors_payload = self.dag.list_sensors(ov)
                    frames = [
                        pack_ego_dbw(
                            self._seq, now_ns,
                            x=tel_x, y=tel_y, yaw=tel_yaw,
                            vx=tel_vx, ax=tel_ax, steer_rad=tel_steer,
                            brake_pct=tel_brake, throttle_pct=tel_throttle,
                            dbw_stage=int(sup_live["stage_code"]) if sup_live else int(snap["stage_code"]),
                            supervisor_state=int(sup_live["supervisor_state_code"]) if sup_live else int(snap["supervisor_state_code"]),
                            gear=tel_gear,
                            mrm_profile=int(sup_live["mrm_profile_code"]) if sup_live else int(snap["mrm_profile_code"]),
                            aeb_ttc_s=float(sim_st["aeb_ttc_s"]),
                            radar_ttc_s=float(sup_live["radar_ttc_s"]) if sup_live else float(sim_st["radar_ttc_s"]),
                            override_flags=self._override_flags | can_override_flag | (4 if (sup_live["override_latched"] if sup_live else snap["override_latched"]) else 0),
                            capture_age_ms=float(snap["last_traj_age_ms"]) if snap["last_traj_age_ms"] < 5000 else 0.0,
                            yaw_rate=tel_yr,
                        ),
                        pack_sensor_sync(
                            self._seq, now_ns,
                            int(hub_live["stream_enabled_mask"]) if hub_live else int(sensors_payload["stream_enabled_mask"]),
                            int(hub_live["modality_valid_mask"]) if hub_live else int(sensors_payload["modality_valid_mask"]),
                            sensors_payload["sensors"],  # type: ignore[arg-type]
                        ),
                        pack_trajectory(
                            self._seq, now_ns, sim_st["traj_odom"],  # type: ignore[arg-type]
                            valid=bool(snap["traj_valid"]),
                            shadow_diverged=bool(sim_st["shadow_diverged"]),
                            ade_m=float(sim_st["ade_m"]),
                            fde_1s_m=float(sim_st["fde_1s_m"]),
                            fde_2s_m=float(sim_st["fde_2s_m"]),
                            fde_3s_m=float(sim_st["fde_3s_m"]),
                            lat_err_1s_m=float(sim_st["lat_err_1s_m"]),
                            lon_err_1s_m=float(sim_st["lon_err_1s_m"]),
                        ),
                        pack_latency(
                            self._seq, now_ns,
                            sync_ms=sync_ms, encode_ms=enc_ms, lan_rtt_ms=rtt_ms,
                            infer_ms=infer_ms, decode_ms=dec_ms, bridge_ms=br_ms,
                            total_ms=total_ms, budget_ms=budget_ms, agent_lease_ms=lease_ms,
                        ),
                        pack_recorder_device(
                            self._seq, now_ns,
                            write_mbps=float(rec_live["write_rate_mb_s"]) if rec_live else self.recorder.write_mbps(),
                            free_gb=float(rec_live["disk_free_gb"]) if rec_live else free_gb,
                            ring_fill_pct=float(rec_live["ring_fill_pct"]) if rec_live else self.recorder.ring_fill_pct(),
                            gpu_vram_pct=32.0 if sess else 4.0,
                            rec_mode=REC_MODE_CODE.get(str(rec_live["mode"]) if rec_live else self.recorder.mode, 0),
                            recording=bool(rec_live["recording"]) if rec_live else self.recorder.recording,
                            disk_level={"OK": 0, "WARN_LOW": 1, "DOWNGRADE_ONLY": 2, "HARD_STOP": 3}.get(str(rec_live["disk_health"]), disk_code) if rec_live else disk_code,
                            link_state=1 if (sess and sess.is_remote and not sess.lease_lost) else (2 if sess and sess.lease_lost else 0),
                            link_mbps=2500 if (sess and sess.is_remote) else 0,
                            ptp_offset_us=14,
                        ),
                    ]
                    dead = []
                    for ws in list(self.telemetry_clients):
                        try:
                            for blob in frames:
                                await ws.send_bytes(blob)
                        except Exception:
                            dead.append(ws)
                    for ws in dead:
                        self.telemetry_clients.discard(ws)

                # Broadcast 10 Hz BEV pointcloud/radar/trail on separate WS
                if self.bev_clients and (tick % 2 == 0):
                    if self.mode == "ros2":
                        bev_lidar = ros_snap.get("lidar_pts") or []
                        bev_radar = ros_snap.get("radar_targets") or []
                        bev_trail = ros_snap.get("trail_xy") or []
                    else:
                        bev_lidar = self.sim.generate_lidar_ego()
                        bev_radar = sim_st["radar_targets"]
                        bev_trail = sim_st["trail_xy"]
                    bev_frames = [
                        pack_bev_lidar(self._seq, now_ns, bev_lidar),  # type: ignore[arg-type]
                        pack_bev_radar(self._seq, now_ns, bev_radar),  # type: ignore[arg-type]
                        pack_bev_trail(self._seq, now_ns, bev_trail),  # type: ignore[arg-type]
                    ]
                    dead = []
                    for ws in list(self.bev_clients):
                        try:
                            for blob in bev_frames:
                                await ws.send_bytes(blob)
                        except Exception:
                            dead.append(ws)
                    for ws in dead:
                        self.bev_clients.discard(ws)
            except Exception as exc:
                self.dag.append_log("e2e_runtime_bridge", f"Loop warning: {exc}")

            elapsed = time.monotonic() - t0
            await asyncio.sleep(max(0.005, 0.05 - elapsed))


def create_app(
    *,
    agent_url: str = "http://127.0.0.1:8420",
    bag_dir: str = "/tmp/e2e_bags",
    safety_lib_path: str = DEFAULT_LIB_PATH,
    enable_bg_loop: bool = True,
    mode: str = "hil",
    lidar_topic: str = "/sensing/lidar/top/pointcloud_before_sync",
    camera_compressed: bool = False,
    sensor_config: Optional[str] = None,
) -> FastAPI:
    rt = OrchestratorRuntime(
        agent_url=agent_url,
        bag_dir=bag_dir,
        safety_lib_path=safety_lib_path,
        mode=mode,
        lidar_topic=lidar_topic,
        camera_compressed=camera_compressed,
        sensor_config=sensor_config,
    )

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        if enable_bg_loop:
            await rt.start()
        try:
            yield
        finally:
            if enable_bg_loop:
                await rt.stop()
            else:
                rt.proc_mgr.shutdown()
                rt.agent.stop_session(force=True)
                rt.safety.close()

    app = FastAPI(title="e2e-orchestrator", version="0.1.0", lifespan=lifespan)
    app.state.runtime = rt

    # ---- Sensors & DAG (Req 1) ----
    def _sensors_response() -> Dict[str, Any]:
        payload = rt.dag.list_sensors(rt._last_sensor_override)
        payload["profile_name"] = rt.sensor_cfg.profile_name
        payload["config_path"] = rt.sensor_cfg.config_path
        payload["viewport"] = dict(rt.sensor_cfg.viewport)
        payload["mode"] = rt.mode
        return payload

    @app.get("/api/v1/sensors")
    async def get_sensors():
        return _sensors_response()

    @app.get("/api/v1/sensors/config")
    async def get_sensor_config():
        return rt.sensor_cfg.to_dict()

    @app.put("/api/v1/sensors/config")
    async def put_sensor_config(req: SensorConfigPatchReq):
        if _is_active_driving_locked():
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": "Exit AUTO/ENGAGED before changing sensor profile."},
            )
        patch: Dict[str, Any] = {}
        if req.profile_name is not None:
            patch["profile_name"] = req.profile_name
        if req.viewport is not None:
            patch["viewport"] = req.viewport
        if req.sensors is not None:
            patch["sensors"] = req.sensors
        rt.sensor_cfg.apply_patch(patch)
        saved_path = None
        if req.save and rt.sensor_cfg.config_path:
            saved_path = save_sensor_config(rt.sensor_cfg, rt.sensor_cfg.config_path)
        await asyncio.to_thread(rt._apply_sensor_config_live, restart_bridge=True)
        return {
            "saved_path": saved_path,
            "config": rt.sensor_cfg.to_dict(),
            "sensors": _sensors_response(),
        }

    @app.post("/api/v1/sensors/config/reload")
    async def post_sensor_config_reload():
        if _is_active_driving_locked():
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": "Exit AUTO/ENGAGED before reloading sensor profile."},
            )
        if not rt.sensor_cfg.config_path:
            raise HTTPException(status_code=400, detail="No sensor config file path is configured.")
        try:
            rt.sensor_cfg = load_sensor_config(rt.sensor_cfg.config_path)
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"Failed to reload config: {exc}")
        await asyncio.to_thread(rt._apply_sensor_config_live, restart_bridge=True)
        return {
            "reloaded": rt.sensor_cfg.config_path,
            "config": rt.sensor_cfg.to_dict(),
            "sensors": _sensors_response(),
        }

    @app.patch("/api/v1/sensors/{sensor_id}")
    async def patch_sensor(sensor_id: str, req: SensorPatchReq):
        try:
            res = rt.dag.patch_sensor(
                sensor_id,
                hub_enabled=req.hub_enabled,
                driver_running=req.driver_running,
                force=req.force,
            )
            if rt.mode == "ros2":
                want_running = (
                    bool(req.driver_running)
                    if req.driver_running is not None
                    else (bool(req.hub_enabled) if req.hub_enabled is not None else True)
                )
                proc_id = await asyncio.to_thread(rt._sync_sensor_process, sensor_id, want_running)
                rt._reconcile_ros2_sensors()
                spec = rt.sensor_cfg.sensor_by_id(sensor_id)
                if spec is not None:
                    res = rt.dag.sensor_dict(spec, rt._last_sensor_override)
                if proc_id:
                    res["process_id"] = proc_id
            if rt.ros_bridge is not None:
                rt.ros_bridge.publish_stream_mask(rt.dag.stream_enabled_mask())
            return res
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown sensor '{sensor_id}'")
        except ConflictError as exc:
            return JSONResponse(status_code=409, content={"error": exc.code, "message": exc.message, "blockers": exc.blockers})

    @app.post("/api/v1/sensors/preset/{preset_id}")
    async def post_preset(preset_id: str, req: Optional[ForceReq] = None):
        force = req.force if req else False
        try:
            sensors = rt.dag.apply_preset(preset_id, force=force)
            if rt.mode == "ros2":
                # Reconcile every managed process referenced by enabled sensors.
                proc_to_sids = rt.sensor_cfg.process_to_sensors()
                for proc_id, sids in proc_to_sids.items():
                    want = any(
                        rt.dag.units[sid].driver_running and rt.dag.units[sid].hub_enabled
                        for sid in sids
                        if sid in rt.dag.units
                    )
                    if want:
                        await asyncio.to_thread(rt.proc_mgr.start_process, proc_id)
                    else:
                        await asyncio.to_thread(rt.proc_mgr.stop_process, proc_id)
                rt._reconcile_ros2_sensors()
                sensors = rt.dag.list_sensors(rt._last_sensor_override)["sensors"]
            if rt.ros_bridge is not None:
                rt.ros_bridge.publish_stream_mask(rt.dag.stream_enabled_mask())
            return {"active_preset": preset_id, "sensors": sensors}
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown preset '{preset_id}'")
        except ConflictError as exc:
            return JSONResponse(status_code=409, content={"error": exc.code, "message": exc.message, "blockers": exc.blockers})

    @app.post("/api/v1/units/{unit_id}/restart")
    async def post_restart_unit(unit_id: str, force: bool = Query(default=False)):
        try:
            res = rt.dag.restart_unit(unit_id, force=force)
            if rt.mode == "ros2":
                proc_id = rt.sensor_cfg.sensor_to_process().get(unit_id)
                if not proc_id and unit_id in rt.proc_mgr.processes:
                    proc_id = unit_id
                if proc_id:
                    await asyncio.to_thread(rt.proc_mgr.restart_process, proc_id)
                    rt._reconcile_ros2_sensors()
                    res["process_id"] = proc_id
            return res
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown unit '{unit_id}'")
        except ConflictError as exc:
            return JSONResponse(status_code=409, content={"error": exc.code, "message": exc.message, "blockers": exc.blockers})

    @app.get("/api/v1/dag")
    async def get_dag():
        snap = rt.dag.dag_snapshot()
        snap["runtime_mode"] = rt.mode
        snap["ros_nodes"] = rt.ros_bridge.node_liveness() if rt.ros_bridge is not None else {}
        return snap

    # ---- DBW & Interlocks (Req 2) ----
    @app.get("/api/v1/dbw/status")
    async def get_dbw_status():
        rt._step_safety_and_sim()
        st = rt.safety.snapshot()
        st["override_flags"] = rt._override_flags
        return st

    @app.post("/api/v1/dbw/stage")
    async def post_dbw_stage(req: DbwStageReq):
        target = req.target.upper()
        if target not in ("DISCONNECTED", "STANDBY", "ENGAGED"):
            raise HTTPException(status_code=400, detail=f"Invalid DBW stage '{target}'")
        rt._step_safety_and_sim()
        now_ns = time.monotonic_ns()
        confirm = bool(req.confirm_token)
        if target == "ENGAGED" and not confirm:
            return JSONResponse(
                status_code=409,
                content={"error": "CONFIRM_REQUIRED", "message": "Slide/hold confirmation required for ENGAGED"},
            )
        if not rt.safety.request_dbw_stage(now_ns, target, confirm=confirm):
            st = rt.safety.snapshot()
            failed = [c for c in st["prearm"] if not c["ok"]]
            return JSONResponse(
                status_code=409,
                content={"error": "PREARM_FAILED", "message": "Pre-arm checklist incomplete", "failed_checks": failed},
            )
        # Update dbw_bridge unit state cleanly
        if target == "DISCONNECTED":
            rt.dag.set_unit_state("dbw_bridge", "STOPPED", "DBW_DISCONNECTED: CAN TX stopped, relay muted", running=False)
        elif target == "STANDBY":
            rt.dag.set_unit_state("dbw_bridge", "HEALTHY", "DBW_STANDBY: read-only status active, relay muted", running=True)
        else:
            rt.dag.set_unit_state("dbw_bridge", "HEALTHY", "DBW_ENGAGED: relay armed (transition_filter 1.2s)", running=True)

        if rt.ros_bridge is not None:
            rt.ros_bridge.send_supervisor_command({"cmd": "dbw_stage", "target": target, "confirm": confirm})
        st = rt.safety.snapshot()
        st["override_flags"] = rt._override_flags
        rt.emit_event("dbw_changed", st)
        return st

    @app.post("/api/v1/dbw/mode")
    async def post_dbw_mode(req: DbwModeReq):
        mode = req.mode.upper()
        if mode not in ("MANUAL", "SHADOW", "AUTO"):
            raise HTTPException(status_code=400, detail=f"Invalid mode '{mode}'")
        rt._step_safety_and_sim()
        if not rt.safety.request_mode(time.monotonic_ns(), mode):
            st = rt.safety.snapshot()
            return JSONResponse(
                status_code=409,
                content={"error": "MODE_REJECTED", "message": f"Cannot enter {mode} from {st['stage']}/{st['supervisor_state']}", "failed_checks": [c for c in st["prearm"] if not c["ok"]]},
            )
        rt.dag.set_auto_mode(mode == "AUTO")
        if rt.ros_bridge is not None:
            rt.ros_bridge.send_supervisor_command({"cmd": "mode", "mode": mode})
        st = rt.safety.snapshot()
        st["override_flags"] = rt._override_flags
        rt.emit_event("dbw_changed", st)
        return st

    @app.post("/api/v1/dbw/estop")
    async def post_dbw_estop(req: Optional[EstopReq] = None):
        source = req.source if req else "ui"
        profile = req.profile if req else "EMERGENCY"
        now_ns = time.monotonic_ns()
        rt.safety.trigger_estop(now_ns, profile=profile, reason=f"estop:{source}")
        if rt.ros_bridge is not None:
            rt.ros_bridge.send_supervisor_command({"cmd": "estop", "profile": profile, "reason": f"estop:{source}"})
        st = rt.safety.snapshot()
        rt.dag.append_log("dbw_bridge", f"E-STOP triggered by {source} -> {st['supervisor_state']} ({profile})")
        rt.emit_event("mrm_triggered", {"reason": f"estop:{source}", "profile": profile})
        return {"supervisor_state": st["supervisor_state"], "mrm_profile": st["mrm_profile"], "trigger_ns": now_ns}

    @app.post("/api/v1/dbw/mrm/reset")
    async def post_mrm_reset():
        rt._step_safety_and_sim()
        if not rt.safety.reset_mrm(time.monotonic_ns()):
            return JSONResponse(
                status_code=409,
                content={"error": "RESET_BLOCKED", "message": "Vehicle must be stopped (<0.05 m/s) with faults cleared"},
            )
        rt._agent_lease_lost_latched = False
        if rt.ros_bridge is not None:
            rt.ros_bridge.send_supervisor_command({"cmd": "reset_mrm"})
        st = rt.safety.snapshot()
        st["override_flags"] = rt._override_flags
        rt.emit_event("dbw_changed", st)
        return st

    # ---- Recorder & Shadow Studio (Req 3) ----
    _DISK_LEVEL_MAP = {
        "OK": "OK",
        "WARN_LOW": "WARN",
        "DOWNGRADE_ONLY": "DOWNGRADE",
        "HARD_STOP": "HARD_STOP",
    }

    def _categorize_topic(topic: str) -> str:
        t = topic.lower()
        if "camera" in t or "image" in t or "nvjpeg" in t:
            return "Camera"
        if "velodyne" in t or "lidar" in t or "pointcloud" in t or t == "/scan":
            return "LiDAR"
        if "radar" in t or "esr" in t:
            return "Radar"
        if "imu" in t or "novatel" in t or "gnss" in t or t.endswith("/fix"):
            return "IMU / GNSS"
        if "pacmod" in t or "vehicle/status" in t or "can_bus" in t:
            return "Vehicle CAN (PACMod3)"
        if "localization" in t or t in ("/tf", "/tf_static") or "odom" in t:
            return "Localization / TF"
        if t.startswith("/e2e") or t == "/diagnostics" or t.startswith("/control"):
            return "E2E / Diagnostics"
        return "Other Live Topics"

    def _profile_preset_topics() -> Dict[str, List[str]]:
        minimal = [
            "/localization/kinematic_state",
            "/localization/acceleration",
            "/pacmod/steering_rpt",
            "/pacmod/brake_rpt",
            "/pacmod/accel_rpt",
            "/pacmod/shift_rpt",
            "/pacmod/turn_rpt",
            "/pacmod/vehicle_speed_rpt",
            "/pacmod/wheel_speed_rpt",
            "/pacmod/global_rpt",
            "/radar_1/radar_tracks",
            "/radar_1/objects",
            "/tf",
            "/tf_static",
            "/e2e/bookmarks",
            "/e2e/shadow/metrics",
            "/e2e/sensor_hub/status",
            "/e2e/safety_supervisor/status",
            "/diagnostics",
        ]
        training = list(dict.fromkeys(minimal + [
            "/camera0/image_raw/compressed",
            "/camera0/camera_info",
            "/camera1/image_raw/compressed",
            "/camera1/camera_info",
            "/velodyne_points",
            "/novatel/oem7/imu/data",
            "/novatel/oem7/imu/data_raw",
            "/novatel/oem7/fix",
            "/novatel/oem7/inspva",
            "/radar_1/esr_track",
            "/radar_1/esr_status_1",
            "/pacmod/steering_aux_rpt",
            "/pacmod/brake_aux_rpt",
            "/pacmod/accel_aux_rpt",
            "/pacmod/shift_aux_rpt",
        ]))
        debug_raw = list(dict.fromkeys(training + [
            "/camera0/image_raw",
            "/camera1/image_raw",
            "/pacmod/from_can_bus",
            "/radar_1/from_can_bus",
        ]))
        return {
            "minimal_shadow": minimal,
            "training_full": training,
            "debug_raw": debug_raw,
        }

    def _normalize_ros2_recorder_status(rec_live: Dict[str, Any]) -> Dict[str, Any]:
        write_mb = float(rec_live.get("write_rate_mb_s", 0.0))
        free_gb = float(rec_live.get("disk_free_gb", 0.0))
        disk_health = str(rec_live.get("disk_health", "OK"))
        est_min = min(9999.0, (free_gb * 1024.0 / max(0.5, write_mb)) / 60.0) if free_gb > 0 else 0.0
        raw_clips = list(rec_live.get("clips", []))
        recent_clips = [
            {
                "seq": c.get("seq", 0),
                "reason": c.get("reason", "clip"),
                "path": c.get("path", ""),
                "sidecar_path": c.get("sidecar_path", ""),
                "tags": list(c.get("tags", [])),
                "message_count": c.get("message_count", 0),
                "size_bytes": int(c.get("byte_size", c.get("size_bytes", 0))),
            }
            for c in reversed(raw_clips)
        ]
        custom_topics = list(rec_live.get("custom_topics", []) or rt.recorder_custom_topics)
        prof = "custom" if custom_topics else str(rec_live.get("profile", rt.recorder_profile))
        return {
            **rec_live,
            "backend": "ros2",
            "recorder_online": True,
            "profile": prof,
            "write_mbps": write_mb,
            "free_gb": free_gb,
            "est_minutes_left": round(est_min, 1),
            "disk_level": _DISK_LEVEL_MAP.get(disk_health, "OK"),
            "ring_window_s": 30.0,
            "recent_clips": recent_clips,
            "custom_topics": custom_topics,
            "ade_sparkline": [],
        }

    def _standby_ros2_recorder_status() -> Dict[str, Any]:
        free_gb, _, _, disk_code = rt.recorder.disk_stats()
        disk_labels = {0: "OK", 1: "WARN", 2: "DOWNGRADE", 3: "HARD_STOP"}
        prof = "custom" if rt.recorder_custom_topics else rt.recorder_profile
        return {
            "backend": "ros2",
            "recorder_online": False,
            "mode": "IDLE",
            "profile": prof,
            "recording": False,
            "disk_health": disk_labels.get(disk_code, "OK"),
            "disk_level": disk_labels.get(disk_code, "OK"),
            "disk_free_gb": round(free_gb, 2),
            "free_gb": round(free_gb, 2),
            "write_rate_mb_s": 0.0,
            "write_mbps": 0.0,
            "est_minutes_left": 9999.0 if free_gb > 0 else 0.0,
            "ring_duration_s": 0.0,
            "ring_window_s": 30.0,
            "ring_fill_pct": 0.0,
            "ring_bytes": 0,
            "pending_clips": 0,
            "total_messages_written": 0,
            "total_bytes_written": 0,
            "active_continuous_path": "",
            "last_continuous_path": "",
            "subscribed_topics": [],
            "custom_topics": list(rt.recorder_custom_topics),
            "clips": [],
            "recent_clips": [],
            "ade_sparkline": [],
        }

    def _build_recorder_topic_catalog() -> Dict[str, Any]:
        presets = _profile_preset_topics()
        live_map: Dict[str, str] = {}
        if rt.ros_bridge is not None:
            for row in rt.ros_bridge.list_ros_topics():
                tname = row.get("topic", "")
                if tname and tname not in ("/parameter_events", "/rosout") and not tname.endswith("/transition_event"):
                    live_map[tname] = row.get("msg_type", "")

        subscribed: Set[str] = set()
        if rt.ros_bridge is not None and rt.ros_bridge.node_liveness().get("recorder"):
            rec_live = rt.ros_bridge.snapshot_state().get("recorder") or {}
            subscribed = set(rec_live.get("subscribed_topics", []))

        selected = set(rt.recorder_custom_topics)
        ordered_topics: List[str] = []
        seen: Set[str] = set()

        def _add(t: str) -> None:
            tt = (t or "").strip()
            if tt and tt not in seen:
                seen.add(tt)
                ordered_topics.append(tt)

        for t in presets["debug_raw"]:
            _add(t)
        for s in rt.sensor_cfg.enabled_specs():
            if s.get("topic"):
                _add(str(s["topic"]))
            if s.get("info_topic"):
                _add(str(s["info_topic"]))
        for t in sorted(live_map.keys()):
            _add(t)
        for t in sorted(subscribed):
            _add(t)
        for t in sorted(selected):
            _add(t)

        cat_order = [
            "Camera",
            "LiDAR",
            "Radar",
            "IMU / GNSS",
            "Vehicle CAN (PACMod3)",
            "Localization / TF",
            "E2E / Diagnostics",
            "Other Live Topics",
        ]
        items: List[Dict[str, Any]] = []
        for t in ordered_topics:
            items.append({
                "topic": t,
                "category": _categorize_topic(t),
                "msg_type": live_map.get(t, ""),
                "live": t in live_map,
                "subscribed": t in subscribed,
                "selected": t in selected,
            })
        items.sort(key=lambda r: (cat_order.index(r["category"]) if r["category"] in cat_order else 99, not r["live"], r["topic"]))
        return {
            "mode": rt.mode,
            "recorder_online": bool(rt.ros_bridge is not None and rt.ros_bridge.node_liveness().get("recorder")),
            "custom_topics": list(rt.recorder_custom_topics),
            "subscribed_topics": sorted(subscribed),
            "live_count": len(live_map),
            "presets": presets,
            "categories": cat_order,
            "topics": items,
        }

    @app.get("/api/v1/recorder/status")
    async def get_recorder_status():
        if rt.mode == "ros2":
            if rt.ros_bridge is not None and rt.ros_bridge.node_liveness().get("recorder"):
                rec_live = rt.ros_bridge.snapshot_state().get("recorder")
                if rec_live:
                    return _normalize_ros2_recorder_status(rec_live)
            return _standby_ros2_recorder_status()
        s = rt._last_sim_snapshot
        st = rt.recorder.status_dict(
            ade_m=float(s.get("ade_m", 0.0)),
            fde_1s=float(s.get("fde_1s_m", 0.0)),
            fde_2s=float(s.get("fde_2s_m", 0.0)),
            fde_3s=float(s.get("fde_3s_m", 0.0)),
        )
        st["backend"] = "hil"
        st["recorder_online"] = True
        st["subscribed_topics"] = []
        st["custom_topics"] = list(rt.recorder_custom_topics)
        return st

    @app.get("/api/v1/recorder/topics")
    async def get_recorder_topics():
        return _build_recorder_topic_catalog()

    @app.put("/api/v1/recorder/topics")
    async def put_recorder_topics(req: RecorderTopicsReq):
        cleaned: List[str] = []
        seen: Set[str] = set()
        for t in req.topics:
            tt = t.strip()
            if tt and tt not in seen:
                seen.add(tt)
                cleaned.append(tt)
        rt.recorder_custom_topics = cleaned
        if cleaned:
            rt.recorder_profile = "custom"
        if rt.mode == "ros2" and rt.ros_bridge is not None and rt.ros_bridge.node_liveness().get("recorder"):
            rt.ros_bridge.send_recorder_command({"cmd": "set_topics", "topics": cleaned})
        return _build_recorder_topic_catalog()

    @app.post("/api/v1/recorder/start")
    async def post_recorder_start(req: RecorderStartReq):
        profile = (req.profile or "training_full").strip()
        if req.topics is not None:
            rt.recorder_custom_topics = list(dict.fromkeys(t.strip() for t in req.topics if t.strip()))
        topics_to_send = (
            list(rt.recorder_custom_topics) if profile == "custom" else []
        )
        if profile == "custom" and not topics_to_send:
            raise HTTPException(
                status_code=400,
                detail="Select at least one topic before recording in custom mode.",
            )
        rt.recorder_profile = profile

        if rt.mode == "ros2":
            if rt.ros_bridge is None:
                return JSONResponse(
                    status_code=503,
                    content={"error": "RECORDER_OFFLINE", "message": "ROS 2 bridge is not active."},
                )
            # Auto-start e2e_recorder if offline rather than silently recording fake HIL data.
            bridge = rt.ros_bridge
            if not bridge.node_liveness().get("recorder"):
                init_profile = "training_full" if profile == "custom" else profile
                st_proc = await asyncio.to_thread(
                    rt.proc_mgr.start_process,
                    "e2e_recorder",
                    {
                        "bag_dir": rt.proc_mgr.bag_dir,
                        "mode": "IDLE",
                        "profile": init_profile,
                    },
                )
                if st_proc.get("state") == "FAILED":
                    return JSONResponse(
                        status_code=503,
                        content={
                            "error": "RECORDER_OFFLINE",
                            "message": "e2e_recorder process failed to start; check proc:e2e_recorder log.",
                        },
                    )
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    bridge = rt.ros_bridge
                    if bridge is None or bridge.node_liveness().get("recorder"):
                        break
                    await asyncio.sleep(0.2)
            bridge = rt.ros_bridge
            if bridge is None or not bridge.node_liveness().get("recorder"):
                return JSONResponse(
                    status_code=503,
                    content={
                        "error": "RECORDER_OFFLINE",
                        "message": "e2e_recorder ROS 2 node did not come online; check proc:e2e_recorder log.",
                    },
                )
            bridge.send_recorder_command({
                "cmd": "start",
                "mode": req.mode,
                "profile": profile,
                "tags": req.tags,
                "topics": topics_to_send,
            })
            await asyncio.sleep(0.35)
            rec_live = bridge.snapshot_state().get("recorder")
            if rec_live:
                return _normalize_ros2_recorder_status(rec_live)
            return {"sent": True, "backend": "ros2", "mode": req.mode, "profile": profile, "recording": True}

        hil_profile = "training_full" if profile == "custom" else profile
        try:
            res = rt.recorder.start(req.mode, hil_profile, req.tags)
            res["backend"] = "hil"
            return res
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/recorder/stop")
    async def post_recorder_stop():
        if rt.mode == "ros2":
            if rt.ros_bridge is None or not rt.ros_bridge.node_liveness().get("recorder"):
                return JSONResponse(
                    status_code=503,
                    content={"error": "RECORDER_OFFLINE", "message": "e2e_recorder ROS 2 node is not running."},
                )
            prev_live = rt.ros_bridge.snapshot_state().get("recorder") or {}
            saved_path = str(prev_live.get("active_continuous_path") or prev_live.get("last_continuous_path") or "")
            rt.ros_bridge.send_recorder_command({"cmd": "stop"})
            await asyncio.sleep(0.25)
            return {"sent": True, "backend": "ros2", "recording": False, "path": saved_path}
        return rt.recorder.stop()

    @app.post("/api/v1/recorder/bookmark")
    async def post_recorder_bookmark(req: BookmarkReq):
        if rt.mode == "ros2":
            if rt.ros_bridge is None or not rt.ros_bridge.node_liveness().get("recorder"):
                return JSONResponse(
                    status_code=503,
                    content={"error": "RECORDER_OFFLINE", "message": "e2e_recorder ROS 2 node is not running."},
                )
            rt.ros_bridge.send_recorder_command({
                "cmd": "bookmark",
                "label": req.label,
                "tags": req.tags,
            })
            return {"sent": True, "backend": "ros2", "label": req.label, "tags": req.tags}
        s = rt._last_sim_snapshot
        return rt.recorder.bookmark(
            label=req.label,
            tags=req.tags,
            flush_clip=req.flush_clip,
            ade_m=float(s.get("ade_m", 0.0)),
            fde_3s_m=float(s.get("fde_3s_m", 0.0)),
        )

    @app.patch("/api/v1/recorder/triggers")
    async def patch_recorder_triggers(req: TriggerPatchReq):
        payload = req.model_dump()
        if rt.ros_bridge is not None and rt.ros_bridge.node_liveness().get("recorder"):
            rt.ros_bridge.send_recorder_command({"cmd": "triggers", **payload})
            return {"sent": True, "backend": "ros2", "triggers": payload}
        return rt.recorder.update_triggers(payload)

    @app.get("/api/v1/recorder/clips")
    async def get_recorder_clips(offset: int = 0, limit: int = 50):
        if rt.ros_bridge is not None and rt.ros_bridge.node_liveness().get("recorder"):
            rec_live = rt.ros_bridge.snapshot_state().get("recorder")
            if rec_live:
                clips = list(rec_live.get("clips", []))
                return {"clips": clips[offset:offset + limit], "total": len(clips)}
        return rt.recorder.list_clips(offset=offset, limit=limit)

    # ---- Devices & Model Sessions (Req 4) ----
    @app.get("/api/v1/devices")
    async def get_devices():
        return {"devices": rt.agent.discover_devices(), "active_session": rt.agent.session_dict()}

    @app.post("/api/v1/devices/static")
    async def post_static_device(req: StaticDeviceReq):
        return rt.agent.add_static_device(req.host, req.port)

    @app.post("/api/v1/sessions/preflight")
    async def post_preflight(req: SessionReq):
        return await asyncio.to_thread(
            rt.agent.preflight,
            req.device_id,
            req.model_id,
            req.checkpoint,
            req.transport_profile,
            rt.dag.modality_valid_mask(),
        )

    @app.post("/api/v1/sessions")
    async def post_session(req: SessionReq):
        rt._agent_lease_lost_latched = False
        rt.dag.set_unit_state("model_session", "STARTING", f"Spinning up {req.model_id} on {req.device_id}", running=True)
        try:
            sess = await asyncio.to_thread(
                rt.agent.spin_up,
                req.device_id,
                req.model_id,
                req.checkpoint,
                req.transport_profile,
            )
        except Exception as exc:
            rt.dag.set_unit_state("model_session", "FAILED", f"Spin-up error: {exc}", running=False)
            raise HTTPException(status_code=502, detail=str(exc))

        # Apply manifest modality requirements onto DAG supervisor
        dev = next((d for d in rt.agent.discover_devices() if d["id"] == req.device_id), None)
        if dev:
            m = next((x for x in dev.get("models", []) if x.get("model_id") == req.model_id), None)
            if m:
                rt.dag.set_model_requirements(int(m.get("required_mask", 0x3F)), int(m.get("optional_mask", 0)))

        rt.dag.set_unit_state("model_session", "HEALTHY", f"Session {sess.session_id} HEALTHY (p50={sess.warmup_p50_ms:.1f}ms)", running=True)
        rt.emit_event("session_changed", rt.agent.session_dict(sess) or {})
        return rt.agent.session_dict(sess)

    @app.get("/api/v1/sessions/{session_id}")
    async def get_session(session_id: str):
        d = rt.agent.session_dict()
        if d is None or d["session_id"] != session_id:
            raise HTTPException(status_code=404, detail=f"Session '{session_id}' not active")
        return d

    @app.delete("/api/v1/sessions/{session_id}")
    async def delete_session(session_id: str, force: bool = Query(default=False)):
        snap = rt.safety.snapshot()
        if snap["supervisor_state"] == "AUTO" and not force:
            return JSONResponse(status_code=409, content={"error": "AUTO_MODE_LOCKED", "message": "Drop out of AUTO before stopping model session"})
        if snap["supervisor_state"] == "AUTO" and force:
            rt.safety.trigger_estop(time.monotonic_ns(), "MODERATE", "session_force_stopped")
        res = await asyncio.to_thread(rt.agent.stop_session, force)
        rt.dag.set_unit_state("model_session", "STOPPED", f"Stopped {session_id}", running=False)
        rt.emit_event("session_changed", {"stopped": True, "session_id": session_id})
        return res

    # ---- System Control Center (Mode Switch, Rebuild, Process Launcher, VimbaX Tuning) ----
    def _is_active_driving_locked() -> bool:
        st = rt.safety.snapshot()
        return st["stage"] == "ENGAGED" or st["supervisor_state"] == "AUTO"

    @app.get("/api/v1/system/status")
    async def get_system_status():
        snap = rt.proc_mgr.status_snapshot()
        snap["mode"] = rt.mode
        snap["ros_nodes"] = rt.ros_bridge.node_liveness() if rt.ros_bridge is not None else {}
        return snap

    @app.post("/api/v1/system/mode")
    async def post_system_mode(req: SystemModeReq):
        if _is_active_driving_locked():
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": "Exit AUTO/ENGAGED before switching runtime mode."},
            )
        try:
            new_mode = await asyncio.to_thread(rt.set_mode, req.mode)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))
        except Exception as exc:
            raise HTTPException(status_code=500, detail=f"Failed to switch mode: {exc}")
        return {"mode": new_mode, "ros_nodes": rt.ros_bridge.node_liveness() if rt.ros_bridge is not None else {}}

    @app.post("/api/v1/system/detach")
    async def post_system_detach(req: SystemDetachReq):
        rt.proc_mgr.detach_on_exit = bool(req.detach_on_exit)
        return {"detach_on_exit": rt.proc_mgr.detach_on_exit}

    @app.post("/api/v1/system/build")
    async def post_system_build(req: Optional[SystemBuildReq] = None):
        if _is_active_driving_locked():
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": "Exit AUTO/ENGAGED before rebuilding packages."},
            )
        pkgs = req.packages if (req and req.packages) else list(BUILDABLE_PACKAGES)
        try:
            return rt.proc_mgr.start_build(pkgs)
        except RuntimeError as exc:
            return JSONResponse(status_code=409, content={"error": str(exc), "message": "Build already in progress."})
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/system/processes/{proc_id}/start")
    async def post_proc_start(proc_id: str, req: Optional[ProcessActionReq] = None):
        try:
            params = req.params if req else None
            return await asyncio.to_thread(rt.proc_mgr.start_process, proc_id, params)
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown process '{proc_id}'")

    @app.post("/api/v1/system/processes/{proc_id}/stop")
    async def post_proc_stop(proc_id: str):
        if _is_active_driving_locked() and proc_id in ("e2e_safety_supervisor", "pacmod3_dbw"):
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": f"Cannot stop '{proc_id}' while in AUTO/ENGAGED."},
            )
        try:
            return await asyncio.to_thread(rt.proc_mgr.stop_process, proc_id)
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown process '{proc_id}'")

    @app.post("/api/v1/system/processes/{proc_id}/restart")
    async def post_proc_restart(proc_id: str, req: Optional[ProcessActionReq] = None):
        if _is_active_driving_locked() and proc_id in ("e2e_safety_supervisor", "pacmod3_dbw"):
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": f"Cannot restart '{proc_id}' while in AUTO/ENGAGED."},
            )
        try:
            params = req.params if req else None
            return await asyncio.to_thread(rt.proc_mgr.restart_process, proc_id, params)
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown process '{proc_id}'")

    @app.post("/api/v1/system/presets/{preset_id}")
    async def post_system_preset(preset_id: str):
        if _is_active_driving_locked() and preset_id == "stop_all":
            return JSONResponse(
                status_code=409,
                content={"error": "SAFETY_LOCKED", "message": "Exit AUTO/ENGAGED before stopping all nodes."},
            )
        if preset_id != "stop_all" and rt.mode != "ros2":
            try:
                await asyncio.to_thread(rt.set_mode, "ros2")
            except Exception as exc:
                rt.dag.append_log("e2e_sensor_hub", f"Auto-switch to ROS 2 warning: {exc}")
        try:
            res = await asyncio.to_thread(rt.proc_mgr.apply_preset, preset_id)
            res["mode"] = rt.mode
            return res
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown preset '{preset_id}'")

    @app.post("/api/v1/system/vimbax/{cam_ns}/features")
    async def post_vimbax_features(cam_ns: str, req: VimbaxFeaturesReq):
        feats = {k: v for k, v in req.model_dump().items() if v is not None}
        try:
            return await asyncio.to_thread(rt.proc_mgr.apply_vimbax_features, cam_ns, feats)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    # ---- Interactive HIL Fault Injection ----
    @app.post("/api/v1/sim/fault")
    async def post_sim_fault(req: FaultReq):
        try:
            res = rt.sim.inject_fault(req.fault)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

        if req.fault == "unplug_lan_cable":
            rt.agent.set_drop_lease_sim(True)
            rt._agent_lease_lost_latched = True
            rt.dag.append_log("model_session", "FAULT injected: unplug_lan_cable (dropping 100ms E2EL leases)")
        elif req.fault == "clear_faults":
            rt.agent.set_drop_lease_sim(False)
            rt._agent_lease_lost_latched = False
            rt.dag.append_log("dbw_bridge", "HIL faults cleared")
        elif req.fault == "brake_override":
            rt.safety.set_human_override(time.monotonic_ns(), True, 4)
            rt.dag.append_log("dbw_bridge", "FAULT injected: human brake override")
        rt._step_safety_and_sim()
        rt.emit_event("dbw_changed", rt.safety.snapshot())
        return res

    # ---- Hardware-downsampled MJPEG Camera Feeds ----
    @app.get("/api/v1/streams/cam/{cam_id}.mjpg")
    async def stream_cam_mjpg(cam_id: str, request: Request):
        if cam_id not in rt.dag.units:
            raise HTTPException(status_code=404, detail=f"Unknown camera '{cam_id}'")

        async def mjpeg_gen():
            boundary = b"--frame"
            while True:
                if await request.is_disconnected():
                    break
                u = rt.dag.units[cam_id]
                active = u.driver_running and u.hub_enabled and u.state == "HEALTHY"
                snap = rt.safety.snapshot()
                sess = rt.agent.active_session
                fps_est = 1000.0 / max(10.0, sess.infer_ms) if (sess and sess.infer_ms > 0) else 0.0
                if rt.ros_bridge is not None:
                    jpg = rt.ros_bridge.get_camera_jpeg(cam_id)
                else:
                    jpg = rt.sim.render_camera_jpeg(
                        cam_id,
                        supervisor_state=str(snap["supervisor_state"]),
                        active=active,
                        model_fps=fps_est,
                    )
                yield boundary + b"\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n"
                await asyncio.sleep(0.10)

        return StreamingResponse(mjpeg_gen(), media_type="multipart/x-mixed-replace; boundary=frame")

    # ---- WebSockets ----
    @app.websocket("/ws/telemetry")
    async def ws_telemetry(ws: WebSocket):
        await ws.accept()
        rt.telemetry_clients.add(ws)
        try:
            while True:
                await ws.receive_text()
        except WebSocketDisconnect:
            pass
        finally:
            rt.telemetry_clients.discard(ws)

    @app.websocket("/ws/bev")
    async def ws_bev(ws: WebSocket):
        await ws.accept()
        rt.bev_clients.add(ws)
        try:
            while True:
                await ws.receive_text()
        except WebSocketDisconnect:
            pass
        finally:
            rt.bev_clients.discard(ws)

    @app.websocket("/ws/events")
    async def ws_events(ws: WebSocket):
        await ws.accept()
        rt.event_clients.add(ws)
        try:
            while True:
                await ws.receive_text()
        except WebSocketDisconnect:
            pass
        finally:
            rt.event_clients.discard(ws)

    @app.websocket("/ws/logs/{target}")
    async def ws_logs(ws: WebSocket, target: str):
        await ws.accept()
        if target == "build":
            initial = rt.proc_mgr.get_build_logs(tail=500)
            for line in initial:
                await ws.send_text(line)
            sent = len(initial)
            try:
                while True:
                    await asyncio.sleep(0.4)
                    cur = rt.proc_mgr.get_build_logs(tail=2000)
                    if len(cur) > sent:
                        for line in cur[sent:]:
                            await ws.send_text(line)
                        sent = len(cur)
                    elif len(cur) < sent:
                        # Build was cleared & restarted; replay from start.
                        await ws.send_text("--- Build restarted ---")
                        for line in cur:
                            await ws.send_text(line)
                        sent = len(cur)
            except WebSocketDisconnect:
                pass
            return

        proc_id = target.split(":", 1)[1] if target.startswith("proc:") else target
        if target.startswith("proc:") or proc_id in rt.proc_mgr.processes:
            initial = rt.proc_mgr.get_process_logs(proc_id, tail=500)
            for line in initial:
                await ws.send_text(line)
            sent = len(initial)
            try:
                while True:
                    await asyncio.sleep(0.4)
                    cur = rt.proc_mgr.get_process_logs(proc_id, tail=2000)
                    if len(cur) > sent:
                        for line in cur[sent:]:
                            await ws.send_text(line)
                        sent = len(cur)
            except WebSocketDisconnect:
                pass
            return

        if target.startswith("session:"):
            sess_id = target.split(":", 1)[1]
            sess = rt.agent.active_session
            if sess is not None and sess.is_remote and sess.session_id == sess_id and sess.agent_http_url:
                # Forward local orchestrator session messages first
                for line in rt.dag.get_logs("model_session", tail=50):
                    await ws.send_text(line)
                try:
                    from wsproto import ConnectionType, WSConnection
                    from wsproto.events import Request as WsRequest, TextMessage
                    hp = sess.agent_http_url.split("://", 1)[-1].split("/", 1)[0]
                    host, port_s = hp.split(":", 1) if ":" in hp else (hp, "8420")
                    r, w = await asyncio.open_connection(host, int(port_s))
                    conn = WSConnection(ConnectionType.CLIENT)
                    w.write(conn.send(WsRequest(host=hp, target=f"/ws/logs/{sess_id}")))
                    await w.drain()
                    try:
                        while True:
                            chunk = await asyncio.wait_for(r.read(65536), timeout=30.0)
                            if not chunk:
                                break
                            conn.receive_data(chunk)
                            for ev in conn.events():
                                if isinstance(ev, TextMessage):
                                    await ws.send_text(ev.data)
                    finally:
                        w.close()
                        await w.wait_closed()
                    return
                except Exception as exc:
                    await ws.send_text(f"[proxy] remote log stream ended: {exc}")

        unit_id = "model_session" if target.startswith("session:") else target
        initial = rt.dag.get_logs(unit_id, tail=500)
        for line in initial:
            await ws.send_text(line)
        sent = len(initial)
        try:
            while True:
                await asyncio.sleep(0.5)
                cur = rt.dag.get_logs(unit_id, tail=2000)
                if len(cur) > sent:
                    for line in cur[sent:]:
                        await ws.send_text(line)
                    sent = len(cur)
        except WebSocketDisconnect:
            pass

    @app.get("/favicon.ico")
    async def favicon():
        return Response(status_code=204)

    @app.websocket("/ws/cams")
    async def ws_cams(ws: WebSocket):
        await ws.accept()
        cam_order = ["cam_front", "cam_fl", "cam_fr", "cam_back", "cam_bl", "cam_br"]
        ctrl_state: Dict[str, Any] = {"active": True, "cams": list(range(len(cam_order)))}
        stop_ev = asyncio.Event()

        async def recv_ctrl():
            try:
                while not stop_ev.is_set():
                    msg = await ws.receive_text()
                    try:
                        obj = json.loads(msg)
                        if isinstance(obj, dict):
                            if "active" in obj:
                                ctrl_state["active"] = bool(obj["active"])
                            if isinstance(obj.get("cams"), list):
                                ctrl_state["cams"] = [
                                    int(i) for i in obj["cams"]
                                    if isinstance(i, (int, float)) and 0 <= int(i) < len(cam_order)
                                ]
                    except (json.JSONDecodeError, ValueError, TypeError):
                        pass
            except (WebSocketDisconnect, Exception):
                stop_ev.set()

        async def send_frames():
            try:
                while not stop_ev.is_set():
                    if not ctrl_state["active"]:
                        await asyncio.sleep(0.15)
                        continue
                    snap = rt.safety.snapshot()
                    sess = rt.agent.active_session
                    fps_est = 1000.0 / max(10.0, sess.infer_ms) if (sess and sess.infer_ms > 0) else 0.0
                    sup_str = str(snap["supervisor_state"])
                    for idx in list(ctrl_state["cams"]):
                        if stop_ev.is_set():
                            break
                        cam_id = cam_order[idx]
                        u = rt.dag.units.get(cam_id)
                        active = bool(u and u.driver_running and u.hub_enabled and u.state == "HEALTHY")
                        if rt.ros_bridge is not None:
                            jpg = rt.ros_bridge.get_camera_jpeg(cam_id)
                        else:
                            jpg = rt.sim.render_camera_jpeg(
                                cam_id,
                                supervisor_state=sup_str,
                                active=active,
                                model_fps=fps_est,
                            )
                        pkt = struct.pack("<BI", idx, len(jpg)) + jpg
                        await ws.send_bytes(pkt)
                    await asyncio.sleep(0.10)
            except (WebSocketDisconnect, Exception):
                stop_ev.set()

        rtask = asyncio.create_task(recv_ctrl())
        stask = asyncio.create_task(send_frames())
        try:
            await asyncio.wait({rtask, stask}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            stop_ev.set()
            for t in (rtask, stask):
                t.cancel()
                try:
                    await t
                except (asyncio.CancelledError, Exception):
                    pass

    # Static Cockpit UI mounted LAST so /api and /ws take precedence
    if UI_DIR.exists():
        app.mount("/", StaticFiles(directory=str(UI_DIR), html=True), name="cockpit_ui")

    return app
