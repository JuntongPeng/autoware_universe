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
from .dag_supervisor import ConflictError, DagSupervisor, SENSOR_SPECS
from .hil_simulator import HilSimulator
from .recorder_engine import RecorderEngine, REC_MODE_CODE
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


class OrchestratorRuntime:
    """Owns background simulation/safety/telemetry loop and connected WS clients."""

    def __init__(
        self,
        *,
        agent_url: str = "http://127.0.0.1:8420",
        bag_dir: str = "/tmp/e2e_bags",
        safety_lib_path: str = DEFAULT_LIB_PATH,
    ) -> None:
        self.dag = DagSupervisor()
        self.safety = SafetyBinding(safety_lib_path)
        self.recorder = RecorderEngine(bag_dir=bag_dir)
        self.agent = AgentClient(default_agent_url=agent_url)
        self.sim = HilSimulator()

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
        # Keep model session warm-ready? Default starts STOPPED until user spins up
        self._bg_task = asyncio.create_task(self._tick_loop())

    async def stop(self) -> None:
        if self._bg_task is not None:
            self._bg_task.cancel()
            try:
                await self._bg_task
            except asyncio.CancelledError:
                pass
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

                # Refresh sensor live pills
                ov: Dict[str, Dict[str, float]] = {}
                for spec in SENSOR_SPECS:
                    sid = str(spec["id"])
                    u = self.dag.units[sid]
                    active = u.driver_running and u.hub_enabled and u.state == "HEALTHY"
                    ov[sid] = {
                        "fps": float(spec["target_fps"]) * (0.98 + 0.02 * ((tick % 5) / 4.0)) if active else 0.0,
                        "drop_pct": 0.0 if active else 0.0,
                        "skew_ms": 4.0 + (tick % 6) if active else 0.0,
                        "last_stamp_ns": now_ns if active else 0,
                    }
                self._last_sensor_override = ov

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
                            x=float(sim_st["x"]), y=float(sim_st["y"]), yaw=float(sim_st["yaw"]),
                            vx=float(sim_st["vx"]), ax=float(sim_st["ax"]), steer_rad=float(sim_st["steer_rad"]),
                            brake_pct=float(sim_st["brake_pct"]), throttle_pct=float(sim_st["throttle_pct"]),
                            dbw_stage=int(snap["stage_code"]), supervisor_state=int(snap["supervisor_state_code"]),
                            gear=_gear_ui_code(int(snap["gear_cmd"])), mrm_profile=int(snap["mrm_profile_code"]),
                            aeb_ttc_s=float(sim_st["aeb_ttc_s"]), radar_ttc_s=float(sim_st["radar_ttc_s"]),
                            override_flags=self._override_flags | (4 if snap["override_latched"] else 0),
                            capture_age_ms=float(snap["last_traj_age_ms"]) if snap["last_traj_age_ms"] < 5000 else 0.0,
                            yaw_rate=float(sim_st["yaw_rate"]),
                        ),
                        pack_sensor_sync(
                            self._seq, now_ns,
                            int(sensors_payload["stream_enabled_mask"]),
                            int(sensors_payload["modality_valid_mask"]),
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
                            write_mbps=self.recorder.write_mbps(),
                            free_gb=free_gb,
                            ring_fill_pct=self.recorder.ring_fill_pct(),
                            gpu_vram_pct=32.0 if sess else 4.0,
                            rec_mode=REC_MODE_CODE.get(self.recorder.mode, 0),
                            recording=self.recorder.recording,
                            disk_level=disk_code,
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
                    bev_frames = [
                        pack_bev_lidar(self._seq, now_ns, self.sim.generate_lidar_ego()),
                        pack_bev_radar(self._seq, now_ns, sim_st["radar_targets"]),  # type: ignore[arg-type]
                        pack_bev_trail(self._seq, now_ns, sim_st["trail_xy"]),  # type: ignore[arg-type]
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
) -> FastAPI:
    rt = OrchestratorRuntime(agent_url=agent_url, bag_dir=bag_dir, safety_lib_path=safety_lib_path)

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
                rt.agent.stop_session(force=True)
                rt.safety.close()

    app = FastAPI(title="e2e-orchestrator", version="0.1.0", lifespan=lifespan)
    app.state.runtime = rt

    # ---- Sensors & DAG (Req 1) ----
    @app.get("/api/v1/sensors")
    async def get_sensors():
        return rt.dag.list_sensors(rt._last_sensor_override)

    @app.patch("/api/v1/sensors/{sensor_id}")
    async def patch_sensor(sensor_id: str, req: SensorPatchReq):
        try:
            return rt.dag.patch_sensor(
                sensor_id,
                hub_enabled=req.hub_enabled,
                driver_running=req.driver_running,
                force=req.force,
            )
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown sensor '{sensor_id}'")
        except ConflictError as exc:
            return JSONResponse(status_code=409, content={"error": exc.code, "message": exc.message, "blockers": exc.blockers})

    @app.post("/api/v1/sensors/preset/{preset_id}")
    async def post_preset(preset_id: str, req: Optional[ForceReq] = None):
        force = req.force if req else False
        try:
            sensors = rt.dag.apply_preset(preset_id, force=force)
            return {"active_preset": preset_id, "sensors": sensors}
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown preset '{preset_id}'")
        except ConflictError as exc:
            return JSONResponse(status_code=409, content={"error": exc.code, "message": exc.message, "blockers": exc.blockers})

    @app.post("/api/v1/units/{unit_id}/restart")
    async def post_restart_unit(unit_id: str, force: bool = Query(default=False)):
        try:
            return rt.dag.restart_unit(unit_id, force=force)
        except KeyError:
            raise HTTPException(status_code=404, detail=f"Unknown unit '{unit_id}'")
        except ConflictError as exc:
            return JSONResponse(status_code=409, content={"error": exc.code, "message": exc.message, "blockers": exc.blockers})

    @app.get("/api/v1/dag")
    async def get_dag():
        return rt.dag.dag_snapshot()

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
        st = rt.safety.snapshot()
        st["override_flags"] = rt._override_flags
        rt.emit_event("dbw_changed", st)
        return st

    # ---- Recorder & Shadow Studio (Req 3) ----
    @app.get("/api/v1/recorder/status")
    async def get_recorder_status():
        s = rt._last_sim_snapshot
        return rt.recorder.status_dict(
            ade_m=float(s.get("ade_m", 0.0)),
            fde_1s=float(s.get("fde_1s_m", 0.0)),
            fde_2s=float(s.get("fde_2s_m", 0.0)),
            fde_3s=float(s.get("fde_3s_m", 0.0)),
        )

    @app.post("/api/v1/recorder/start")
    async def post_recorder_start(req: RecorderStartReq):
        try:
            return rt.recorder.start(req.mode, req.profile, req.tags)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))

    @app.post("/api/v1/recorder/stop")
    async def post_recorder_stop():
        return rt.recorder.stop()

    @app.post("/api/v1/recorder/bookmark")
    async def post_recorder_bookmark(req: BookmarkReq):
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
        return rt.recorder.update_triggers(req.model_dump())

    @app.get("/api/v1/recorder/clips")
    async def get_recorder_clips(offset: int = 0, limit: int = 50):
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
