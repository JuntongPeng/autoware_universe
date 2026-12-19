"""FastAPI HTTP/WS control plane, asyncio TCP_NODELAY data+lease server, and UDP discovery."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import socket
import struct
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from pydantic import BaseModel, Field

from .proto import (
    FRAME_HEADER_SIZE,
    LEASE_PACKET_SIZE,
    MAGIC_FRAME,
    MAGIC_LEASE,
    LanFramePacket,
    LeasePacket,
    TrajectoryResponsePacket,
    Waypoint2D,
)
from .session_manager import SessionManager


class PreflightReq(BaseModel):
    model_id: str
    transport_profile: str | None = None
    active_modalities: list[str] | None = None


class SpinUpReq(BaseModel):
    model_id: str
    session_id: str | None = None
    transport_profile: str | None = None
    use_mock_worker: bool = False
    lease_ttl_ms: int = Field(default=300, ge=150, le=5000)


class WarmUpReq(BaseModel):
    session_id: str | None = None
    num_iters: int = Field(default=3, ge=1, le=20)


class StopReq(BaseModel):
    session_id: str | None = None
    reason: str = "requested"


class DebugFaultReq(BaseModel):
    drop_lease: bool = False


class _DiscoveryProtocol(asyncio.DatagramProtocol):
    def __init__(self, mgr: SessionManager) -> None:
        self.mgr = mgr
        self.transport: asyncio.DatagramTransport | None = None

    def connection_made(self, transport: asyncio.BaseTransport) -> None:
        self.transport = transport  # type: ignore[assignment]

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        if data.strip() == b"E2E_DISCOVER" and self.transport is not None:
            payload = json.dumps(self.mgr.discovery_payload()).encode("utf-8")
            self.transport.sendto(payload, addr)


async def _handle_data_client(
    mgr: SessionManager, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
) -> None:
    sock = writer.get_extra_info("socket")
    if sock is not None:
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
    try:
        while True:
            try:
                magic_bytes = await reader.readexactly(4)
            except asyncio.IncompleteReadError:
                break
            magic = struct.unpack("<I", magic_bytes)[0]
            if magic == MAGIC_LEASE:
                try:
                    rest = await reader.readexactly(LEASE_PACKET_SIZE - 4)
                except asyncio.IncompleteReadError:
                    break
                try:
                    ping = LeasePacket.decode(magic_bytes + rest)
                except ValueError:
                    continue
                if mgr.drop_lease:
                    # Simulate LAN cable unplug: swallow ACK and stop refreshing lease.
                    continue
                mgr.record_lease_ping(ping.session_id_hash)
                ack = LeasePacket(
                    is_ack=1,
                    seq=ping.seq,
                    host_monotonic_ns=ping.host_monotonic_ns,
                    lease_ttl_ms=ping.lease_ttl_ms,
                    session_id_hash=ping.session_id_hash,
                )
                writer.write(ack.encode())
                await writer.drain()
            elif magic == MAGIC_FRAME:
                try:
                    hdr_rest = await reader.readexactly(FRAME_HEADER_SIZE - 4)
                except asyncio.IncompleteReadError:
                    break
                hdr = magic_bytes + hdr_rest
                payload_bytes = struct.unpack_from("<I", hdr, 8)[0]
                try:
                    body_and_crc = await reader.readexactly(payload_bytes + 4)
                except asyncio.IncompleteReadError:
                    break
                try:
                    frame = LanFramePacket.decode(hdr + body_and_crc)
                except ValueError:
                    continue

                sess = mgr.get_active_session()
                if sess is None or sess.state not in ("HEALTHY", "WARMING_UP"):
                    continue
                vx, yaw_rate = frame.parse_ego_vx_yaw_rate()
                try:
                    res = await asyncio.to_thread(
                        mgr.infer_with_worker,
                        sess,
                        capture_timestamp_ns=frame.capture_timestamp_ns,
                        frame_id=frame.frame_id,
                        vx=vx,
                        yaw_rate=yaw_rate,
                        nav_command=frame.nav_command,
                        warmup=False,
                    )
                except Exception as exc:
                    sess.append_log("data", "ERROR", f"Inference error: {exc}")
                    continue

                pts = [
                    Waypoint2D(
                        x=float(p["x"]),
                        y=float(p["y"]),
                        yaw=float(p.get("yaw", 0.0)),
                        vx=float(p.get("vx", 0.0)),
                        ax=float(p.get("ax", 0.0)),
                        time_from_start_s=float(p.get("time_from_start_s", 0.0)),
                    )
                    for p in res.get("points", [])
                ]
                resp = TrajectoryResponsePacket(
                    capture_timestamp_ns=frame.capture_timestamp_ns,
                    frame_id=frame.frame_id,
                    session_id_hash=sess.session_id_hash,
                    infer_ms=float(res.get("infer_ms", 0.0)),
                    backbone_age_ms=float(res.get("backbone_age_ms", 0.0)),
                    points=pts,
                )
                writer.write(resp.encode())
                await writer.drain()
            else:
                break
    finally:
        try:
            writer.close()
            await writer.wait_closed()
        except OSError:
            pass


class AgentServerRuntime:
    """Owns the background asyncio TCP data server, UDP discovery, and lease watchdog."""

    def __init__(self, mgr: SessionManager, bind_host: str = "0.0.0.0") -> None:
        self.mgr = mgr
        self.bind_host = bind_host
        self.tcp_server: asyncio.AbstractServer | None = None
        self.udp_transport: asyncio.DatagramTransport | None = None
        self.watchdog_task: asyncio.Task[None] | None = None
        self.bound_data_port: int = mgr.data_port
        self.bound_discovery_port: int = mgr.discovery_port

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        self.tcp_server = await asyncio.start_server(
            lambda r, w: _handle_data_client(self.mgr, r, w),
            host=self.bind_host,
            port=self.mgr.data_port,
            reuse_address=True,
        )
        if self.tcp_server.sockets:
            self.bound_data_port = self.tcp_server.sockets[0].getsockname()[1]
            self.mgr.data_port = self.bound_data_port

        self.udp_transport, _ = await loop.create_datagram_endpoint(
            lambda: _DiscoveryProtocol(self.mgr),
            local_addr=(self.bind_host, self.mgr.discovery_port),
            reuse_port=False,
        )
        sock = self.udp_transport.get_extra_info("socket")
        if sock is not None:
            self.bound_discovery_port = sock.getsockname()[1]
            self.mgr.discovery_port = self.bound_discovery_port

        self.watchdog_task = asyncio.create_task(self._watchdog_loop())

    async def _watchdog_loop(self) -> None:
        while True:
            await asyncio.sleep(0.025)
            self.mgr.check_lease_expiry()

    async def stop(self) -> None:
        if self.watchdog_task is not None:
            self.watchdog_task.cancel()
            try:
                await self.watchdog_task
            except asyncio.CancelledError:
                pass
        if self.udp_transport is not None:
            self.udp_transport.close()
        if self.tcp_server is not None:
            self.tcp_server.close()
            await self.tcp_server.wait_closed()
        active = self.mgr.get_active_session()
        if active is not None:
            self.mgr.stop(active.session_id, reason="agent_shutdown")


def create_app(
    *,
    models_dir: str | Path | None = None,
    http_port: int = 8420,
    data_port: int = 8421,
    discovery_port: int = 8419,
    bind_host: str = "0.0.0.0",
    enable_background_servers: bool = True,
) -> FastAPI:
    default_models = Path(__file__).resolve().parent.parent / "models"
    mgr = SessionManager(
        models_dir=Path(models_dir) if models_dir else default_models,
        http_port=http_port,
        data_port=data_port,
        discovery_port=discovery_port,
    )
    runtime = AgentServerRuntime(mgr, bind_host=bind_host)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        if enable_background_servers:
            await runtime.start()
        try:
            yield
        finally:
            if enable_background_servers:
                await runtime.stop()
            else:
                active = mgr.get_active_session()
                if active is not None:
                    mgr.stop(active.session_id, reason="app_shutdown")

    app = FastAPI(title="e2e-agentd", version="0.1.0", lifespan=lifespan)
    app.state.manager = mgr
    app.state.runtime = runtime

    @app.get("/device/status")
    async def device_status() -> dict[str, Any]:
        return mgr.device_status()

    @app.get("/models")
    async def list_models() -> dict[str, Any]:
        return {"models": mgr.list_models()}

    @app.post("/session/preflight")
    async def session_preflight(req: PreflightReq) -> dict[str, Any]:
        return mgr.preflight(
            req.model_id,
            transport_profile=req.transport_profile,
            active_modalities=req.active_modalities,
        )

    @app.post("/session/spinup")
    async def session_spinup(req: SpinUpReq) -> dict[str, Any]:
        try:
            sess = mgr.spinup(
                req.model_id,
                session_id=req.session_id,
                transport_profile=req.transport_profile,
                use_mock_worker=req.use_mock_worker,
                lease_ttl_ms=req.lease_ttl_ms,
            )
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        return {**sess.summary(), "data_port": mgr.data_port}

    @app.post("/session/warmup")
    async def session_warmup(req: WarmUpReq) -> dict[str, Any]:
        try:
            return await asyncio.to_thread(mgr.warmup, req.session_id, req.num_iters)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=500, detail=str(exc)) from exc

    @app.post("/session/stop")
    async def session_stop(req: StopReq) -> dict[str, Any]:
        return mgr.stop(req.session_id, reason=req.reason)

    @app.post("/debug/fault")
    async def debug_fault(req: DebugFaultReq) -> dict[str, Any]:
        mgr.drop_lease = bool(req.drop_lease)
        active = mgr.get_active_session()
        if active is not None:
            active.append_log(
                "debug",
                "WARN",
                f"drop_lease set to {mgr.drop_lease}",
            )
        return {"drop_lease": mgr.drop_lease, "state": mgr.device_status()["state"]}

    @app.websocket("/ws/logs/{session_id}")
    async def ws_logs(websocket: WebSocket, session_id: str) -> None:
        sess = mgr.get_session(session_id)
        if sess is None:
            await websocket.close(code=4404, reason="session_not_found")
            return
        await websocket.accept()
        loop = asyncio.get_running_loop()
        q: asyncio.Queue[dict[str, Any]] = asyncio.Queue(maxsize=500)
        for entry in sess.tail_logs(500):
            await websocket.send_json(entry)
        with sess.log_lock:
            sess.log_subscribers.append((loop, q))
        try:
            while True:
                entry = await q.get()
                await websocket.send_json(entry)
        except WebSocketDisconnect:
            pass
        finally:
            with sess.log_lock:
                sess.log_subscribers = [
                    pair for pair in sess.log_subscribers if pair[1] is not q
                ]

    return app
