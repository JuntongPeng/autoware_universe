"""Unit tests for e2e_orchestrator (no httpx, websockets, numpy, or pyyaml)."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request

# Ensure package importable directly from repo root
PKG_ROOT = Path(__file__).resolve().parent.parent
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from e2e_orchestrator.agent_client import (
    MAGIC_FRAME,
    MAGIC_LEASE,
    MAGIC_TRAJ,
    TLV_EGO_STATE,
    decode_lease_packet,
    decode_traj_packet,
    encode_ego_tlv,
    encode_lan_frame_packet,
    encode_lease_packet,
    fnv1a_64,
)
from e2e_orchestrator.dag_supervisor import ConflictError, DagSupervisor
from e2e_orchestrator.recorder_engine import MCAP_MAGIC, RecorderEngine
from e2e_orchestrator.safety_binding import SafetyBinding
from e2e_orchestrator.server import create_app
from e2e_orchestrator.telemetry_packer import (
    MSG_BEV_LIDAR,
    MSG_BEV_RADAR,
    MSG_EGO_DBW,
    MSG_LATENCY,
    MSG_RECORDER_DEVICE,
    MSG_SENSOR_SYNC,
    MSG_TRAJECTORY,
    TELEMETRY_MAGIC,
    pack_bev_lidar,
    pack_bev_radar,
    pack_ego_dbw,
    pack_latency,
    pack_recorder_device,
    pack_sensor_sync,
    pack_trajectory,
    unpack_header,
)


def _find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _http_req(method: str, url: str, body=None):
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5.0) as resp:
            raw = resp.read()
            ctype = resp.headers.get("Content-Type", "")
            return resp.status, (json.loads(raw.decode("utf-8")) if "json" in ctype else raw), ctype
    except urllib.error.HTTPError as err:
        raw = err.read()
        return err.code, json.loads(raw.decode("utf-8")) if raw else {}, err.headers.get("Content-Type", "")


class TestTelemetryPacker(unittest.TestCase):
    def test_all_0xe2e1_frames(self) -> None:
        ts = 123456789
        f1 = pack_ego_dbw(
            1, ts, x=1.0, y=2.0, yaw=0.3, vx=5.0, ax=0.1, steer_rad=-0.05,
            brake_pct=10.0, throttle_pct=20.0, dbw_stage=1, supervisor_state=2,
            gear=2, mrm_profile=0, aeb_ttc_s=9.9, radar_ttc_s=8.8, override_flags=0, capture_age_ms=12.0,
        )
        magic, ver, mtype, _fl, seq, cts, plen = unpack_header(f1)
        self.assertEqual((magic, ver, mtype, seq, cts, plen), (TELEMETRY_MAGIC, 1, MSG_EGO_DBW, 1, ts, 56))
        self.assertEqual(len(f1), 28 + 56)

        f2 = pack_sensor_sync(2, ts, 0x3F, 0x3F, [{"mask_bit": 1, "unit_state": "HEALTHY", "model_role": "required", "driver_running": True, "hub_enabled": True, "fps": 20.0, "drop_pct": 0.0, "skew_ms": 5.0}])
        self.assertEqual(unpack_header(f2)[2], MSG_SENSOR_SYNC)
        self.assertEqual(len(f2), 28 + 12 + 20)

        f3 = pack_trajectory(3, ts, [(0, 0, 0, 5, 0), (5, 0.2, 0.04, 5, 1.0)], valid=True, shadow_diverged=False, ade_m=0.2, fde_1s_m=0.1, fde_2s_m=0.2, fde_3s_m=0.3)
        self.assertEqual(unpack_header(f3)[2], MSG_TRAJECTORY)
        self.assertEqual(len(f3), 28 + 40 + 2 * 20)

        f4 = pack_latency(4, ts, sync_ms=5, encode_ms=4, lan_rtt_ms=2, infer_ms=25, decode_ms=1, bridge_ms=1, total_ms=38, budget_ms=500, agent_lease_ms=10)
        self.assertEqual(unpack_header(f4)[2], MSG_LATENCY)
        self.assertEqual(len(f4), 28 + 36)

        f5 = pack_recorder_device(5, ts, write_mbps=12.5, free_gb=200.0, ring_fill_pct=85.0, gpu_vram_pct=40.0, rec_mode=3, recording=True, disk_level=0, link_state=1, link_mbps=2500, ptp_offset_us=12)
        self.assertEqual(unpack_header(f5)[2], MSG_RECORDER_DEVICE)
        self.assertEqual(len(f5), 28 + 24)

        fl = pack_bev_lidar(6, ts, [(1.0, -2.0, 0.5, 200)])
        self.assertEqual(unpack_header(fl)[2], MSG_BEV_LIDAR)
        self.assertEqual(len(fl), 28 + 4 + 7)

        fr = pack_bev_radar(7, ts, [(10.0, 0.5, -3.0, 0.0, 15.0)])
        self.assertEqual(unpack_header(fr)[2], MSG_BEV_RADAR)
        self.assertEqual(len(fr), 28 + 4 + 20)


class TestAgentWireCodecs(unittest.TestCase):
    def test_e2ef_and_e2el_roundtrip(self) -> None:
        ego = encode_ego_tlv(1.0, 2.0, 0.1, 6.0, 0.2, 0.01)
        self.assertEqual(len(ego), 116)
        pkt = encode_lan_frame_packet(7, 999999, 0x3F, 0x3F, 2, [(TLV_EGO_STATE, ego)])
        self.assertEqual(struct.unpack_from("<I", pkt, 0)[0], MAGIC_FRAME)
        self.assertEqual(struct.unpack_from("<Q", pkt, 20)[0], 999999)

        lease = encode_lease_packet(3, fnv1a_64("sess-abc"), is_ack=0, ttl_ms=300)
        self.assertEqual(len(lease), 36)
        self.assertEqual(struct.unpack_from("<I", lease, 0)[0], MAGIC_LEASE)
        dec = decode_lease_packet(lease)
        self.assertIsNotNone(dec)
        self.assertEqual(dec["seq"], 3)
        self.assertEqual(dec["lease_ttl_ms"], 300)
        self.assertIsNone(decode_lease_packet(lease[:-1] + bytes([lease[-1] ^ 0xFF])))

        # Confirm decode_traj_packet rejects corrupt CRC
        bad_traj = struct.pack("<IHHQQQffI", MAGIC_TRAJ, 1, 0, 123, 1, 2, 10.0, 0.0, 8) + b"\x00\x00\x00\x00"
        self.assertIsNone(decode_traj_packet(bad_traj))


class TestDagAndRecorder(unittest.TestCase):
    def test_dag_conflict_guards(self) -> None:
        dag = DagSupervisor()
        dag.set_unit_state("model_session", "HEALTHY", "up", running=True)
        with self.assertRaises(ConflictError) as ctx:
            dag.patch_sensor("cam_front", hub_enabled=False, driver_running=False)
        self.assertEqual(ctx.exception.code, "MODEL_REQUIRED_MODALITY")
        # Force works
        res = dag.patch_sensor("cam_front", hub_enabled=False, driver_running=False, force=True)
        self.assertEqual(res["unit_state"], "STOPPED")
        self.assertEqual(dag.units["model_session"].state, "DEGRADED")

        # imu_raw is hard-required by local_odom
        with self.assertRaises(ConflictError) as ctx2:
            dag.patch_sensor("imu_raw", driver_running=False)
        self.assertIn("local_odom", ctx2.exception.blockers)

    def test_recorder_mcap_magic_and_sidecar(self) -> None:
        tmp = tempfile.mkdtemp(prefix="e2e_rec_test_")
        try:
            rec = RecorderEngine(bag_dir=tmp)
            rec.start("SHADOW_RING", "minimal_shadow", tags=["test"])
            rec.push_sample("/localization/kinematic_state", 1000, {"vx": 5.0})
            rec.push_sample("/e2e/shadow/metrics", 2000, {"ade_m": 0.4})
            res = rec.bookmark(label="unit_test_clip", tags=["cut-in"], flush_clip=True, ade_m=0.4, fde_3s_m=0.9)
            self.assertTrue(res["flushed"])
            mcap_path = Path(res["clip"]["path"])
            json_path = Path(res["clip"]["sidecar_path"])
            self.assertTrue(mcap_path.exists())
            self.assertTrue(json_path.exists())
            data = mcap_path.read_bytes()
            self.assertTrue(data.startswith(MCAP_MAGIC))
            self.assertTrue(data.endswith(MCAP_MAGIC))
            sidecar = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(sidecar["reason"], "unit_test_clip")
            self.assertIn("cut-in", sidecar["tags"])

            stopped = rec.stop()
            self.assertTrue(Path(stopped["path"]).exists())
            self.assertTrue(Path(stopped["path"]).read_bytes().startswith(MCAP_MAGIC))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


class TestSafetyBindingAndServer(unittest.TestCase):
    def test_safety_binding_loads_cpp_or_fallback(self) -> None:
        sup = SafetyBinding()
        try:
            # Should prefer ctypes C++ .so if built in /tmp/e2e_build/lib/
            if Path("/tmp/e2e_build/lib/libe2e_safety_supervisor.so").exists():
                self.assertTrue(sup.backend.startswith("ctypes:"))
            now_ns = time.monotonic_ns()
            sup.update_ego(now_ns, 0.0, 0.0, 0.0, 0.0, 0.0, 4)
            sup.update_gate_ready(True, True, True, True, 11, True)
            sup.update_model_health(True, True, 0x3F | (1 << 16) | (1 << 17), 0x3F | (1 << 16) | (1 << 17))
            sup.set_aeb_status(now_ns, 0, True)
            pts = [(float(i), 0.0, 0.0, 3.0, 0.0, float(i) * 0.5) for i in range(6)]
            self.assertTrue(sup.feed_trajectory(now_ns, now_ns, pts))
            self.assertTrue(sup.request_dbw_stage(now_ns, "STANDBY", False))
            sup.step(now_ns)
            snap = sup.snapshot()
            self.assertEqual(snap["stage"], "STANDBY")
            self.assertTrue(snap["prearm_ok"])
            self.assertTrue(sup.request_dbw_stage(now_ns, "ENGAGED", True))
            self.assertTrue(sup.request_mode(now_ns, "AUTO"))
            self.assertEqual(sup.snapshot()["supervisor_state"], "AUTO")
            sup.trigger_estop(now_ns, "EMERGENCY", "unit_test_estop")
            self.assertEqual(sup.snapshot()["supervisor_state"], "MRM_STOP")
        finally:
            sup.close()

    def test_full_rest_and_ws_endpoints(self) -> None:
        tmp_dir = tempfile.mkdtemp(prefix="e2e_srv_test_")
        port = _find_free_port()
        base = f"http://127.0.0.1:{port}"
        app = create_app(agent_url="http://127.0.0.1:18499", bag_dir=tmp_dir, enable_bg_loop=True)

        import uvicorn
        config = uvicorn.Config(app, host="127.0.0.1", port=port, ws="wsproto", log_level="warning")
        server = uvicorn.Server(config)
        thread = threading.Thread(target=server.run, daemon=True)
        thread.start()
        try:
            # Wait for startup
            for _ in range(40):
                try:
                    code, _, _ = _http_req("GET", f"{base}/api/v1/dag")
                    if code == 200:
                        break
                except Exception:
                    time.sleep(0.05)

            # Serve static UI
            code, html, _ = _http_req("GET", f"{base}/")
            self.assertEqual(code, 200)
            self.assertIn(b"E2E Cockpit", html)

            # Sensors + DAG
            code, sensors, _ = _http_req("GET", f"{base}/api/v1/sensors")
            self.assertEqual(code, 200)
            self.assertEqual(len(sensors["sensors"]), 10)

            code, pre, _ = _http_req("POST", f"{base}/api/v1/sessions/preflight", {
                "device_id": "local-gpu0",
                "model_id": "vad_carla_tiny_v1",
                "checkpoint": "vad-carla-tiny-fp16.plan",
                "transport_profile": "local_cuda_ipc",
            })
            self.assertEqual(code, 200)
            self.assertTrue(pre["ok"])

            # Local model spin-up
            code, sess, _ = _http_req("POST", f"{base}/api/v1/sessions", {
                "device_id": "local-gpu0",
                "model_id": "vad_carla_tiny_v1",
                "checkpoint": "vad-carla-tiny-fp16.plan",
                "transport_profile": "local_cuda_ipc",
            })
            self.assertEqual(code, 200)
            self.assertEqual(sess["state"], "HEALTHY")

            # Wait >0.5s for TimeoutDiag tick
            time.sleep(0.65)
            code, st1, _ = _http_req("POST", f"{base}/api/v1/dbw/stage", {"target": "STANDBY"})
            self.assertEqual(code, 200)
            self.assertEqual(st1["stage"], "STANDBY")

            # Confirm required for ENGAGED
            code, _, _ = _http_req("POST", f"{base}/api/v1/dbw/stage", {"target": "ENGAGED"})
            self.assertEqual(code, 409)

            code, st2, _ = _http_req("POST", f"{base}/api/v1/dbw/stage", {"target": "ENGAGED", "confirm_token": "HOLD_CONFIRMED"})
            self.assertEqual(code, 200)
            self.assertEqual(st2["stage"], "ENGAGED")

            code, st3, _ = _http_req("POST", f"{base}/api/v1/dbw/mode", {"mode": "AUTO"})
            self.assertEqual(code, 200)
            self.assertEqual(st3["supervisor_state"], "AUTO")

            # E-Stop
            code, es, _ = _http_req("POST", f"{base}/api/v1/dbw/estop", {"source": "test"})
            self.assertEqual(code, 200)
            self.assertEqual(es["supervisor_state"], "MRM_STOP")

            # Recorder bookmark creates real MCAP
            code, bm, _ = _http_req("POST", f"{base}/api/v1/recorder/bookmark", {"label": "srv_bm", "tags": ["edge-case"], "flush_clip": True})
            self.assertEqual(code, 200)
            self.assertTrue(Path(bm["clip"]["path"]).read_bytes().startswith(MCAP_MAGIC))

            # One MJPEG frame check
            req = urllib.request.Request(f"{base}/api/v1/streams/cam/cam_front.mjpg")
            with urllib.request.urlopen(req, timeout=3.0) as resp:
                chunk = resp.read(2048)
                self.assertIn(b"image/jpeg", chunk)
                self.assertIn(b"\xff\xd8\xff", chunk)

            # Favicon 204 check
            code, _, _ = _http_req("GET", f"{base}/favicon.ico")
            self.assertEqual(code, 204)

            # IMU raw stays required when vad_carla_tiny_v1 manifest declares ego_state
            from e2e_orchestrator.agent_client import AgentClient
            ac = AgentClient()
            norm = ac._normalize_agent_model({
                "id": "vad_carla_tiny_v1",
                "modalities": {"required": {"cameras": {"count": 6}, "ego_state": {"needs_accel": True}}},
            })
            self.assertTrue(bool(norm["required_mask"] & (1 << 16)))  # imu_raw
            self.assertEqual(ac._normalize_endpoint_key("http://localhost:8420/"), ac._normalize_endpoint_key("http://127.0.0.1:8420"))

            # Binary WebSocket check (/ws/telemetry + multiplexed /ws/cams) via wsproto over asyncio
            async def check_ws():
                from wsproto import ConnectionType, WSConnection
                from wsproto.events import BytesMessage, Request, TextMessage
                r, w = await asyncio.open_connection("127.0.0.1", port)
                conn = WSConnection(ConnectionType.CLIENT)
                w.write(conn.send(Request(host=f"127.0.0.1:{port}", target="/ws/telemetry")))
                await w.drain()
                got_bin = False
                deadline = time.monotonic() + 2.0
                while time.monotonic() < deadline and not got_bin:
                    data = await asyncio.wait_for(r.read(65536), timeout=1.0)
                    conn.receive_data(data)
                    for ev in conn.events():
                        if isinstance(ev, BytesMessage) and len(ev.data) >= 28:
                            self.assertEqual(struct.unpack_from("<H", ev.data, 0)[0], TELEMETRY_MAGIC)
                            got_bin = True
                w.close()
                await w.wait_closed()
                self.assertTrue(got_bin)

                r2, w2 = await asyncio.open_connection("127.0.0.1", port)
                c2 = WSConnection(ConnectionType.CLIENT)
                w2.write(c2.send(Request(host=f"127.0.0.1:{port}", target="/ws/cams")))
                await w2.drain()
                seen_cams = set()
                sent_ctrl = False
                deadline2 = time.monotonic() + 3.0
                while time.monotonic() < deadline2 and len(seen_cams) < 6:
                    data = await asyncio.wait_for(r2.read(65536), timeout=1.5)
                    c2.receive_data(data)
                    for ev in c2.events():
                        if not sent_ctrl and type(ev).__name__ == "AcceptConnection":
                            w2.write(c2.send(TextMessage(data=json.dumps({"active": True, "cams": [0, 1, 2, 3, 4, 5]}))))
                            await w2.drain()
                            sent_ctrl = True
                        elif isinstance(ev, BytesMessage) and len(ev.data) >= 8:
                            cam_idx, jpg_len = struct.unpack_from("<BI", ev.data, 0)
                            self.assertEqual(len(ev.data), 5 + jpg_len)
                            self.assertEqual(ev.data[5:8], b"\xff\xd8\xff")
                            seen_cams.add(cam_idx)
                w2.close()
                await w2.wait_closed()
                self.assertEqual(seen_cams, {0, 1, 2, 3, 4, 5})

            asyncio.run(check_ws())

            # Clean stop session
            code, _, _ = _http_req("DELETE", f"{base}/api/v1/sessions/{sess['session_id']}")
            self.assertEqual(code, 200)
        finally:
            server.should_exit = True
            thread.join(timeout=3.0)
            shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
