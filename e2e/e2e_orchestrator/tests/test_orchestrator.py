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


class TestRosBridgeHelpers(unittest.TestCase):
    def test_pointcloud2_decimate_and_image_jpeg_and_parsers(self) -> None:
        from e2e_orchestrator.ros_bridge import (
            decimate_pointcloud2,
            encode_ros_image_to_jpeg,
            parse_recorder_status,
            parse_sensor_hub_status,
            parse_supervisor_status,
        )

        # Synthetic PointCloud2: x,y,z float32 + intensity float32 (16 B/pt)
        buf = bytearray()
        buf.extend(struct.pack("<ffff", 10.0, 2.0, 0.5, 0.5))     # valid, intensity -> 128
        buf.extend(struct.pack("<ffff", float("nan"), 0.0, 0.0, 1.0))  # skipped
        buf.extend(struct.pack("<ffff", 150.0, 0.0, 0.0, 0.8))   # outside ROI x>80
        buf.extend(struct.pack("<ffff", 20.0, -3.0, 1.0, 220.0)) # valid, intensity -> 220
        fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7)]
        pts = decimate_pointcloud2(bytes(buf), 16, fields, max_points=100)
        self.assertEqual(len(pts), 2)
        self.assertAlmostEqual(pts[0][0], 10.0, places=3)
        self.assertEqual(pts[0][3], 128)
        self.assertEqual(pts[1][3], 220)

        # Synthetic 4x4 BGR8 image -> resized JPEG
        raw_img = bytes([255, 0, 0] * 16)
        jpg = encode_ros_image_to_jpeg(raw_img, 4, 4, "bgr8", target_size=(32, 18), quality=70)
        self.assertTrue(jpg.startswith(b"\xff\xd8\xff"))

        # JSON status parsers
        hub = parse_sensor_hub_status(json.dumps({
            "timestamp_ns": 999,
            "stream_enabled_mask": 7,
            "modality_valid_mask": 3,
            "active_anchor": "LIDAR_MAIN",
            "emitted_frames": 42,
            "streams": [
                {"id": "imu_data", "fps": 100.0, "drop_count": 0, "age_ms": 2, "valid": True, "enabled": True},
                {"id": "gnss_goal", "fps": 10.0, "drop_count": 1, "age_ms": 65535, "valid": False, "enabled": True},
            ],
        }))
        self.assertEqual(hub["emitted_frames"], 42)
        self.assertIn("imu_raw", hub["streams"])
        self.assertIn("gnss_rx", hub["streams"])
        self.assertEqual(hub["streams"]["gnss_rx"]["skew_ms"], 0.0)

        rec = parse_recorder_status(json.dumps({
            "mode": "SHADOW_RING",
            "profile": "training_full",
            "recording": True,
            "disk_health": "OK",
            "disk_free_gb": 120.5,
            "write_rate_mb_s": 12.0,
            "ring_duration_s": 30.0,
            "ring_fill_pct": 100.0,
            "clips": [{"seq": 1, "reason": "bookmark"}],
        }))
        self.assertTrue(rec["recording"])
        self.assertEqual(len(rec["clips"]), 1)

        sup = parse_supervisor_status(json.dumps({
            "stage": "STANDBY",
            "stage_code": 1,
            "supervisor_state": "MANUAL",
            "supervisor_state_code": 1,
            "pre_arm_ok": False,
        }))
        self.assertEqual(sup["stage"], "STANDBY")
        self.assertEqual(sup["supervisor_state_code"], 1)


class TestProcessManagerAndSystemApi(unittest.TestCase):
    def test_command_builders_and_vimbax_xml_parser(self) -> None:
        from e2e_orchestrator.process_manager import ProcessManager, parse_vimbax_xml_summary

        pm = ProcessManager(bag_dir="/tmp/e2e_test_bags")
        cam0 = pm.build_command("vimbax_camera0")[2]
        self.assertIn("vimbax_camera_node", cam0)
        self.assertIn("camera_id:=DEV_000F315E05D0", cam0)
        self.assertIn("settings_file:=/home/dev/Desktop/camera0_rgb8.xml", cam0)
        self.assertIn("buffer_count:=7", cam0)
        self.assertIn("autostream:=1", cam0)
        self.assertIn("use_ros_time:=true", cam0)

        vel = pm.build_command("velodyne_vlp32c")[2]
        self.assertIn("velodyne-all-nodes-VLP32C-launch.py", vel)
        self.assertIn("min_range:=0.4", vel)

        nov = pm.build_command("novatel_oem7")[2]
        self.assertIn("oem7_net.launch.py", nov)
        self.assertIn("oem7_ip_addr:=192.168.74.122", nov)
        self.assertIn("oem7_port:=2000", nov)

        hub = pm.build_command("e2e_sensor_hub")[2]
        self.assertIn("/velodyne_points", hub)
        self.assertIn("/novatel/oem7/imu/data", hub)
        self.assertIn("/camera0/image_raw", hub)

        rec = pm.build_command("e2e_recorder")[2]
        self.assertIn("e2e_recorder_node", rec)
        self.assertIn("training_full", rec)

        # Sample Allied Vision XML summary parsing
        with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False) as tf:
            tf.write(
                "<CameraSettings><Features>"
                '<Feature Name="ExposureAuto" Value="Off" Type="Enum" />'
                '<Feature Name="ExposureTimeAbs" Value="2500" Type="Float" />'
                '<Feature Name="Gain" Value="11.5" Type="Float" />'
                '<Feature Name="BalanceWhiteAuto" Value="Continuous" Type="Enum" />'
                '<Feature Name="AcquisitionFrameRateAbs" Value="15.0" Type="Float" />'
                "</Features></CameraSettings>"
            )
            xml_path = tf.name
        try:
            summary = parse_vimbax_xml_summary(xml_path)
            self.assertTrue(summary["exists"])
            self.assertEqual(summary["ExposureAuto"], "Off")
            self.assertAlmostEqual(summary["ExposureTimeAbs"], 2500.0)
            self.assertAlmostEqual(summary["Gain"], 11.5)
            self.assertEqual(summary["BalanceWhiteAuto"], "Continuous")
            self.assertAlmostEqual(summary["AcquisitionFrameRateAbs"], 15.0)
        finally:
            Path(xml_path).unlink(missing_ok=True)

    def test_system_endpoints_and_safety_interlocks(self) -> None:
        tmp_dir = tempfile.mkdtemp(prefix="e2e_sys_test_")
        port = _find_free_port()
        base = f"http://127.0.0.1:{port}"
        app = create_app(agent_url="http://127.0.0.1:18499", bag_dir=tmp_dir, enable_bg_loop=True)

        import uvicorn
        config = uvicorn.Config(app, host="127.0.0.1", port=port, ws="wsproto", log_level="warning")
        server = uvicorn.Server(config)
        thread = threading.Thread(target=server.run, daemon=True)
        thread.start()
        try:
            for _ in range(40):
                try:
                    code, _, _ = _http_req("GET", f"{base}/api/v1/system/status")
                    if code == 200:
                        break
                except Exception:
                    time.sleep(0.05)

            code, st, _ = _http_req("GET", f"{base}/api/v1/system/status")
            self.assertEqual(code, 200)
            self.assertEqual(st["mode"], "hil")
            self.assertEqual(len(st["processes"]), 10)
            self.assertIn("camera0", st["vimbax_defaults"])

            code, det, _ = _http_req("POST", f"{base}/api/v1/system/detach", {"detach_on_exit": True})
            self.assertEqual(code, 200)
            self.assertTrue(det["detach_on_exit"])
            _http_req("POST", f"{base}/api/v1/system/detach", {"detach_on_exit": False})

            # HIL -> HIL mode idempotent
            code, mr, _ = _http_req("POST", f"{base}/api/v1/system/mode", {"mode": "hil"})
            self.assertEqual(code, 200)
            self.assertEqual(mr["mode"], "hil")

            # Verify AUTO/ENGAGED blocks mode switch & rebuild with 409
            _http_req("POST", f"{base}/api/v1/sessions", {
                "device_id": "local-gpu0",
                "model_id": "vad_carla_tiny_v1",
                "checkpoint": "vad-carla-tiny-fp16.plan",
                "transport_profile": "local_cuda_ipc",
            })
            time.sleep(0.65)
            self.assertEqual(_http_req("POST", f"{base}/api/v1/dbw/stage", {"target": "STANDBY"})[0], 200)
            self.assertEqual(_http_req("POST", f"{base}/api/v1/dbw/stage", {"target": "ENGAGED", "confirm_token": "HOLD_CONFIRMED"})[0], 200)
            self.assertEqual(_http_req("POST", f"{base}/api/v1/dbw/mode", {"mode": "AUTO"})[0], 200)

            code_m, _, _ = _http_req("POST", f"{base}/api/v1/system/mode", {"mode": "ros2"})
            self.assertEqual(code_m, 409)
            code_b, _, _ = _http_req("POST", f"{base}/api/v1/system/build", {"packages": ["e2e_recorder"]})
            self.assertEqual(code_b, 409)
            code_s, _, _ = _http_req("POST", f"{base}/api/v1/system/processes/e2e_safety_supervisor/stop")
            self.assertEqual(code_s, 409)

            # Reset via E-Stop -> check real subprocess lifecycle helper
            _http_req("POST", f"{base}/api/v1/dbw/estop", {"source": "test"})
            pm = app.state.runtime.proc_mgr
            orig_build_cmd = pm.build_command
            pm.build_command = lambda _pid, _p=None: [sys.executable, "-c", "import time; print('HELLO_PROC', flush=True); time.sleep(0.5)"]
            try:
                started = pm.start_process("platform_tf")
                self.assertEqual(started["state"], "RUNNING")
                self.assertIsNotNone(started["pid"])
                time.sleep(0.2)
                logs = pm.get_process_logs("platform_tf")
                self.assertTrue(any("HELLO_PROC" in l for l in logs))
                stopped = pm.stop_process("platform_tf")
                self.assertEqual(stopped["state"], "STOPPED")
            finally:
                pm.build_command = orig_build_cmd
        finally:
            server.should_exit = True
            thread.join(timeout=3.0)
            shutil.rmtree(tmp_dir, ignore_errors=True)


class TestSensorConfigAndRos2Wiring(unittest.TestCase):
    def test_repo_sensors_yaml_and_hub_slot_alignment(self) -> None:
        from e2e_orchestrator.process_manager import ProcessManager
        from e2e_orchestrator.sensor_config import load_sensor_config

        yaml_path = Path(__file__).resolve().parent.parent.parent / "e2e_bringup" / "config" / "sensors.yaml"
        self.assertTrue(yaml_path.is_file())
        cfg = load_sensor_config(str(yaml_path))
        self.assertEqual(cfg.profile_name, "pacifica_vehicle_v1")
        self.assertEqual(cfg.viewport["default_layout"], "split-side")
        self.assertEqual(
            set(cfg.enabled_ids()),
            {"cam_front", "cam_fl", "lidar_main", "radar_front", "imu_raw", "gnss_rx", "vehicle_can"},
        )
        self.assertIn("Wide", cfg.sensor_by_id("cam_front")["label"])
        self.assertIn("Tele", cfg.sensor_by_id("cam_fl")["label"])
        self.assertEqual(cfg.sensor_by_id("radar_front")["topic"], "/radar_1/radar_tracks")
        self.assertEqual(cfg.sensor_by_id("vehicle_can")["process_id"], "pacmod3_dbw")

        cam_topics, info_topics = cfg.camera_topics_for_hub()
        self.assertEqual(cam_topics, ["/camera0/image_raw", "", "/camera1/image_raw"])
        self.assertEqual(info_topics, ["/camera0/camera_info", "", "/camera1/camera_info"])

        pm = ProcessManager(bag_dir="/tmp/e2e_test_bags", sensor_config=cfg)
        import shlex
        raw_hub = pm._raw_ros_command("e2e_sensor_hub", pm.processes["e2e_sensor_hub"].params)
        hub_tokens = shlex.split(raw_hub)
        self.assertIn(
            "camera_topics:=['/camera0/image_raw','','/camera1/image_raw']",
            hub_tokens,
        )
        self.assertIn(
            "camera_info_topics:=['/camera0/camera_info','','/camera1/camera_info']",
            hub_tokens,
        )
        self.assertIn("radar_topic:=/radar_1/radar_tracks", hub_tokens)
        hub_cmd_list = pm.build_command("e2e_sensor_hub")
        self.assertEqual(hub_cmd_list[:2], ["bash", "-c"])
        hub_cmd = hub_cmd_list[2]
        self.assertIn("RMW_IMPLEMENTATION=rmw_cyclonedds_cpp", hub_cmd)
        self.assertIn("GENICAM_GENTL64_PATH=/home/dev/Downloads/VimbaX_2025-1/cti", hub_cmd)
        self.assertNotIn("Vimba_6_0", hub_cmd)

    def test_direct_sensor_stats_fps_and_timeout(self) -> None:
        from e2e_orchestrator.ros_bridge import Ros2Bridge

        bridge = Ros2Bridge()
        for i in range(11):
            bridge._record_topic_hit("cam_front", ts=100.0 + i * 0.1)
        stats = bridge.direct_sensor_stats(window_s=2.5, now=101.05)
        self.assertIn("cam_front", stats)
        self.assertAlmostEqual(stats["cam_front"]["fps"], 10.0, delta=0.5)
        self.assertEqual(stats["cam_front"]["valid"], 1.0)
        # After timeout window elapses, FPS resets to 0.
        stale = bridge.direct_sensor_stats(window_s=2.5, now=105.0)
        self.assertEqual(stale["cam_front"]["fps"], 0.0)
        self.assertEqual(stale["cam_front"]["valid"], 0.0)

    def test_pacmod_callbacks_and_shift_enum(self) -> None:
        from types import SimpleNamespace
        from e2e_orchestrator.ros_bridge import Ros2Bridge, pacmod_shift_to_ui_gear

        self.assertEqual(pacmod_shift_to_ui_gear(0), 4)  # P
        self.assertEqual(pacmod_shift_to_ui_gear(1), 3)  # R
        self.assertEqual(pacmod_shift_to_ui_gear(2), 1)  # N
        self.assertEqual(pacmod_shift_to_ui_gear(3), 2)  # D
        self.assertEqual(pacmod_shift_to_ui_gear(4), 2)  # L -> D
        self.assertEqual(pacmod_shift_to_ui_gear(9), 0)

        bridge = Ros2Bridge()
        bridge._on_pacmod_steer(SimpleNamespace(output=-0.35))
        bridge._on_pacmod_brake(SimpleNamespace(output=0.42))
        bridge._on_pacmod_accel(SimpleNamespace(output=0.18))
        bridge._on_pacmod_speed(SimpleNamespace(vehicle_speed=6.5))
        bridge._on_pacmod_shift(SimpleNamespace(output=3))
        bridge._on_pacmod_global(SimpleNamespace(override_active=True))
        snap = bridge.snapshot_state()
        self.assertAlmostEqual(snap["steer_rad"], -0.35, places=4)
        self.assertAlmostEqual(snap["brake_pct"], 42.0, places=2)
        self.assertAlmostEqual(snap["throttle_pct"], 18.0, places=2)
        self.assertAlmostEqual(snap["can_vx"], 6.5, places=3)
        self.assertEqual(snap["can_gear"], 2)
        self.assertTrue(snap["can_override"])
        self.assertTrue(bridge.node_liveness()["vehicle_can"])

    def test_sensor_config_api_and_ros2_driver_wiring(self) -> None:
        tmp_dir = tempfile.mkdtemp(prefix="e2e_cfg_test_")
        port = _find_free_port()
        base = f"http://127.0.0.1:{port}"
        src_yaml = Path(__file__).resolve().parent.parent.parent / "e2e_bringup" / "config" / "sensors.yaml"
        tmp_yaml = Path(tmp_dir) / "sensors.yaml"
        shutil.copy2(src_yaml, tmp_yaml)

        app = create_app(
            agent_url="http://127.0.0.1:18499",
            bag_dir=tmp_dir,
            enable_bg_loop=False,
            mode="hil",
            sensor_config=str(tmp_yaml),
        )
        import uvicorn
        config = uvicorn.Config(app, host="127.0.0.1", port=port, ws="wsproto", log_level="warning")
        server = uvicorn.Server(config)
        thread = threading.Thread(target=server.run, daemon=True)
        thread.start()
        try:
            for _ in range(40):
                try:
                    if _http_req("GET", f"{base}/api/v1/sensors")[0] == 200:
                        break
                except Exception:
                    time.sleep(0.05)

            code, sensors, _ = _http_req("GET", f"{base}/api/v1/sensors")
            self.assertEqual(code, 200)
            self.assertEqual(len(sensors["sensors"]), 7)
            self.assertEqual(sensors["profile_name"], "pacifica_vehicle_v1")
            self.assertEqual(sensors["viewport"]["default_layout"], "split-side")

            # Disable cam_fl and change default_layout via PUT /api/v1/sensors/config
            code, upd, _ = _http_req("PUT", f"{base}/api/v1/sensors/config", {
                "viewport": {"default_layout": "cam"},
                "sensors": {"cam_fl": {"enabled": False}},
                "save": True,
            })
            self.assertEqual(code, 200)
            self.assertEqual(len(upd["sensors"]["sensors"]), 6)
            self.assertEqual(upd["config"]["viewport"]["default_layout"], "cam")

            # Reload from disk preserves saved edit
            code, rel, _ = _http_req("POST", f"{base}/api/v1/sensors/config/reload")
            self.assertEqual(code, 200)
            self.assertEqual(len(rel["sensors"]["sensors"]), 6)
            self.assertEqual(rel["config"]["viewport"]["default_layout"], "cam")

            # Test ROS 2 mode Sensor Matrix <-> ProcessManager refcounting (mocked subprocess calls)
            rt = app.state.runtime
            rt.mode = "ros2"
            rt.dag.set_all_sensors_state(False)
            rt.dag.sync_live_sensor_state("local_odom", state="STOPPED", driver_running=False)
            rt.dag.sync_live_sensor_state("e2e_sensor_hub", state="STOPPED", driver_running=False)

            calls = []
            pm = rt.proc_mgr
            orig_start, orig_stop, orig_restart = pm.start_process, pm.stop_process, pm.restart_process

            def fake_start(pid, params=None):
                calls.append(("start", pid))
                pm.processes[pid].state = "RUNNING"
                return pm.processes[pid].to_dict()

            def fake_stop(pid, grace_s=3.0):
                calls.append(("stop", pid))
                pm.processes[pid].state = "STOPPED"
                return pm.processes[pid].to_dict()

            def fake_restart(pid, params=None):
                calls.append(("restart", pid))
                pm.processes[pid].state = "RUNNING"
                return pm.processes[pid].to_dict()

            pm.start_process = fake_start
            pm.stop_process = fake_stop
            pm.restart_process = fake_restart
            try:
                # Start imu_raw and gnss_rx (both backed by novatel_oem7)
                self.assertEqual(_http_req("PATCH", f"{base}/api/v1/sensors/imu_raw", {"hub_enabled": True, "driver_running": True})[0], 200)
                self.assertEqual(_http_req("PATCH", f"{base}/api/v1/sensors/gnss_rx", {"hub_enabled": True, "driver_running": True})[0], 200)
                self.assertIn(("start", "novatel_oem7"), calls)

                # Stop only imu_raw -> gnss_rx still active, so novatel_oem7 MUST NOT stop yet
                calls.clear()
                self.assertEqual(_http_req("PATCH", f"{base}/api/v1/sensors/imu_raw", {"hub_enabled": False, "driver_running": False})[0], 200)
                self.assertNotIn(("stop", "novatel_oem7"), calls)

                # Stop gnss_rx too -> novatel_oem7 now stops
                self.assertEqual(_http_req("PATCH", f"{base}/api/v1/sensors/gnss_rx", {"hub_enabled": False, "driver_running": False})[0], 200)
                self.assertIn(("stop", "novatel_oem7"), calls)

                # Restart cam_front triggers restart of vimbax_camera0
                calls.clear()
                self.assertEqual(_http_req("POST", f"{base}/api/v1/units/cam_front/restart")[0], 200)
                self.assertEqual(calls, [("restart", "vimbax_camera0")])

                # Preset lidar_imu reconciles velodyne_vlp32c & novatel_oem7 ON, vimbax_camera0 OFF
                calls.clear()
                self.assertEqual(_http_req("POST", f"{base}/api/v1/sensors/preset/lidar_imu")[0], 200)
                self.assertIn(("start", "velodyne_vlp32c"), calls)
                self.assertIn(("start", "novatel_oem7"), calls)
                self.assertIn(("stop", "vimbax_camera0"), calls)

                # vehicle_can starts and stops pacmod3_dbw
                calls.clear()
                self.assertEqual(_http_req("PATCH", f"{base}/api/v1/sensors/vehicle_can", {"hub_enabled": True, "driver_running": True})[0], 200)
                self.assertEqual(calls, [("start", "pacmod3_dbw")])
                calls.clear()
                self.assertEqual(_http_req("PATCH", f"{base}/api/v1/sensors/vehicle_can", {"hub_enabled": False, "driver_running": False})[0], 200)
                self.assertEqual(calls, [("stop", "pacmod3_dbw")])
            finally:
                pm.start_process, pm.stop_process, pm.restart_process = orig_start, orig_stop, orig_restart
        finally:
            server.should_exit = True
            thread.join(timeout=3.0)
            shutil.rmtree(tmp_dir, ignore_errors=True)

    def test_recorder_custom_topics_and_no_silent_hil_fallback(self) -> None:
        tmp_dir = tempfile.mkdtemp(prefix="e2e_rec_api_test_")
        port = _find_free_port()
        base = f"http://127.0.0.1:{port}"
        app = create_app(
            agent_url="http://127.0.0.1:18499",
            bag_dir=tmp_dir,
            enable_bg_loop=False,
            mode="hil",
        )
        import uvicorn
        config = uvicorn.Config(app, host="127.0.0.1", port=port, ws="wsproto", log_level="warning")
        server = uvicorn.Server(config)
        thread = threading.Thread(target=server.run, daemon=True)
        thread.start()
        try:
            for _ in range(40):
                try:
                    if _http_req("GET", f"{base}/api/v1/recorder/status")[0] == 200:
                        break
                except Exception:
                    time.sleep(0.05)

            # Catalog & manual PUT selection
            code, cat, _ = _http_req("GET", f"{base}/api/v1/recorder/topics")
            self.assertEqual(code, 200)
            self.assertIn("Camera", cat["categories"])
            self.assertIn("Vehicle CAN (PACMod3)", cat["categories"])

            code, upd, _ = _http_req("PUT", f"{base}/api/v1/recorder/topics", {
                "topics": ["/camera0/image_raw/compressed", "/pacmod/steering_rpt", "/camera0/image_raw/compressed"],
            })
            self.assertEqual(code, 200)
            self.assertEqual(upd["custom_topics"], ["/camera0/image_raw/compressed", "/pacmod/steering_rpt"])

            # Switch runtime to ROS 2 mode with a fake bridge (recorder offline -> MUST return 503, never HIL fake!)
            rt = app.state.runtime
            rt.mode = "ros2"
            sent_cmds = []

            class FakeBridge:
                def __init__(self, online: bool):
                    self.online = online
                def node_liveness(self):
                    return {"recorder": self.online, "sensor_hub": False, "odom": False, "supervisor": False, "vehicle_can": False}
                def list_ros_topics(self):
                    return [{"topic": "/camera0/image_raw/compressed", "msg_type": "sensor_msgs/msg/CompressedImage"}]
                def send_recorder_command(self, payload):
                    sent_cmds.append(payload)
                    return True
                def snapshot_state(self):
                    return {
                        "recorder": {
                            "mode": "MANUAL",
                            "profile": "training_full",
                            "recording": True,
                            "disk_health": "OK",
                            "disk_free_gb": 120.0,
                            "write_rate_mb_s": 14.5,
                            "ring_duration_s": 12.0,
                            "ring_fill_pct": 40.0,
                            "ring_bytes": 1000,
                            "pending_clips": 0,
                            "total_messages_written": 42,
                            "total_bytes_written": 8192,
                            "active_continuous_path": "/tmp/test.mcap",
                            "last_continuous_path": "/tmp/test.mcap",
                            "custom_topics": ["/camera0/image_raw/compressed", "/pacmod/steering_rpt"],
                            "subscribed_topics": ["/camera0/image_raw/compressed", "/pacmod/steering_rpt"],
                            "clips": [{"seq": 1, "reason": "bm", "path": "/tmp/bm.mcap", "byte_size": 2048, "tags": []}],
                        }
                    }

            fb = FakeBridge(online=False)
            rt.ros_bridge = fb
            orig_start = rt.proc_mgr.start_process
            rt.proc_mgr.start_process = lambda _pid, _params=None: {"id": _pid, "state": "FAILED"}
            try:
                # Status honestly reports standby offline
                code, st_off, _ = _http_req("GET", f"{base}/api/v1/recorder/status")
                self.assertEqual(code, 200)
                self.assertFalse(st_off["recorder_online"])
                self.assertEqual(st_off["backend"], "ros2")

                # Start fails with 503 instead of silently recording fake HIL data!
                code, err, _ = _http_req("POST", f"{base}/api/v1/recorder/start", {"mode": "MANUAL", "profile": "custom"})
                self.assertEqual(code, 503)
                self.assertEqual(err["error"], "RECORDER_OFFLINE")

                # Online recorder accepts custom topics and returns normalized UI-compatible status
                fb.online = True
                code, st_on, _ = _http_req("POST", f"{base}/api/v1/recorder/start", {"mode": "MANUAL", "profile": "custom"})
                self.assertEqual(code, 200)
                self.assertEqual(st_on["backend"], "ros2")
                self.assertEqual(st_on["profile"], "custom")
                self.assertAlmostEqual(st_on["write_mbps"], 14.5)
                self.assertAlmostEqual(st_on["free_gb"], 120.0)
                self.assertEqual(st_on["disk_level"], "OK")
                self.assertEqual(st_on["ring_window_s"], 30.0)
                self.assertEqual(st_on["recent_clips"][0]["size_bytes"], 2048)
                self.assertEqual(sent_cmds[-1]["cmd"], "start")
                self.assertEqual(sent_cmds[-1]["topics"], ["/camera0/image_raw/compressed", "/pacmod/steering_rpt"])
            finally:
                rt.proc_mgr.start_process = orig_start
                rt.ros_bridge = None
        finally:
            server.should_exit = True
            thread.join(timeout=3.0)
            shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
