"""Unit and end-to-end integration tests for e2e_agentd."""

from __future__ import annotations

import json
import os
from pathlib import Path
import socket
import struct
import sys
import threading
import time
import unittest
import urllib.request

PKG_ROOT = Path(__file__).resolve().parent.parent
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import uvicorn
from wsproto import WSConnection
from wsproto.connection import ConnectionType
from wsproto.events import AcceptConnection, CloseConnection, Request, TextMessage

from e2e_agentd import proto, yaml_lite
from e2e_agentd.server import create_app


def _find_free_port(sock_type: int = socket.SOCK_STREAM) -> int:
    with socket.socket(socket.AF_INET, sock_type) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _http_json(url: str, method: str = "GET", body: dict | None = None) -> tuple[int, dict]:
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if body is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=5.0) as resp:
        return resp.status, json.loads(resp.read().decode("utf-8"))


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Socket closed early")
        buf.extend(chunk)
    return bytes(buf)


def _ws_read_text_messages(host: str, port: int, target: str, timeout_s: float = 2.0) -> list[str]:
    messages: list[str] = []
    with socket.create_connection((host, port), timeout=timeout_s) as sock:
        sock.settimeout(0.5)
        ws = WSConnection(ConnectionType.CLIENT)
        sock.sendall(ws.send(Request(host=f"{host}:{port}", target=target)))
        deadline = time.monotonic() + timeout_s
        accepted = False
        while time.monotonic() < deadline:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                if accepted and messages:
                    break
                continue
            if not data:
                break
            ws.receive_data(data)
            for event in ws.events():
                if isinstance(event, AcceptConnection):
                    accepted = True
                elif isinstance(event, TextMessage):
                    messages.append(event.data)
                elif isinstance(event, CloseConnection):
                    return messages
            if accepted and any("Warmup complete" in m for m in messages):
                break
    return messages


def _make_ego_tlv(vx: float, yaw_rate: float) -> bytes:
    T = [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ]
    twist = [vx, 0.0, 0.0, 0.0, 0.0, yaw_rate]
    accel = [0.0, 0.0, 0.0]
    goal = [0.0, 0.0, 0.0]
    return struct.pack("<16f6f3f3fHH", *T, *twist, *accel, *goal, 0, 0)


class TestYamlLiteAndProto(unittest.TestCase):
    def test_parse_sample_manifests(self) -> None:
        vad = yaml_lite.load_file(PKG_ROOT / "models/vad_carla_tiny_v1/model.yaml")
        self.assertEqual(vad["id"], "vad_carla_tiny_v1")
        self.assertEqual(vad["runtime"], "tensorrt_cpp")
        self.assertEqual(vad["modalities"]["required"]["cameras"]["count"], 6)
        self.assertEqual(
            vad["modalities"]["required"]["cameras"]["order"],
            ["FRONT", "BACK", "FRONT_LEFT", "BACK_LEFT", "FRONT_RIGHT", "BACK_RIGHT"],
        )
        self.assertIsNone(vad["execution"]["runtime_args"]["vla_backbone_hz"])
        self.assertFalse(vad["execution"]["runtime_args"]["use_cuda_graph"])
        self.assertEqual(vad["transport"]["lease_ttl_ms"], 300)

        vla = yaml_lite.load_file(PKG_ROOT / "models/vla_async_demo_v1/model.yaml")
        self.assertEqual(vla["runtime"], "vla_async")
        self.assertAlmostEqual(vla["execution"]["runtime_args"]["vla_backbone_hz"], 3.0)
        self.assertTrue(vla["outputs"]["trajectory"]["includes_t0"])

    def test_binary_codec_sizes_and_roundtrip(self) -> None:
        ego = _make_ego_tlv(7.5, 0.05)
        frame = proto.LanFramePacket(
            frame_id=12,
            capture_timestamp_ns=123456789,
            stream_enabled_mask=0x3F,
            modality_valid_mask=0x3F,
            nav_command=3,
            tlvs=[(proto.TLV_EGO_STATE, ego)],
        )
        raw = frame.encode()
        self.assertEqual(struct.unpack_from("<I", raw, 0)[0], proto.MAGIC_FRAME)
        dec = proto.LanFramePacket.decode(raw)
        self.assertEqual(dec.capture_timestamp_ns, 123456789)
        vx, wz = dec.parse_ego_vx_yaw_rate()
        self.assertAlmostEqual(vx, 7.5, places=4)
        self.assertAlmostEqual(wz, 0.05, places=4)

        bad = bytearray(raw)
        bad[-1] ^= 0x01
        with self.assertRaises(ValueError):
            proto.LanFramePacket.decode(bytes(bad))

        traj = proto.TrajectoryResponsePacket(
            capture_timestamp_ns=999,
            frame_id=1,
            session_id_hash=proto.fnv1a_64("abc"),
            infer_ms=11.25,
            backbone_age_ms=80.0,
            points=[proto.Waypoint2D(1.0, 2.0, 0.3, 4.0, 0.5, 0.5)],
        )
        tdec = proto.TrajectoryResponsePacket.decode(traj.encode())
        self.assertEqual(tdec.capture_timestamp_ns, 999)
        self.assertEqual(len(tdec.points), 1)
        self.assertAlmostEqual(tdec.points[0].vx, 4.0, places=4)

        lease = proto.LeasePacket(is_ack=1, seq=5, host_monotonic_ns=777, lease_ttl_ms=300, session_id_hash=123)
        lraw = lease.encode()
        self.assertEqual(len(lraw), 36)
        ldec = proto.LeasePacket.decode(lraw)
        self.assertEqual(ldec.seq, 5)
        self.assertEqual(ldec.is_ack, 1)


class TestAgentdLiveServer(unittest.TestCase):
    def setUp(self) -> None:
        self.http_port = _find_free_port(socket.SOCK_STREAM)
        self.data_port = _find_free_port(socket.SOCK_STREAM)
        self.disc_port = _find_free_port(socket.SOCK_DGRAM)
        app = create_app(
            models_dir=PKG_ROOT / "models",
            http_port=self.http_port,
            data_port=self.data_port,
            discovery_port=self.disc_port,
            bind_host="127.0.0.1",
            enable_background_servers=True,
        )
        config = uvicorn.Config(
            app,
            host="127.0.0.1",
            port=self.http_port,
            ws="wsproto",
            log_level="error",
        )
        self.server = uvicorn.Server(config)
        self.thread = threading.Thread(target=self.server.run, daemon=True)
        self.thread.start()
        self.base_url = f"http://127.0.0.1:{self.http_port}"

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            try:
                code, _ = _http_json(f"{self.base_url}/device/status")
                if code == 200:
                    return
            except Exception:
                time.sleep(0.05)
        self.fail("e2e_agentd server did not start in time")

    def tearDown(self) -> None:
        self.server.should_exit = True
        self.thread.join(timeout=5.0)

    def test_udp_discovery_and_lifecycle_and_lease_kill(self) -> None:
        # 1. UDP E2E_DISCOVER responder.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.settimeout(2.0)
            udp.sendto(b"E2E_DISCOVER", ("127.0.0.1", self.disc_port))
            data, _ = udp.recvfrom(4096)
        disc = json.loads(data.decode("utf-8"))
        self.assertEqual(disc["http_port"], self.http_port)
        self.assertEqual(disc["data_port"], self.data_port)
        self.assertIn("gpu_name", disc)
        self.assertIn("vram_total_mb", disc)

        # 2. Models & preflight.
        _, models_resp = _http_json(f"{self.base_url}/models")
        ids = {m["id"] for m in models_resp["models"]}
        self.assertIn("vad_carla_tiny_v1", ids)
        self.assertIn("vla_async_demo_v1", ids)

        _, pre = _http_json(
            f"{self.base_url}/session/preflight",
            method="POST",
            body={"model_id": "vla_async_demo_v1", "active_modalities": ["cameras", "ego_state"]},
        )
        self.assertTrue(pre["ok"])

        # 3. SpinUp real subprocess worker (vla_async_demo_v1) + 3-frame WarmUp -> HEALTHY.
        _, sess = _http_json(
            f"{self.base_url}/session/spinup",
            method="POST",
            body={
                "model_id": "vla_async_demo_v1",
                "use_mock_worker": True,
                "lease_ttl_ms": 300,
            },
        )
        sid = sess["session_id"]
        pid = sess["pid"]
        self.assertEqual(sess["state"], "WARMING_UP")
        self.assertIsNotNone(pid)

        _, warm = _http_json(
            f"{self.base_url}/session/warmup",
            method="POST",
            body={"session_id": sid, "num_iters": 3},
        )
        self.assertTrue(warm["ready"])
        self.assertEqual(warm["state"], "HEALTHY")
        self.assertEqual(len(warm["latencies_ms"]), 3)

        # 4. WS /ws/logs/{session_id} returns initial tail including warmup lines.
        logs = _ws_read_text_messages("127.0.0.1", self.http_port, f"/ws/logs/{sid}")
        self.assertGreaterEqual(len(logs), 2)
        joined = "\n".join(logs)
        self.assertIn("Spawned pid=", joined)
        self.assertIn("Warmup complete", joined)

        # 5. Live TCP_NODELAY binary E2EL + E2EF -> E2ET echoing capture_timestamp_ns verbatim!
        sess_hash = int(sess["session_id_hash"])
        with socket.create_connection(("127.0.0.1", self.data_port), timeout=2.0) as tcp:
            tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            tcp.settimeout(2.0)

            ping = proto.LeasePacket(
                is_ack=0,
                seq=1,
                host_monotonic_ns=time.monotonic_ns(),
                lease_ttl_ms=300,
                session_id_hash=sess_hash,
            )
            tcp.sendall(ping.encode())
            ack_raw = _recv_exact(tcp, proto.LEASE_PACKET_SIZE)
            ack = proto.LeasePacket.decode(ack_raw)
            self.assertEqual(ack.is_ack, 1)
            self.assertEqual(ack.seq, 1)

            cap_ts = 123456789000123
            frame = proto.LanFramePacket(
                frame_id=42,
                capture_timestamp_ns=cap_ts,
                nav_command=3,
                tlvs=[(proto.TLV_EGO_STATE, _make_ego_tlv(8.0, 0.0))],
            )
            tcp.sendall(frame.encode())
            hdr = _recv_exact(tcp, proto.TRAJ_HEADER_SIZE)
            count = struct.unpack_from("<H", hdr, 6)[0]
            rest = _recv_exact(tcp, count * proto.WAYPOINT_SIZE + 4)
            tresp = proto.TrajectoryResponsePacket.decode(hdr + rest)
            self.assertEqual(tresp.capture_timestamp_ns, cap_ts)
            self.assertEqual(tresp.frame_id, 42)
            self.assertGreater(len(tresp.points), 2)
            self.assertAlmostEqual(tresp.points[0].vx, 8.0, places=2)

            # 6. Fault injection: drop_lease=True -> no ACK and worker auto-killed after 300ms!
            _, flt = _http_json(
                f"{self.base_url}/debug/fault",
                method="POST",
                body={"drop_lease": True},
            )
            self.assertTrue(flt["drop_lease"])

            time.sleep(0.55)
            # Confirm worker process was killed by lease watchdog.
            alive = True
            try:
                os.kill(pid, 0)
            except ProcessLookupError:
                alive = False
            self.assertFalse(alive, "Worker process should have been auto-killed on lease expiry")

            _, st = _http_json(f"{self.base_url}/device/status")
            self.assertEqual(st["state"], "IDLE")

        # 7. Clear fault and verify clean stop endpoint on a new session.
        _http_json(f"{self.base_url}/debug/fault", method="POST", body={"drop_lease": False})
        _, sess2 = _http_json(
            f"{self.base_url}/session/spinup",
            method="POST",
            body={"model_id": "vad_carla_tiny_v1", "use_mock_worker": True},
        )
        _, stop_resp = _http_json(
            f"{self.base_url}/session/stop",
            method="POST",
            body={"session_id": sess2["session_id"], "reason": "test_done"},
        )
        self.assertTrue(stop_resp["stopped"])
        self.assertEqual(stop_resp["state"], "IDLE")


if __name__ == "__main__":
    unittest.main()
