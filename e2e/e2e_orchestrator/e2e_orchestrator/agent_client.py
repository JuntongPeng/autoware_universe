"""LAN e2e-agentd discovery, HTTP control client, and TCP_NODELAY E2EF/E2ET/E2EL binary client.

Wire layout matches e2e/e2e_proto/include/e2e_proto/e2e_proto.hpp byte-for-byte.
Uses only Python stdlib (urllib.request, socket, asyncio, struct, zlib, json) — no httpx/websockets/yaml.
"""

from __future__ import annotations

import asyncio
from dataclasses import dataclass, field
import json
import math
import socket
import struct
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple
import urllib.error
import urllib.request
import zlib

# Canonical constants from e2e_proto.hpp
MAGIC_FRAME = 0x45324546  # "E2EF"
MAGIC_TRAJ = 0x45324554   # "E2ET"
MAGIC_LEASE = 0x4532454C  # "E2EL"
PROTO_VERSION = 1

TLV_EGO_STATE = 0x01
TLV_CAM_BASE = 0x10

_FRAME_HDR = struct.Struct("<IHHIQQIIIBBHQ12s")  # 64 B
_TLV_HDR = struct.Struct("<BBHI")                 # 8 B
_TRAJ_HDR = struct.Struct("<IHHQQQffI")           # 44 B
_WAYPOINT = struct.Struct("<ffffff")              # 24 B
_LEASE_PKT = struct.Struct("<IHBBIQIQI")          # 36 B (includes CRC32)
_CRC = struct.Struct("<I")

assert _FRAME_HDR.size == 64
assert _TLV_HDR.size == 8
assert _TRAJ_HDR.size == 44
assert _WAYPOINT.size == 24
assert _LEASE_PKT.size == 36

TRANSPORT_PROFILE_IDS = {
    "local_shm_ipc": 0,
    "LOCAL_SHM_IPC": 0,
    "local_cuda_ipc": 1,
    "LOCAL_CUDA_IPC": 1,
    "local_shm_cuda_ipc": 1,
    "lan_nvjpeg_q90": 2,
    "LAN_NVJPEG_Q90": 2,
    "nvjpeg_q90_full": 2,
    "lan_nvjpeg_q95": 3,
    "LAN_NVJPEG_Q95": 3,
    "10gbe_lossless": 3,
    "lan_nvjpeg_q80_half": 4,
    "LAN_NVJPEG_Q80_HALF": 4,
    "nvjpeg_q80_half": 4,
    "1gbe_safe": 4,
    "lan_raw_resized": 5,
    "LAN_RAW_RESIZED": 5,
}

# Sample local GPU fallback manifests so local-gpu0 is always usable in standalone/HIL mode
LOCAL_MODELS: List[Dict[str, object]] = [
    {
        "model_id": "vad_carla_tiny_v1",
        "name": "VAD Carla Tiny (6-Cam)",
        "runtime": "tensorrt_cpp",
        "checkpoints": ["vad-carla-tiny-fp16.plan", "vad-carla-tiny-fp32.plan"],
        "required_modalities": ["cam_front", "cam_back", "cam_fl", "cam_bl", "cam_fr", "cam_br", "imu_raw", "local_odom"],
        "optional_modalities": ["lidar_main", "radar_front", "gnss_rx"],
        "required_mask": 0x3F | (1 << 16) | (1 << 17),
        "optional_mask": (1 << 8) | (1 << 12) | (1 << 18),
        "image_size": [1600, 900],
        "horizon_s": 3.0,
        "dt_s": 0.5,
        "vram_mb": 4200,
        "age_budget_ms": 500,
        "default_transport": "local_cuda_ipc",
    },
    {
        "model_id": "vla_async_demo_v1",
        "name": "VLA Async Demo (Multi-Modal)",
        "runtime": "vla_async",
        "checkpoints": ["vla-async-demo-q4.safetensors", "vla-async-demo-bf16.safetensors"],
        "required_modalities": ["cam_front", "imu_raw", "local_odom"],
        "optional_modalities": ["cam_fl", "cam_fr", "lidar_main", "radar_front", "gnss_rx"],
        "required_mask": (1 << 0) | (1 << 16) | (1 << 17),
        "optional_mask": (1 << 2) | (1 << 4) | (1 << 8) | (1 << 12) | (1 << 18),
        "image_size": [1280, 720],
        "horizon_s": 3.0,
        "dt_s": 0.25,
        "vram_mb": 9800,
        "age_budget_ms": 750,
        "default_transport": "local_cuda_ipc",
    },
]


def fnv1a_64(text: str) -> int:
    h = 14695981039346656037
    for b in text.encode("utf-8"):
        h ^= b
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


def encode_ego_tlv(
    x: float,
    y: float,
    yaw: float,
    vx: float,
    ax: float,
    yaw_rate: float,
) -> bytes:
    c, s = math.cos(yaw), math.sin(yaw)
    t_mat = (c, -s, 0.0, x, s, c, 0.0, y, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    twist = (vx, 0.0, 0.0, 0.0, 0.0, yaw_rate)
    accel = (ax, 0.0, 0.0)
    goal = (x + 25.0 * c, y + 25.0 * s, 0.0)
    return struct.pack("<28fHH", *t_mat, *twist, *accel, *goal, 0, 0)


def encode_lan_frame_packet(
    frame_id: int,
    capture_timestamp_ns: int,
    stream_enabled_mask: int,
    modality_valid_mask: int,
    transport_profile: int,
    tlvs: List[Tuple[int, bytes]],
    nav_command: int = 3,
    calib_epoch: int = 1,
) -> bytes:
    payload = bytearray()
    for t_type, t_data in tlvs:
        payload.extend(_TLV_HDR.pack(t_type & 0xFF, 0, 0, len(t_data)))
        payload.extend(t_data)
    pub_ns = time.monotonic_ns()
    hdr = _FRAME_HDR.pack(
        MAGIC_FRAME,
        PROTO_VERSION,
        0,
        len(payload),
        frame_id & 0xFFFFFFFFFFFFFFFF,
        capture_timestamp_ns & 0xFFFFFFFFFFFFFFFF,
        calib_epoch & 0xFFFFFFFF,
        stream_enabled_mask & 0xFFFFFFFF,
        modality_valid_mask & 0xFFFFFFFF,
        nav_command & 0xFF,
        transport_profile & 0xFF,
        len(tlvs) & 0xFFFF,
        pub_ns & 0xFFFFFFFFFFFFFFFF,
        b"\x00" * 12,
    )
    body = hdr + bytes(payload)
    crc = zlib.crc32(body) & 0xFFFFFFFF
    return body + _CRC.pack(crc)


def encode_lease_packet(seq: int, session_id_hash: int, is_ack: int = 0, ttl_ms: int = 300) -> bytes:
    host_ns = time.monotonic_ns()
    prefix = _LEASE_PKT.pack(
        MAGIC_LEASE,
        PROTO_VERSION,
        is_ack & 0xFF,
        0,
        seq & 0xFFFFFFFF,
        host_ns & 0xFFFFFFFFFFFFFFFF,
        ttl_ms & 0xFFFFFFFF,
        session_id_hash & 0xFFFFFFFFFFFFFFFF,
        0,
    )[:-4]
    crc = zlib.crc32(prefix) & 0xFFFFFFFF
    return prefix + _CRC.pack(crc)


def decode_lease_packet(raw: bytes) -> Optional[Dict[str, int]]:
    if len(raw) != _LEASE_PKT.size:
        return None
    magic, version, is_ack, flags, seq, host_ns, ttl_ms, sess_hash, expected_crc = _LEASE_PKT.unpack(raw)
    if magic != MAGIC_LEASE:
        return None
    actual_crc = zlib.crc32(raw[:-4]) & 0xFFFFFFFF
    if actual_crc != expected_crc:
        return None
    return {
        "version": version,
        "is_ack": is_ack,
        "flags": flags,
        "seq": seq,
        "host_monotonic_ns": host_ns,
        "lease_ttl_ms": ttl_ms,
        "session_id_hash": sess_hash,
    }


def decode_traj_packet(raw: bytes) -> Optional[Dict[str, object]]:
    if len(raw) < _TRAJ_HDR.size + 4:
        return None
    magic, version, count, cap_ns, frame_id, sess_hash, infer_ms, bb_age_ms, flags = _TRAJ_HDR.unpack_from(raw, 0)
    if magic != MAGIC_TRAJ:
        return None
    expected_len = _TRAJ_HDR.size + count * _WAYPOINT.size + 4
    if len(raw) != expected_len:
        return None
    expected_crc = _CRC.unpack_from(raw, len(raw) - 4)[0]
    actual_crc = zlib.crc32(raw[:-4]) & 0xFFFFFFFF
    if actual_crc != expected_crc:
        return None
    points = []
    off = _TRAJ_HDR.size
    for _ in range(count):
        x, y, yaw, vx, ax, t = _WAYPOINT.unpack_from(raw, off)
        points.append((x, y, yaw, vx, ax, t))
        off += _WAYPOINT.size
    return {
        "version": version,
        "capture_timestamp_ns": cap_ns,
        "frame_id": frame_id,
        "session_id_hash": sess_hash,
        "infer_ms": infer_ms,
        "backbone_age_ms": bb_age_ms,
        "flags": flags,
        "points": points,
    }


def _http_json(method: str, url: str, body: Optional[Dict[str, object]] = None, timeout: float = 4.0) -> Dict[str, object]:
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8")
        return json.loads(raw) if raw else {}


def _udp_discover(port: int = 8419, timeout_s: float = 0.25) -> List[Dict[str, object]]:
    found: List[Dict[str, object]] = []
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.settimeout(timeout_s)
        for target in ("127.0.0.1", "255.255.255.255"):
            try:
                sock.sendto(b"E2E_DISCOVER", (target, port))
            except OSError:
                pass
        deadline = time.monotonic() + timeout_s
        seen = set()
        while time.monotonic() < deadline:
            try:
                data, addr = sock.recvfrom(4096)
                obj = json.loads(data.decode("utf-8"))
                key = (obj.get("device_id"), addr[0], obj.get("http_port", 8420))
                if key not in seen:
                    seen.add(key)
                    obj.setdefault("host", addr[0])
                    found.append(obj)
            except (socket.timeout, OSError, json.JSONDecodeError):
                break
    finally:
        sock.close()
    return found


@dataclass
class ActiveSession:
    session_id: str
    device_id: str
    model_id: str
    checkpoint: str
    transport_profile: str
    is_remote: bool
    agent_http_url: str = ""
    agent_data_host: str = ""
    agent_data_port: int = 8421
    state: str = "STARTING"
    warmup_progress: float = 0.0
    warmup_p50_ms: float = 0.0
    warmup_p99_ms: float = 0.0
    age_budget_ms: float = 500.0
    started_at: float = field(default_factory=time.time)
    last_lease_ack_ns: int = 0
    lease_rtt_ms: float = 0.0
    lease_lost: bool = False
    infer_ms: float = 28.0
    lan_rtt_ms: float = 0.0
    frames_sent: int = 0
    trajs_received: int = 0
    last_error: str = ""
    session_id_hash: int = 0


class AgentClient:
    """Discovers LAN e2e-agentd hosts, runs Preflight/SpinUp/WarmUp, and maintains TCP_NODELAY data+lease loop."""

    def __init__(self, default_agent_url: str = "http://127.0.0.1:8420", discovery_port: int = 8419) -> None:
        self._lock = threading.RLock()
        self.default_agent_url = default_agent_url.rstrip("/")
        self.discovery_port = discovery_port
        self.static_devices: List[Dict[str, object]] = []
        self.active_session: Optional[ActiveSession] = None
        self._tcp_stop = threading.Event()
        self._tcp_thread: Optional[threading.Thread] = None
        self._drop_lease_sim: bool = False
        self._on_traj: Optional[Callable[[Dict[str, object], float], None]] = None
        self._on_lease_lost: Optional[Callable[[str], None]] = None
        self._ego_provider: Optional[Callable[[], Tuple[float, float, float, float, float, float, int, int]]] = None
        self._log_cb: Optional[Callable[[str], None]] = None

    def configure_callbacks(
        self,
        *,
        on_traj: Callable[[Dict[str, object], float], None],
        on_lease_lost: Callable[[str], None],
        ego_provider: Callable[[], Tuple[float, float, float, float, float, float, int, int]],
        log_cb: Callable[[str], None],
    ) -> None:
        self._on_traj = on_traj
        self._on_lease_lost = on_lease_lost
        self._ego_provider = ego_provider
        self._log_cb = log_cb

    def set_drop_lease_sim(self, drop: bool) -> None:
        with self._lock:
            self._drop_lease_sim = bool(drop)
            sess = self.active_session
            is_remote = sess.is_remote if sess else False
            agent_url = sess.agent_http_url if sess else self.default_agent_url
        if is_remote and agent_url:
            try:
                _http_json("POST", f"{agent_url}/debug/fault", {"drop_lease": bool(drop)}, timeout=1.5)
            except Exception:
                pass

    def add_static_device(self, host: str, port: int = 8420) -> Dict[str, object]:
        entry = {"host": host.strip(), "http_port": int(port), "url": f"http://{host.strip()}:{int(port)}"}
        with self._lock:
            if not any(d["url"] == entry["url"] for d in self.static_devices):
                self.static_devices.append(entry)
        return entry

    def _normalize_agent_model(self, m: Dict[str, object]) -> Dict[str, object]:
        mid = str(m.get("model_id") or m.get("id") or "unknown")
        mods = m.get("modalities") or {}
        req_dict = mods.get("required") if isinstance(mods, dict) else {}
        opt_dict = mods.get("optional") if isinstance(mods, dict) else {}
        req_keys = list(req_dict.keys()) if isinstance(req_dict, dict) else []
        opt_keys = list(opt_dict.keys()) if isinstance(opt_dict, dict) else []

        req_mask = 0
        opt_mask = 0
        cam_req = req_dict.get("cameras") if isinstance(req_dict, dict) else None
        if isinstance(cam_req, dict):
            cnt = int(cam_req.get("count", 6))
            req_mask |= 0x3F if cnt >= 6 else (1 << 0)
        if "ego_state" in req_keys:
            req_mask |= (1 << 17) | (1 << 16)  # local_odom requires imu_raw
        if "imu" in req_keys:
            req_mask |= (1 << 16)
        if "lidar" in req_keys:
            req_mask |= (1 << 8)
        if "radar" in req_keys:
            req_mask |= (1 << 12)
        if "imu" in opt_keys and not (req_mask & (1 << 16)):
            opt_mask |= (1 << 16)
        if "lidar" in opt_keys:
            opt_mask |= (1 << 8)
        if "radar" in opt_keys:
            opt_mask |= (1 << 12)
        if "gnss_goal" in opt_keys:
            opt_mask |= (1 << 18)

        transport = m.get("transport") if isinstance(m.get("transport"), dict) else {}
        out_traj = (m.get("outputs") or {}).get("trajectory", {}) if isinstance(m.get("outputs"), dict) else {}
        ckpt = str(m.get("artifact_entry") or f"{mid}.engine").split("/")[-1]
        return {
            "model_id": mid,
            "id": mid,
            "name": str(m.get("name") or mid),
            "runtime": str(m.get("runtime") or "tensorrt_cpp"),
            "checkpoints": [ckpt],
            "required_modalities": req_keys,
            "optional_modalities": opt_keys,
            "required_mask": req_mask,
            "optional_mask": opt_mask,
            "horizon_s": float(out_traj.get("horizon_s", 3.0)) if isinstance(out_traj, dict) else 3.0,
            "dt_s": float(out_traj.get("dt_s", 0.5)) if isinstance(out_traj, dict) else 0.5,
            "vram_mb": int(m.get("estimated_vram_mb") or m.get("vram_mb") or 4096),
            "age_budget_ms": int(transport.get("max_frame_age_ms", 500)) + 100 if isinstance(transport, dict) else 500,
            "default_transport": str(transport.get("preferred_lan", "lan_nvjpeg_q90")) if isinstance(transport, dict) else "lan_nvjpeg_q90",
            "raw": m,
        }

    def _mask_to_agent_modalities(self, mask: int) -> List[str]:
        out: List[str] = []
        if (mask & 0x3F) == 0x3F:
            out.append("cameras")
        if mask & (1 << 17):
            out.append("ego_state")
        if mask & (1 << 8):
            out.append("lidar")
        if mask & (1 << 12):
            out.append("radar")
        if mask & (1 << 16):
            out.append("imu")
        if mask & (1 << 18):
            out.append("gnss_goal")
        return out

    def _query_agent(self, base_url: str, fallback_host: str = "127.0.0.1") -> Optional[Dict[str, object]]:
        try:
            t0 = time.monotonic()
            st = _http_json("GET", f"{base_url}/device/status", timeout=0.6)
            rtt_ms = (time.monotonic() - t0) * 1000.0
            models_resp = _http_json("GET", f"{base_url}/models", timeout=0.6)
            raw_models = models_resp.get("models", []) if isinstance(models_resp, dict) else []
            models_list = [self._normalize_agent_model(m) for m in raw_models if isinstance(m, dict)]
            host = str(st.get("host") or fallback_host)
            data_port = int(st.get("data_port", 8421))
            ptp_ns = st.get("ptp_offset_ns")
            ptp_us = int(ptp_ns // 1000) if isinstance(ptp_ns, (int, float)) else int(st.get("ptp_offset_us", 0))
            return {
                "id": str(st.get("device_id", f"lan-{host}")),
                "kind": "lan",
                "host": host,
                "http_url": base_url,
                "data_port": data_port,
                "online": True,
                "link_mbps": int(st.get("link_mbps", 1000)),
                "rtt_ms": round(float(st.get("rtt_ms", rtt_ms)), 2),
                "ptp_offset_us": ptp_us,
                "gpu_name": str(st.get("gpu_name", "LAN Compute Node")),
                "vram_used_mb": int(st.get("vram_used_mb", 0)),
                "vram_total_mb": int(st.get("vram_total_mb", 24576)),
                "gpu_temp_c": int(float(st.get("gpu_temp_c", 45))),
                "lease_age_ms": round(self.lease_age_ms(), 1),
                "models": models_list,
            }
        except Exception:
            return None

    @staticmethod
    def _normalize_endpoint_key(url: str) -> str:
        hp = url.split("://", 1)[-1].split("/", 1)[0].strip().lower()
        if hp.startswith("localhost:"):
            hp = "127.0.0.1:" + hp.split(":", 1)[1]
        return hp

    def discover_devices(self) -> List[Dict[str, object]]:
        devices: List[Dict[str, object]] = [
            {
                "id": "local-gpu0",
                "kind": "local",
                "host": "127.0.0.1",
                "http_url": "",
                "data_port": 0,
                "online": True,
                "link_mbps": 0,
                "rtt_ms": 0.0,
                "ptp_offset_us": 0,
                "gpu_name": "Host ECU Local GPU (IPC/CUDA)",
                "vram_used_mb": 2150 if (self.active_session and not self.active_session.is_remote) else 420,
                "vram_total_mb": 16384,
                "gpu_temp_c": 48,
                "lease_age_ms": 0.0,
                "models": LOCAL_MODELS,
            }
        ]

        candidates: List[Tuple[str, str]] = []
        if self.default_agent_url:
            host = self.default_agent_url.split("://", 1)[-1].split(":", 1)[0]
            candidates.append((self.default_agent_url, host))
        for sd in list(self.static_devices):
            candidates.append((str(sd["url"]), str(sd["host"])))

        for disc in _udp_discover(self.discovery_port, timeout_s=0.15):
            host = str(disc.get("host", "127.0.0.1"))
            http_port = int(disc.get("http_port", 8420))
            candidates.append((f"http://{host}:{http_port}", host))

        seen_endpoints = set()
        seen_device_ids = {"local-gpu0"}
        for url, host in candidates:
            ep_key = self._normalize_endpoint_key(url)
            if ep_key in seen_endpoints:
                continue
            seen_endpoints.add(ep_key)
            card = self._query_agent(url, host)
            if card is not None:
                did = str(card["id"])
                if did in seen_device_ids:
                    continue
                seen_device_ids.add(did)
                devices.append(card)
        return devices

    def _find_device(self, device_id: str) -> Optional[Dict[str, object]]:
        for d in self.discover_devices():
            if d["id"] == device_id:
                return d
        return None

    def preflight(
        self,
        device_id: str,
        model_id: str,
        checkpoint: str,
        transport_profile: str,
        modality_valid_mask: int,
    ) -> Dict[str, object]:
        dev = self._find_device(device_id)
        if dev is None:
            return {"ok": False, "checks": [{"id": "device", "ok": False, "message": f"Device '{device_id}' unreachable"}]}
        if dev["kind"] == "lan":
            try:
                raw = _http_json(
                    "POST",
                    f"{dev['http_url']}/session/preflight",
                    {
                        "model_id": model_id,
                        "transport_profile": transport_profile,
                        "active_modalities": self._mask_to_agent_modalities(modality_valid_mask),
                    },
                    timeout=3.0,
                )
                norm_checks = [
                    {
                        "id": str(c.get("id") or c.get("name") or "check"),
                        "ok": bool(c.get("ok")),
                        "message": str(c.get("message") or c.get("detail") or ""),
                    }
                    for c in (raw.get("checks") or [])
                    if isinstance(c, dict)
                ]
                return {"ok": bool(raw.get("ok")), "checks": norm_checks, "warnings": raw.get("warnings", [])}
            except Exception as exc:
                return {"ok": False, "checks": [{"id": "agent_rpc", "ok": False, "message": str(exc)}]}

        models = dev.get("models", [])
        model = next((m for m in models if m.get("model_id") == model_id), None)
        if model is None:
            return {"ok": False, "checks": [{"id": "model", "ok": False, "message": f"Model '{model_id}' not found"}]}
        req_mask = int(model.get("required_mask", 0))
        missing = req_mask & (~modality_valid_mask)
        vram_ok = int(model.get("vram_mb", 4096)) <= int(dev.get("vram_total_mb", 16384))
        checks = [
            {"id": "vram", "ok": vram_ok, "message": f"VRAM {model.get('vram_mb', 0)}/{dev.get('vram_total_mb', 0)} MB"},
            {"id": "modalities", "ok": missing == 0, "message": "All required sensors valid" if missing == 0 else f"Missing mask 0x{missing:x}"},
            {"id": "transport", "ok": True, "message": f"Profile {transport_profile} ready"},
        ]
        return {"ok": all(c["ok"] for c in checks), "checks": checks}

    def spin_up(
        self,
        device_id: str,
        model_id: str,
        checkpoint: str,
        transport_profile: str,
    ) -> ActiveSession:
        # Cleanly stop previous session if any
        if self.active_session is not None:
            self.stop_session(force=True)

        dev = self._find_device(device_id)
        if dev is None:
            raise RuntimeError(f"Device '{device_id}' not found or offline")

        self._drop_lease_sim = False
        is_remote = dev["kind"] == "lan"
        models = dev.get("models", [])
        model_info = next((m for m in models if m.get("model_id") == model_id), {}) if isinstance(models, list) else {}
        age_budget = float(model_info.get("age_budget_ms", 750 if "vla" in model_id else 500))

        if is_remote:
            base_url = str(dev["http_url"])
            spin = _http_json(
                "POST",
                f"{base_url}/session/spinup",
                {
                    "model_id": model_id,
                    "transport_profile": transport_profile,
                    "lease_ttl_ms": 300,
                },
                timeout=8.0,
            )
            sess_id = str(spin.get("session_id", f"sess-{int(time.time())}"))
            sess_hash = int(spin.get("session_id_hash", fnv1a_64(sess_id)))
            data_port = int(spin.get("data_port", dev.get("data_port", 8421)))
            data_host = str(dev.get("host", "127.0.0.1"))
            sess = ActiveSession(
                session_id=sess_id,
                device_id=device_id,
                model_id=model_id,
                checkpoint=checkpoint,
                transport_profile=transport_profile,
                is_remote=True,
                agent_http_url=base_url,
                agent_data_host=data_host,
                agent_data_port=data_port,
                state="WARMING",
                warmup_progress=0.4,
                age_budget_ms=age_budget,
                last_lease_ack_ns=time.monotonic_ns(),
                session_id_hash=sess_hash,
            )
            with self._lock:
                self.active_session = sess
            if self._log_cb:
                self._log_cb(f"Remote SpinUp OK on {base_url} -> session={sess_id}, data_port={data_port}")

            warm = _http_json(
                "POST",
                f"{base_url}/session/warmup",
                {"session_id": sess_id, "num_iters": 3},
                timeout=12.0,
            )
            with self._lock:
                sess.warmup_p50_ms = float(warm.get("p50_ms", 32.0))
                sess.warmup_p99_ms = float(warm.get("p99_ms", 44.0))
                sess.infer_ms = sess.warmup_p50_ms
                sess.warmup_progress = 1.0
                sess.state = "HEALTHY"
                sess.last_lease_ack_ns = time.monotonic_ns()
            if self._log_cb:
                self._log_cb(
                    f"WarmUp barrier passed (p50={sess.warmup_p50_ms:.1f}ms, p99={sess.warmup_p99_ms:.1f}ms)"
                )

            self._start_tcp_loop(sess)
            return sess

        # Local GPU simulation session
        sess_id = f"local-{int(time.time() * 1000)}"
        sess = ActiveSession(
            session_id=sess_id,
            device_id=device_id,
            model_id=model_id,
            checkpoint=checkpoint,
            transport_profile=transport_profile,
            is_remote=False,
            state="HEALTHY",
            warmup_progress=1.0,
            warmup_p50_ms=26.5 if "vad" in model_id else 145.0,
            warmup_p99_ms=34.0 if "vad" in model_id else 190.0,
            infer_ms=26.5 if "vad" in model_id else 145.0,
            age_budget_ms=age_budget,
            last_lease_ack_ns=time.monotonic_ns(),
            session_id_hash=fnv1a_64(sess_id),
        )
        with self._lock:
            self.active_session = sess
        if self._log_cb:
            self._log_cb(f"Local session {sess_id} ({model_id}) warmed up via {transport_profile}")
        return sess

    def _start_tcp_loop(self, sess: ActiveSession) -> None:
        self._tcp_stop.clear()
        t = threading.Thread(target=self._tcp_worker, args=(sess,), name="e2e-agent-tcp", daemon=True)
        self._tcp_thread = t
        t.start()

    def _tcp_worker(self, sess: ActiveSession) -> None:
        """Maintain TCP_NODELAY connection sending 100ms E2EL lease pings & 10Hz E2EF frames."""
        sock: Optional[socket.socket] = None
        try:
            sock = socket.create_connection((sess.agent_data_host, sess.agent_data_port), timeout=2.0)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(0.05)
            rx_buf = bytearray()
            seq = 0
            frame_id = 0
            last_lease_tx = 0.0
            last_frame_tx = 0.0
            last_ack_m = time.monotonic()
            tp_code = TRANSPORT_PROFILE_IDS.get(sess.transport_profile, 2)

            while not self._tcp_stop.is_set():
                now_m = time.monotonic()

                # Simulated cable unplug stops sending leases AND ignores ACKs
                if self._drop_lease_sim:
                    if (now_m - last_ack_m) >= 0.30:
                        with self._lock:
                            sess.lease_lost = True
                            sess.state = "DEGRADED"
                            sess.last_error = "agent_lease_lost (3x100ms timeout)"
                        if self._log_cb:
                            self._log_cb("ERROR: agent_lease_lost after 300ms (simulated cable unplug)")
                        if self._on_lease_lost:
                            self._on_lease_lost("agent_lease_lost")
                        return
                    time.sleep(0.02)
                    continue

                # Send 100ms E2EL lease heartbeat
                if (now_m - last_lease_tx) >= 0.10:
                    seq += 1
                    sock.sendall(encode_lease_packet(seq, sess.session_id_hash, is_ack=0, ttl_ms=300))
                    last_lease_tx = now_m

                # Send 10Hz E2EF frame
                if (now_m - last_frame_tx) >= 0.10:
                    frame_id += 1
                    cap_ns = time.monotonic_ns()
                    if self._ego_provider:
                        x, y, yaw, vx, ax, yaw_rate, en_mask, val_mask = self._ego_provider()
                    else:
                        x = y = yaw = vx = ax = yaw_rate = 0.0
                        en_mask = val_mask = 0x3F
                    ego_tlv = encode_ego_tlv(x, y, yaw, vx, ax, yaw_rate)
                    pkt = encode_lan_frame_packet(
                        frame_id=frame_id,
                        capture_timestamp_ns=cap_ns,
                        stream_enabled_mask=en_mask,
                        modality_valid_mask=val_mask,
                        transport_profile=tp_code,
                        tlvs=[(TLV_EGO_STATE, ego_tlv)],
                    )
                    sock.sendall(pkt)
                    with self._lock:
                        sess.frames_sent += 1
                    last_frame_tx = now_m

                # Drain responses
                try:
                    chunk = sock.recv(65536)
                    if not chunk:
                        raise ConnectionError("peer closed TCP data socket")
                    rx_buf.extend(chunk)
                except socket.timeout:
                    pass

                # Parse all complete packets from rx_buf
                while len(rx_buf) >= 4:
                    magic = struct.unpack_from("<I", rx_buf, 0)[0]
                    if magic == MAGIC_LEASE:
                        if len(rx_buf) < _LEASE_PKT.size:
                            break
                        raw = bytes(rx_buf[: _LEASE_PKT.size])
                        del rx_buf[: _LEASE_PKT.size]
                        lease = decode_lease_packet(raw)
                        if lease is not None:
                            last_ack_m = time.monotonic()
                            now_ns = time.monotonic_ns()
                            rtt_ms = max(0.0, (now_ns - lease["host_monotonic_ns"]) / 1e6)
                            with self._lock:
                                sess.last_lease_ack_ns = now_ns
                                sess.lease_rtt_ms = rtt_ms if rtt_ms < 5000.0 else 0.5
                                sess.lan_rtt_ms = sess.lease_rtt_ms
                    elif magic == MAGIC_TRAJ:
                        if len(rx_buf) < _TRAJ_HDR.size + 4:
                            break
                        count = struct.unpack_from("<H", rx_buf, 6)[0]
                        total_len = _TRAJ_HDR.size + count * _WAYPOINT.size + 4
                        if len(rx_buf) < total_len:
                            break
                        raw = bytes(rx_buf[:total_len])
                        del rx_buf[:total_len]
                        traj = decode_traj_packet(raw)
                        if traj is not None:
                            e2e_ms = max(0.0, (time.monotonic_ns() - int(traj["capture_timestamp_ns"])) / 1e6)
                            with self._lock:
                                sess.trajs_received += 1
                                sess.infer_ms = float(traj["infer_ms"])
                                sess.lan_rtt_ms = max(0.1, e2e_ms - sess.infer_ms)
                            if self._on_traj:
                                self._on_traj(traj, e2e_ms)
                    else:
                        # Resync forward by 1 byte on stray data
                        del rx_buf[0]

                # Check real peer timeout
                if (time.monotonic() - last_ack_m) >= 0.30:
                    with self._lock:
                        sess.lease_lost = True
                        sess.state = "DEGRADED"
                        sess.last_error = "agent_lease_lost (peer stopped ACKing >300ms)"
                    if self._log_cb:
                        self._log_cb("ERROR: Remote e2e-agentd lease ACK timed out (>300ms)")
                    if self._on_lease_lost:
                        self._on_lease_lost("agent_lease_lost")
                    return

                time.sleep(0.01)
        except Exception as exc:
            if not self._tcp_stop.is_set():
                with self._lock:
                    sess.lease_lost = True
                    sess.state = "DEGRADED"
                    sess.last_error = f"tcp_error: {exc}"
                if self._log_cb:
                    self._log_cb(f"ERROR: TCP data/lease socket lost: {exc}")
                if self._on_lease_lost:
                    self._on_lease_lost("agent_lease_lost")
        finally:
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass

    def stop_session(self, force: bool = False) -> Dict[str, object]:
        self._tcp_stop.set()
        if self._tcp_thread is not None and self._tcp_thread.is_alive():
            self._tcp_thread.join(timeout=1.0)
        self._tcp_thread = None

        with self._lock:
            sess = self.active_session
            self.active_session = None

        if sess is None:
            return {"stopped": False}

        if sess.is_remote and sess.agent_http_url:
            try:
                _http_json("POST", f"{sess.agent_http_url}/session/stop", {"session_id": sess.session_id, "force": force}, timeout=3.0)
            except Exception:
                pass
        if self._log_cb:
            self._log_cb(f"Session {sess.session_id} stopped")
        return {"stopped": True, "session_id": sess.session_id}

    def lease_age_ms(self) -> float:
        with self._lock:
            sess = self.active_session
            if sess is None:
                return 0.0
            if not sess.is_remote:
                return 0.0
            if sess.last_lease_ack_ns == 0:
                return 9999.0
            return max(0.0, (time.monotonic_ns() - sess.last_lease_ack_ns) / 1e6)

    def session_dict(self, sess: Optional[ActiveSession] = None) -> Optional[Dict[str, object]]:
        with self._lock:
            s = sess or self.active_session
            if s is None:
                return None
            return {
                "session_id": s.session_id,
                "device_id": s.device_id,
                "model_id": s.model_id,
                "checkpoint": s.checkpoint,
                "transport_profile": s.transport_profile,
                "is_remote": s.is_remote,
                "agent_http_url": s.agent_http_url,
                "agent_data_host": s.agent_data_host,
                "agent_data_port": s.agent_data_port,
                "state": s.state,
                "warmup_progress": s.warmup_progress,
                "warmup_p50_ms": round(s.warmup_p50_ms, 2),
                "warmup_p99_ms": round(s.warmup_p99_ms, 2),
                "age_budget_ms": s.age_budget_ms,
                "lease_age_ms": round(self.lease_age_ms(), 1),
                "lease_rtt_ms": round(s.lease_rtt_ms, 2),
                "lease_lost": s.lease_lost,
                "infer_ms": round(s.infer_ms, 2),
                "lan_rtt_ms": round(s.lan_rtt_ms, 2),
                "frames_sent": s.frames_sent,
                "trajs_received": s.trajs_received,
                "last_error": s.last_error,
            }
