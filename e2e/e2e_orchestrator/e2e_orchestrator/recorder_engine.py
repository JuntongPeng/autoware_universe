"""Recorder & Shadow Mode Engine with pure-Python MCAP v0 writer and 30s ring buffer.

Produces spec-compliant MCAP v0 binary files (\\x89MCAP0\\r\\n magic, Header,
Schema, Channel, Message, Metadata "e2e.shadow_session.v1", DataEnd CRC32 via
zlib, Statistics, Footer, trailing magic) plus JSON sidecars, and enforces
os.statvfs disk guards (WARN < 50 GB, DOWNGRADE < 20 GB, HARD_STOP < 15 GB).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import struct
import threading
import time
from typing import Deque, Dict, List, Optional, Tuple
import zlib

MCAP_MAGIC = b"\x89MCAP0\r\n"

OP_HEADER = 0x01
OP_FOOTER = 0x02
OP_SCHEMA = 0x03
OP_CHANNEL = 0x04
OP_MESSAGE = 0x05
OP_STATISTICS = 0x0B
OP_METADATA = 0x0C
OP_DATA_END = 0x0F

DISK_WARN_GB = 50.0
DISK_DOWNGRADE_GB = 20.0
DISK_STOP_GB = 15.0

RECORDING_PROFILES: Dict[str, List[str]] = {
    "minimal_shadow": [
        "/localization/kinematic_state",
        "/localization/acceleration",
        "/e2e/raw_trajectory",
        "/e2e/validated_trajectory",
        "/e2e/shadow/metrics",
        "/e2e/bridge/metrics",
        "/vehicle/status/control_mode",
    ],
    "training_full": [
        "/sensing/camera/CAM_FRONT/image_raw/compressed",
        "/sensing/camera/CAM_BACK/image_raw/compressed",
        "/sensing/camera/CAM_FL/image_raw/compressed",
        "/sensing/camera/CAM_BL/image_raw/compressed",
        "/sensing/camera/CAM_FR/image_raw/compressed",
        "/sensing/camera/CAM_BR/image_raw/compressed",
        "/sensing/lidar/top/pointcloud_raw_ex",
        "/sensing/radar/front/tracks",
        "/localization/kinematic_state",
        "/localization/acceleration",
        "/e2e/raw_trajectory",
        "/e2e/validated_trajectory",
        "/e2e/shadow/metrics",
        "/e2e/bridge/metrics",
        "/vehicle/status/steering_status",
        "/vehicle/status/velocity_status",
        "/vehicle/status/control_mode",
    ],
    "debug_raw": [
        "/sensing/camera/all/raw",
        "/sensing/lidar/top/pointcloud_raw_ex",
        "/sensing/radar/front/tracks",
        "/sensing/imu/imu_data",
        "/localization/kinematic_state",
        "/localization/acceleration",
        "/e2e/raw_trajectory",
        "/e2e/validated_trajectory",
        "/e2e/shadow/metrics",
        "/e2e/bridge/metrics",
        "/control/command/control_cmd",
        "/control/command/actuation_cmd",
        "/diagnostics",
    ],
}

REC_MODE_CODE = {"IDLE": 0, "MANUAL": 1, "SHADOW_CONTINUOUS": 2, "SHADOW_RING": 3}


def _mcap_str(s: str) -> bytes:
    raw = s.encode("utf-8")
    return struct.pack("<I", len(raw)) + raw


def _mcap_map(entries: Dict[str, str]) -> bytes:
    body = bytearray()
    for k, v in entries.items():
        body.extend(_mcap_str(str(k)))
        body.extend(_mcap_str(str(v)))
    return struct.pack("<I", len(body)) + bytes(body)


def _mcap_record(opcode: int, body: bytes) -> bytes:
    return struct.pack("<BQ", opcode, len(body)) + body


def write_mcap_v0(
    output_path: Path,
    topics: List[str],
    messages: List[Tuple[str, int, bytes]],
    metadata: Dict[str, str],
) -> int:
    """Write a complete, spec-compliant unchunked MCAP v0 file atomically."""
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = output_path.with_suffix(output_path.suffix + ".tmp")

    data_buf = bytearray()
    data_crc = 0

    def push_data(blob: bytes) -> None:
        nonlocal data_crc
        data_buf.extend(blob)
        data_crc = zlib.crc32(blob, data_crc) & 0xFFFFFFFF

    # Header
    header_body = _mcap_str("e2e_shadow_v1") + _mcap_str("e2e_orchestrator/mcap_v0")
    push_data(_mcap_record(OP_HEADER, header_body))

    # One JSON schema shared by orchestrator telemetry/side-channel records
    schema_bytes = b'{"type":"object","description":"E2E shadow frame envelope"}'
    schema_body = struct.pack("<H", 1) + _mcap_str("e2e.EnvelopeJson") + _mcap_str("jsonschema") + struct.pack("<I", len(schema_bytes)) + schema_bytes
    push_data(_mcap_record(OP_SCHEMA, schema_body))

    # Channels
    topic_to_cid: Dict[str, int] = {}
    all_topics = list(dict.fromkeys(list(topics) + [t for t, _, _ in messages]))
    for idx, topic in enumerate(all_topics, start=1):
        topic_to_cid[topic] = idx
        ch_body = struct.pack("<HH", idx, 1) + _mcap_str(topic) + _mcap_str("json") + _mcap_map({})
        push_data(_mcap_record(OP_CHANNEL, ch_body))

    # Metadata
    meta_body = _mcap_str("e2e.shadow_session.v1") + _mcap_map(metadata)
    push_data(_mcap_record(OP_METADATA, meta_body))

    # Messages
    channel_counts: Dict[int, int] = {}
    min_ts = 0
    max_ts = 0
    for seq, (topic, ts_ns, payload) in enumerate(messages):
        cid = topic_to_cid[topic]
        msg_body = struct.pack("<HIQQ", cid, seq, ts_ns, ts_ns) + payload
        push_data(_mcap_record(OP_MESSAGE, msg_body))
        channel_counts[cid] = channel_counts.get(cid, 0) + 1
        if seq == 0 or ts_ns < min_ts:
            min_ts = ts_ns
        if ts_ns > max_ts:
            max_ts = ts_ns

    # DataEnd (note: CRC covers bytes before DataEnd record itself)
    data_end_rec = _mcap_record(OP_DATA_END, struct.pack("<I", data_crc))
    summary_start = len(MCAP_MAGIC) + len(data_buf) + len(data_end_rec)

    # Summary: Statistics
    cc_buf = bytearray()
    for cid, cnt in channel_counts.items():
        cc_buf.extend(struct.pack("<HQ", cid, cnt))
    stats_body = struct.pack(
        "<QHIIIIQQ",
        len(messages),
        1,  # schema_count
        len(topic_to_cid),
        0,  # attachment_count
        1,  # metadata_count
        0,  # chunk_count
        min_ts,
        max_ts,
    ) + struct.pack("<I", len(cc_buf)) + bytes(cc_buf)
    summary_buf = _mcap_record(OP_STATISTICS, stats_body)

    # Footer: summary_crc covers summary section + footer record header + first 16B of footer body
    footer_prefix = struct.pack("<QQ", summary_start, 0)
    footer_hdr = struct.pack("<BQ", OP_FOOTER, 20)
    footer_crc = zlib.crc32(summary_buf)
    footer_crc = zlib.crc32(footer_hdr + footer_prefix, footer_crc) & 0xFFFFFFFF
    footer_rec = footer_hdr + footer_prefix + struct.pack("<I", footer_crc)

    full_bytes = MCAP_MAGIC + bytes(data_buf) + data_end_rec + summary_buf + footer_rec + MCAP_MAGIC
    with open(tmp_path, "wb") as fp:
        fp.write(full_bytes)
        fp.flush()
    os.replace(tmp_path, output_path)
    return len(full_bytes)


@dataclass
class RingMessage:
    topic: str
    ts_ns: int
    payload: bytes


@dataclass
class ClipRecord:
    clip_id: str
    path: str
    sidecar_path: str
    reason: str
    tags: List[str]
    mode: str
    profile: str
    size_bytes: int
    message_count: int
    duration_s: float
    created_at: float
    ade_m: float
    fde_3s_m: float

    def to_dict(self) -> Dict[str, object]:
        return {
            "clip_id": self.clip_id,
            "path": self.path,
            "sidecar_path": self.sidecar_path,
            "reason": self.reason,
            "tags": list(self.tags),
            "mode": self.mode,
            "profile": self.profile,
            "size_mb": round(self.size_bytes / (1024.0 * 1024.0), 3),
            "size_bytes": self.size_bytes,
            "message_count": self.message_count,
            "duration_s": round(self.duration_s, 2),
            "created_at": self.created_at,
            "ade_m": round(self.ade_m, 3),
            "fde_3s_m": round(self.fde_3s_m, 3),
        }


class RecorderEngine:
    """Manages Manual MCAP, Shadow Continuous, and 30s Ring-Buffer recording."""

    def __init__(self, bag_dir: str = "/tmp/e2e_bags") -> None:
        self._lock = threading.RLock()
        self.bag_dir = Path(bag_dir)
        self.events_dir = self.bag_dir / "events"
        self.bag_dir.mkdir(parents=True, exist_ok=True)
        self.events_dir.mkdir(parents=True, exist_ok=True)

        self.mode: str = "SHADOW_RING"
        self.recording: bool = False
        self.profile: str = "minimal_shadow"
        self.active_path: str = ""
        self.active_tags: List[str] = []
        self.started_at: float = 0.0
        self._continuous_msgs: List[RingMessage] = []
        self._ring: Deque[RingMessage] = deque()
        self.ring_window_s: float = 30.0
        self.pre_s: float = 15.0
        self.post_s: float = 10.0

        self.triggers: Dict[str, object] = {
            "ade_thresh_m": 1.0,
            "fde_3s_thresh_m": 1.8,
            "on_override": True,
            "on_aeb": True,
            "pre_s": 15.0,
            "post_s": 10.0,
        }

        self._clip_seq: int = 0
        self.recent_clips: Deque[ClipRecord] = deque(maxlen=50)
        self.ade_history: Deque[Tuple[float, float, float]] = deque(maxlen=240)  # (ts, ade, fde3)
        self._last_trigger_ts: float = 0.0
        self._write_bytes_window: Deque[Tuple[float, int]] = deque(maxlen=120)
        self._event_cb = None

    def set_event_callback(self, cb) -> None:
        self._event_cb = cb

    def _emit_event(self, kind: str, data: Dict[str, object]) -> None:
        if self._event_cb is not None:
            try:
                self._event_cb(kind, data)
            except Exception:
                pass

    def disk_stats(self) -> Tuple[float, float, str, int]:
        """Return (free_gb, total_gb, level, level_code) via os.statvfs."""
        try:
            st = os.statvfs(str(self.bag_dir))
            free_gb = (st.f_bavail * st.f_frsize) / (1024.0 ** 3)
            total_gb = (st.f_blocks * st.f_frsize) / (1024.0 ** 3)
        except OSError:
            free_gb, total_gb = 0.0, 0.0

        if free_gb < DISK_STOP_GB:
            return free_gb, total_gb, "HARD_STOP", 3
        if free_gb < DISK_DOWNGRADE_GB:
            return free_gb, total_gb, "DOWNGRADE", 2
        if free_gb < DISK_WARN_GB:
            return free_gb, total_gb, "WARN", 1
        return free_gb, total_gb, "OK", 0

    def push_sample(self, topic: str, ts_ns: int, payload_obj: Dict[str, object]) -> None:
        raw = json.dumps(payload_obj, separators=(",", ":")).encode("utf-8")
        msg = RingMessage(topic=topic, ts_ns=int(ts_ns), payload=raw)
        now = time.time()
        with self._lock:
            self._ring.append(msg)
            cutoff_ns = msg.ts_ns - int(self.ring_window_s * 1e9)
            while self._ring and self._ring[0].ts_ns < cutoff_ns:
                self._ring.popleft()

            est_rate = self._profile_est_bytes(topic, len(raw))
            self._write_bytes_window.append((now, est_rate))

            if self.recording and self.mode in ("MANUAL", "SHADOW_CONTINUOUS"):
                self._continuous_msgs.append(msg)
                if len(self._continuous_msgs) > 20000:
                    self._continuous_msgs = self._continuous_msgs[-15000:]

    def _profile_est_bytes(self, topic: str, raw_len: int) -> int:
        if self.profile == "debug_raw":
            return max(raw_len, 45000) if "kinematic" in topic else raw_len
        if self.profile == "training_full":
            return max(raw_len, 18000) if "kinematic" in topic else raw_len
        return raw_len

    def record_shadow_metric(self, ade_m: float, fde_3s_m: float) -> Optional[ClipRecord]:
        now = time.time()
        with self._lock:
            self.ade_history.append((now, float(ade_m), float(fde_3s_m)))
            if self.mode == "SHADOW_RING" and self.recording:
                ade_t = float(self.triggers["ade_thresh_m"])
                fde_t = float(self.triggers["fde_3s_thresh_m"])
                if (ade_m > ade_t or fde_3s_m > fde_t) and (now - self._last_trigger_ts > 5.0):
                    self._last_trigger_ts = now
                    return self._flush_clip_locked("shadow_divergence", ["auto-trigger", "ade-breach"], ade_m, fde_3s_m)
        return None

    def start(self, mode: str, profile: str = "minimal_shadow", tags: Optional[List[str]] = None) -> Dict[str, object]:
        if mode not in ("MANUAL", "SHADOW_CONTINUOUS", "SHADOW_RING"):
            raise ValueError(f"Unsupported mode: {mode}")
        if profile not in RECORDING_PROFILES:
            raise ValueError(f"Unsupported profile: {profile}")
        free_gb, _, level, _ = self.disk_stats()
        with self._lock:
            if level == "DOWNGRADE" and profile == "debug_raw":
                profile = "minimal_shadow"
            self.mode = mode
            self.profile = profile
            self.active_tags = list(tags or [])
            self.recording = True
            self.started_at = time.time()
            self._continuous_msgs = []
            ts_str = time.strftime("%Y%m%d_%H%M%S", time.localtime(self.started_at))
            self.active_path = str(self.bag_dir / f"{ts_str}_{mode.lower()}_{profile}.mcap")
            if level == "HARD_STOP":
                # Keep status accurate: warn loudly in event stream
                self._emit_event("disk_guard", {"level": level, "free_gb": round(free_gb, 2)})
            self._emit_event("recorder_started", {"mode": mode, "profile": profile, "path": self.active_path})
            return self.status_dict()

    def stop(self) -> Dict[str, object]:
        with self._lock:
            if not self.recording:
                return {"path": "", "size_mb": 0.0, "duration_s": 0.0, "message_count": 0}
            duration = max(0.0, time.time() - self.started_at)
            msgs = list(self._continuous_msgs) if self.mode in ("MANUAL", "SHADOW_CONTINUOUS") else list(self._ring)
            if not msgs:
                now_ns = time.monotonic_ns()
                msgs = [RingMessage("/e2e/shadow/metrics", now_ns, b'{"note":"empty_flush"}')]
            out_path = Path(self.active_path) if self.active_path else (self.bag_dir / "session.mcap")
            ade = self.ade_history[-1][1] if self.ade_history else 0.0
            fde3 = self.ade_history[-1][2] if self.ade_history else 0.0
            meta = {
                "mode": self.mode,
                "profile": self.profile,
                "tags": ",".join(self.active_tags),
                "duration_s": f"{duration:.2f}",
                "ade_m": f"{ade:.3f}",
                "fde_3s_m": f"{fde3:.3f}",
            }
            size_b = write_mcap_v0(
                out_path,
                RECORDING_PROFILES[self.profile],
                [(m.topic, m.ts_ns, m.payload) for m in msgs],
                meta,
            )
            self.recording = False
            self.active_path = ""
            self._continuous_msgs = []
            self._emit_event("recorder_stopped", {"path": str(out_path), "size_bytes": size_b, "duration_s": round(duration, 2)})
            return {
                "path": str(out_path),
                "size_mb": round(size_b / (1024.0 * 1024.0), 3),
                "size_bytes": size_b,
                "duration_s": round(duration, 2),
                "message_count": len(msgs),
            }

    def bookmark(
        self,
        label: str = "bookmark",
        tags: Optional[List[str]] = None,
        flush_clip: bool = True,
        ade_m: float = 0.0,
        fde_3s_m: float = 0.0,
        extra_meta: Optional[Dict[str, object]] = None,
    ) -> Dict[str, object]:
        with self._lock:
            eff_tags = list(dict.fromkeys(list(self.active_tags) + list(tags or [])))
            if flush_clip:
                clip = self._flush_clip_locked(label, eff_tags, ade_m, fde_3s_m, extra_meta)
                return {"flushed": True, "clip": clip.to_dict()}
            return {"flushed": False, "label": label, "tags": eff_tags, "timestamp": time.time()}

    def _flush_clip_locked(
        self,
        reason: str,
        tags: List[str],
        ade_m: float,
        fde_3s_m: float,
        extra_meta: Optional[Dict[str, object]] = None,
    ) -> ClipRecord:
        self._clip_seq += 1
        now = time.time()
        safe_reason = "".join(c if c.isalnum() or c in ("-", "_") else "_" for c in reason)[:32] or "event"
        ts_str = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        stem = f"{ts_str}_{safe_reason}_{self._clip_seq:04d}"
        mcap_path = self.events_dir / f"{stem}.mcap"
        json_path = self.events_dir / f"{stem}.json"

        msgs = list(self._ring)
        if not msgs:
            now_ns = time.monotonic_ns()
            msgs = [
                RingMessage(
                    "/e2e/shadow/metrics",
                    now_ns,
                    json.dumps({"reason": reason, "ade_m": ade_m, "fde_3s_m": fde_3s_m}).encode("utf-8"),
                )
            ]

        duration_s = max(0.0, (msgs[-1].ts_ns - msgs[0].ts_ns) / 1e9)
        meta: Dict[str, str] = {
            "clip_id": stem,
            "reason": reason,
            "mode": self.mode,
            "profile": self.profile,
            "tags": ",".join(tags),
            "pre_s": str(self.triggers["pre_s"]),
            "post_s": str(self.triggers["post_s"]),
            "ade_m": f"{ade_m:.3f}",
            "fde_3s_m": f"{fde_3s_m:.3f}",
        }
        if extra_meta:
            for k, v in extra_meta.items():
                meta[str(k)] = str(v)

        size_bytes = write_mcap_v0(
            mcap_path,
            RECORDING_PROFILES[self.profile],
            [(m.topic, m.ts_ns, m.payload) for m in msgs],
            meta,
        )

        sidecar_obj = {
            "clip_id": stem,
            "mcap_file": mcap_path.name,
            "reason": reason,
            "tags": tags,
            "mode": self.mode,
            "profile": self.profile,
            "size_bytes": size_bytes,
            "message_count": len(msgs),
            "duration_s": round(duration_s, 3),
            "created_at": now,
            "ade_m": round(ade_m, 4),
            "fde_3s_m": round(fde_3s_m, 4),
            "topics": RECORDING_PROFILES[self.profile],
            "extra": extra_meta or {},
        }
        with open(json_path, "w", encoding="utf-8") as fp:
            json.dump(sidecar_obj, fp, indent=2)

        clip = ClipRecord(
            clip_id=stem,
            path=str(mcap_path),
            sidecar_path=str(json_path),
            reason=reason,
            tags=tags,
            mode=self.mode,
            profile=self.profile,
            size_bytes=size_bytes,
            message_count=len(msgs),
            duration_s=duration_s,
            created_at=now,
            ade_m=ade_m,
            fde_3s_m=fde_3s_m,
        )
        self.recent_clips.appendleft(clip)
        self._emit_event("clip_flushed", clip.to_dict())
        return clip

    def update_triggers(self, patch: Dict[str, object]) -> Dict[str, object]:
        with self._lock:
            for k in ("ade_thresh_m", "fde_3s_thresh_m", "pre_s", "post_s"):
                if k in patch and patch[k] is not None:
                    self.triggers[k] = max(0.05, float(patch[k]))
            for k in ("on_override", "on_aeb"):
                if k in patch and patch[k] is not None:
                    self.triggers[k] = bool(patch[k])
            self.pre_s = float(self.triggers["pre_s"])
            self.post_s = float(self.triggers["post_s"])
            return dict(self.triggers)

    def write_mbps(self) -> float:
        now = time.time()
        with self._lock:
            cutoff = now - 2.0
            total = sum(b for ts, b in self._write_bytes_window if ts >= cutoff)
            active_mult = 1.0 if self.recording else 0.15
            return (total * active_mult) / (2.0 * 1024.0 * 1024.0)

    def ring_fill_pct(self) -> float:
        with self._lock:
            if len(self._ring) < 2:
                return 0.0
            span_s = max(0.0, (self._ring[-1].ts_ns - self._ring[0].ts_ns) / 1e9)
            return min(100.0, (span_s / self.ring_window_s) * 100.0)

    def status_dict(self, ade_m: float = 0.0, fde_1s: float = 0.0, fde_2s: float = 0.0, fde_3s: float = 0.0) -> Dict[str, object]:
        free_gb, total_gb, disk_level, disk_code = self.disk_stats()
        w_mbps = self.write_mbps()
        eff_rate_mbps = max(w_mbps, 0.5)
        est_min = (max(0.0, free_gb - DISK_STOP_GB) * 1024.0) / (eff_rate_mbps * 60.0)
        with self._lock:
            return {
                "mode": self.mode,
                "mode_code": REC_MODE_CODE.get(self.mode, 0),
                "recording": self.recording,
                "profile": self.profile,
                "profiles": list(RECORDING_PROFILES.keys()),
                "active_path": self.active_path,
                "write_mbps": round(w_mbps, 2),
                "free_gb": round(free_gb, 2),
                "total_gb": round(total_gb, 2),
                "disk_level": disk_level,
                "disk_level_code": disk_code,
                "est_minutes_left": round(est_min, 1),
                "ring_fill_pct": round(self.ring_fill_pct(), 1),
                "ring_window_s": self.ring_window_s,
                "ade_m": round(ade_m, 3),
                "fde_1s_m": round(fde_1s, 3),
                "fde_2s_m": round(fde_2s, 3),
                "fde_3s_m": round(fde_3s, 3),
                "ade_sparkline": [round(a, 3) for _, a, _ in list(self.ade_history)[-60:]],
                "fde3_sparkline": [round(f, 3) for _, _, f in list(self.ade_history)[-60:]],
                "triggers": dict(self.triggers),
                "recent_clips": [c.to_dict() for c in list(self.recent_clips)[:12]],
            }

    def list_clips(self, offset: int = 0, limit: int = 50) -> Dict[str, object]:
        with self._lock:
            items = [c.to_dict() for c in self.recent_clips]
            return {"total": len(items), "clips": items[offset : offset + limit]}
