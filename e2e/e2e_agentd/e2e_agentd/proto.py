"""Binary wire codecs matching e2e/e2e_proto/include/e2e_proto/e2e_proto.hpp."""

from __future__ import annotations

from dataclasses import dataclass, field
import struct
import zlib

MAGIC_FRAME = 0x45324546  # "E2EF"
MAGIC_TRAJ = 0x45324554   # "E2ET"
MAGIC_LEASE = 0x4532454C  # "E2EL"
PROTO_VERSION = 1

FRAME_HEADER_FMT = "<IHHIQQIIIBBHQ12x"
FRAME_HEADER_SIZE = struct.calcsize(FRAME_HEADER_FMT)  # 64
TLV_HEADER_FMT = "<BBHI"
TLV_HEADER_SIZE = struct.calcsize(TLV_HEADER_FMT)  # 8

TRAJ_HEADER_FMT = "<IHHQQQffI"
TRAJ_HEADER_SIZE = struct.calcsize(TRAJ_HEADER_FMT)  # 44
WAYPOINT_FMT = "<6f"
WAYPOINT_SIZE = struct.calcsize(WAYPOINT_FMT)  # 24

LEASE_BODY_FMT = "<IHBBIQIQ"
LEASE_BODY_SIZE = struct.calcsize(LEASE_BODY_FMT)  # 32
LEASE_PACKET_SIZE = LEASE_BODY_SIZE + 4  # 36

TLV_EGO_STATE = 0x01
TLV_CALIB_TABLE = 0x02
TLV_CAM_BASE = 0x10
TLV_LIDAR_BASE = 0x20
TLV_RADAR_BASE = 0x30

TRAJ_FLAG_HAS_YAW = 1 << 0
TRAJ_FLAG_HAS_VX = 1 << 1
TRAJ_FLAG_HAS_AX = 1 << 2
TRAJ_FLAG_OK = 1 << 3

assert FRAME_HEADER_SIZE == 64
assert TLV_HEADER_SIZE == 8
assert TRAJ_HEADER_SIZE == 44
assert WAYPOINT_SIZE == 24
assert LEASE_PACKET_SIZE == 36


def crc32_u32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def fnv1a_64(text: str) -> int:
    h = 14695981039346656037
    for b in text.encode("utf-8"):
        h ^= b
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


@dataclass
class Waypoint2D:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    ax: float = 0.0
    time_from_start_s: float = 0.0


@dataclass
class LanFramePacket:
    version: int = PROTO_VERSION
    flags: int = 0
    frame_id: int = 0
    capture_timestamp_ns: int = 0
    publish_timestamp_ns: int = 0
    calib_epoch: int = 0
    stream_enabled_mask: int = 0
    modality_valid_mask: int = 0
    nav_command: int = 0
    transport_profile: int = 2
    tlvs: list[tuple[int, bytes]] = field(default_factory=list)

    def encode(self) -> bytes:
        body = bytearray()
        for tlv_type, payload in self.tlvs:
            body.extend(struct.pack(TLV_HEADER_FMT, tlv_type, 0, 0, len(payload)))
            body.extend(payload)
        hdr = struct.pack(
            FRAME_HEADER_FMT,
            MAGIC_FRAME,
            self.version,
            self.flags,
            len(body),
            self.frame_id,
            self.capture_timestamp_ns,
            self.calib_epoch,
            self.stream_enabled_mask,
            self.modality_valid_mask,
            self.nav_command,
            self.transport_profile,
            len(self.tlvs),
            self.publish_timestamp_ns,
        )
        raw = hdr + bytes(body)
        return raw + struct.pack("<I", crc32_u32(raw))

    @classmethod
    def decode(cls, raw: bytes) -> "LanFramePacket":
        if len(raw) < FRAME_HEADER_SIZE + 4:
            raise ValueError("Frame packet too short")
        (
            magic,
            version,
            flags,
            payload_bytes,
            frame_id,
            capture_ts_ns,
            calib_epoch,
            stream_enabled,
            modality_valid,
            nav_cmd,
            transport_profile,
            tlv_count,
            publish_ts_ns,
        ) = struct.unpack_from(FRAME_HEADER_FMT, raw, 0)
        if magic != MAGIC_FRAME:
            raise ValueError(f"Bad frame magic: 0x{magic:08X}")
        if FRAME_HEADER_SIZE + payload_bytes + 4 != len(raw):
            raise ValueError("Frame payload length mismatch")
        expected_crc = struct.unpack_from("<I", raw, FRAME_HEADER_SIZE + payload_bytes)[0]
        actual_crc = crc32_u32(raw[: FRAME_HEADER_SIZE + payload_bytes])
        if expected_crc != actual_crc:
            raise ValueError("Frame CRC32 mismatch")
        tlvs: list[tuple[int, bytes]] = []
        off = FRAME_HEADER_SIZE
        end = FRAME_HEADER_SIZE + payload_bytes
        for _ in range(tlv_count):
            if off + TLV_HEADER_SIZE > end:
                raise ValueError("Truncated TLV header")
            tlv_type, _, _, tlen = struct.unpack_from(TLV_HEADER_FMT, raw, off)
            off += TLV_HEADER_SIZE
            if off + tlen > end:
                raise ValueError("Truncated TLV payload")
            tlvs.append((tlv_type, raw[off : off + tlen]))
            off += tlen
        if off != end:
            raise ValueError("Trailing bytes in frame payload")
        return cls(
            version=version,
            flags=flags,
            frame_id=frame_id,
            capture_timestamp_ns=capture_ts_ns,
            publish_timestamp_ns=publish_ts_ns,
            calib_epoch=calib_epoch,
            stream_enabled_mask=stream_enabled,
            modality_valid_mask=modality_valid,
            nav_command=nav_cmd,
            transport_profile=transport_profile,
            tlvs=tlvs,
        )

    def parse_ego_vx_yaw_rate(self) -> tuple[float, float]:
        for tlv_type, payload in self.tlvs:
            if tlv_type == TLV_EGO_STATE and len(payload) >= 116:
                twist = struct.unpack_from("<6f", payload, 64)
                return float(twist[0]), float(twist[5])
        return 0.0, 0.0


@dataclass
class TrajectoryResponsePacket:
    version: int = PROTO_VERSION
    capture_timestamp_ns: int = 0
    frame_id: int = 0
    session_id_hash: int = 0
    infer_ms: float = 0.0
    backbone_age_ms: float = 0.0
    flags: int = TRAJ_FLAG_HAS_YAW | TRAJ_FLAG_HAS_VX | TRAJ_FLAG_HAS_AX | TRAJ_FLAG_OK
    points: list[Waypoint2D] = field(default_factory=list)

    def encode(self) -> bytes:
        hdr = struct.pack(
            TRAJ_HEADER_FMT,
            MAGIC_TRAJ,
            self.version,
            len(self.points),
            self.capture_timestamp_ns,
            self.frame_id,
            self.session_id_hash,
            float(self.infer_ms),
            float(self.backbone_age_ms),
            self.flags,
        )
        body = bytearray()
        for p in self.points:
            body.extend(struct.pack(WAYPOINT_FMT, p.x, p.y, p.yaw, p.vx, p.ax, p.time_from_start_s))
        raw = hdr + bytes(body)
        return raw + struct.pack("<I", crc32_u32(raw))

    @classmethod
    def decode(cls, raw: bytes) -> "TrajectoryResponsePacket":
        if len(raw) < TRAJ_HEADER_SIZE + 4:
            raise ValueError("Trajectory packet too short")
        (
            magic,
            version,
            count,
            capture_ts_ns,
            frame_id,
            session_id_hash,
            infer_ms,
            backbone_age_ms,
            flags,
        ) = struct.unpack_from(TRAJ_HEADER_FMT, raw, 0)
        if magic != MAGIC_TRAJ:
            raise ValueError(f"Bad trajectory magic: 0x{magic:08X}")
        body_len = count * WAYPOINT_SIZE
        if TRAJ_HEADER_SIZE + body_len + 4 != len(raw):
            raise ValueError("Trajectory length mismatch")
        expected_crc = struct.unpack_from("<I", raw, TRAJ_HEADER_SIZE + body_len)[0]
        if expected_crc != crc32_u32(raw[: TRAJ_HEADER_SIZE + body_len]):
            raise ValueError("Trajectory CRC32 mismatch")
        points: list[Waypoint2D] = []
        off = TRAJ_HEADER_SIZE
        for _ in range(count):
            points.append(Waypoint2D(*struct.unpack_from(WAYPOINT_FMT, raw, off)))
            off += WAYPOINT_SIZE
        return cls(
            version=version,
            capture_timestamp_ns=capture_ts_ns,
            frame_id=frame_id,
            session_id_hash=session_id_hash,
            infer_ms=infer_ms,
            backbone_age_ms=backbone_age_ms,
            flags=flags,
            points=points,
        )


@dataclass
class LeasePacket:
    version: int = PROTO_VERSION
    is_ack: int = 0
    flags: int = 0
    seq: int = 0
    host_monotonic_ns: int = 0
    lease_ttl_ms: int = 300
    session_id_hash: int = 0

    def encode(self) -> bytes:
        body = struct.pack(
            LEASE_BODY_FMT,
            MAGIC_LEASE,
            self.version,
            self.is_ack,
            self.flags,
            self.seq,
            self.host_monotonic_ns,
            self.lease_ttl_ms,
            self.session_id_hash,
        )
        return body + struct.pack("<I", crc32_u32(body))

    @classmethod
    def decode(cls, raw: bytes) -> "LeasePacket":
        if len(raw) != LEASE_PACKET_SIZE:
            raise ValueError(f"Lease packet must be {LEASE_PACKET_SIZE} bytes")
        magic, version, is_ack, flags, seq, host_ns, ttl_ms, sess_hash = struct.unpack_from(
            LEASE_BODY_FMT, raw, 0
        )
        if magic != MAGIC_LEASE:
            raise ValueError(f"Bad lease magic: 0x{magic:08X}")
        expected_crc = struct.unpack_from("<I", raw, LEASE_BODY_SIZE)[0]
        if expected_crc != crc32_u32(raw[:LEASE_BODY_SIZE]):
            raise ValueError("Lease CRC32 mismatch")
        return cls(
            version=version,
            is_ack=is_ack,
            flags=flags,
            seq=seq,
            host_monotonic_ns=host_ns,
            lease_ttl_ms=ttl_ms,
            session_id_hash=sess_hash,
        )
