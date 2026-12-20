"""Optional live ROS 2 bridge for e2e_orchestrator (--mode ros2).

Imports rclpy lazily so --mode hil and unit tests run cleanly with zero ROS 2
dependencies. Also exposes pure-Python decoding/conversion helpers that are
unit-testable offline.
"""

from __future__ import annotations

from collections import deque
import io
import json
import math
import os
from pathlib import Path
import struct
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

from PIL import Image, ImageDraw

CAM_TOPIC_MAP: Dict[str, List[str]] = {
    "cam_front": ["/camera0/image_raw", "/sensing/camera/CAM_FRONT/image_raw"],
    "cam_back": ["/sensing/camera/CAM_BACK/image_raw"],
    "cam_fl": ["/camera1/image_raw", "/sensing/camera/CAM_FRONT_LEFT/image_raw"],
    "cam_bl": ["/sensing/camera/CAM_BACK_LEFT/image_raw"],
    "cam_fr": ["/sensing/camera/CAM_FRONT_RIGHT/image_raw"],
    "cam_br": ["/sensing/camera/CAM_BACK_RIGHT/image_raw"],
}

# ROS PointField datatype constants -> (struct fmt, byte width)
_PF_TYPES: Dict[int, Tuple[str, int]] = {
    1: ("b", 1),  # INT8
    2: ("B", 1),  # UINT8
    3: ("h", 2),  # INT16
    4: ("H", 2),  # UINT16
    5: ("i", 4),  # INT32
    6: ("I", 4),  # UINT32
    7: ("f", 4),  # FLOAT32
    8: ("d", 8),  # FLOAT64
}


def decimate_pointcloud2(
    data: bytes,
    point_step: int,
    fields: Sequence[Tuple[str, int, int]],
    max_points: int = 6000,
) -> List[Tuple[float, float, float, int]]:
    """Decimate a ROS PointCloud2 payload into (x, y, z, intensity_u8) tuples."""
    if not data or point_step <= 0 or len(data) < point_step:
        return []

    field_map: Dict[str, Tuple[int, str, int]] = {}
    for name, offset, datatype in fields:
        info = _PF_TYPES.get(int(datatype))
        if info is None:
            continue
        fmt, width = info
        if 0 <= offset and offset + width <= point_step:
            field_map[name] = (int(offset), fmt, width)

    if "x" not in field_map or "y" not in field_map or "z" not in field_map:
        return []

    x_off, x_fmt, _ = field_map["x"]
    y_off, y_fmt, _ = field_map["y"]
    z_off, z_fmt, _ = field_map["z"]
    i_info = field_map.get("intensity")

    total = len(data) // point_step
    stride = max(1, total // max(1, max_points))
    out: List[Tuple[float, float, float, int]] = []
    for idx in range(0, total, stride):
        base = idx * point_step
        x = float(struct.unpack_from("<" + x_fmt, data, base + x_off)[0])
        y = float(struct.unpack_from("<" + y_fmt, data, base + y_off)[0])
        z = float(struct.unpack_from("<" + z_fmt, data, base + z_off)[0])
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
            continue
        if x < -50.0 or x > 80.0 or y < -40.0 or y > 40.0 or z < -3.0 or z > 5.0:
            continue
        inten = 128
        if i_info is not None:
            i_off, i_fmt, _ = i_info
            raw_i = float(struct.unpack_from("<" + i_fmt, data, base + i_off)[0])
            if math.isfinite(raw_i) and raw_i > 0.0:
                if i_fmt in ("f", "d") and raw_i <= 1.0:
                    raw_i *= 255.0
                inten = max(0, min(255, int(round(raw_i))))
        out.append((x, y, z, inten))
        if len(out) >= max_points:
            break
    return out


def encode_ros_image_to_jpeg(
    data: bytes,
    width: int,
    height: int,
    encoding: str,
    target_size: Tuple[int, int] = (480, 270),
    quality: int = 70,
) -> bytes:
    """Convert raw ROS sensor_msgs/Image bytes to a resized JPEG thumbnail."""
    if not data or width <= 0 or height <= 0:
        return b""
    enc = encoding.lower()
    if enc == "rgb8":
        img = Image.frombytes("RGB", (width, height), data, "raw", "RGB")
    elif enc == "bgr8":
        img = Image.frombytes("RGB", (width, height), data, "raw", "BGR")
    elif enc == "rgba8":
        img = Image.frombytes("RGBA", (width, height), data, "raw", "RGBA").convert("RGB")
    elif enc == "bgra8":
        img = Image.frombytes("RGBA", (width, height), data, "raw", "BGRA").convert("RGB")
    elif enc in ("mono8", "8uc1"):
        img = Image.frombytes("L", (width, height), data).convert("RGB")
    else:
        return b""
    if img.size != target_size:
        img = img.resize(target_size, Image.Resampling.BILINEAR)
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def render_placeholder_jpeg(cam_id: str, label: str = "NO SIGNAL", size: Tuple[int, int] = (480, 270)) -> bytes:
    """Render a clean dark-slate placeholder frame when a camera topic is idle."""
    img = Image.new("RGB", size, (16, 22, 30))
    draw = ImageDraw.Draw(img)
    draw.rectangle([8, 8, size[0] - 8, size[1] - 8], outline=(48, 62, 78), width=2)
    draw.text((22, 22), cam_id.upper(), fill=(140, 175, 200))
    draw.text((22, size[1] // 2 - 8), label, fill=(210, 140, 80))
    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=68)
    return buf.getvalue()


def parse_sensor_hub_status(raw_json: str) -> Dict[str, Any]:
    """Parse /e2e/sensor_hub/status JSON into normalized fields."""
    data = json.loads(raw_json)
    streams = data.get("streams", []) if isinstance(data, dict) else []
    by_id: Dict[str, Dict[str, float]] = {}
    for s in streams:
        if not isinstance(s, dict):
            continue
        sid = str(s.get("id", ""))
        if sid == "imu_data":
            sid = "imu_raw"
        elif sid == "gnss_goal":
            sid = "gnss_rx"
        by_id[sid] = {
            "fps": float(s.get("fps", 0.0)),
            "drop_pct": float(s.get("drop_count", 0.0)),
            "skew_ms": float(s.get("age_ms", 0.0)) if float(s.get("age_ms", 0.0)) < 65000 else 0.0,
            "last_stamp_ns": int(data.get("timestamp_ns", 0)) if s.get("valid") else 0,
            "valid": 1.0 if s.get("valid") else 0.0,
            "enabled": 1.0 if s.get("enabled") else 0.0,
        }
    return {
        "stream_enabled_mask": int(data.get("stream_enabled_mask", 0)),
        "modality_valid_mask": int(data.get("modality_valid_mask", 0)),
        "active_anchor": str(data.get("active_anchor", "AUTO")),
        "emitted_frames": int(data.get("emitted_frames", 0)),
        "shm_dropped_writes": int(data.get("shm_dropped_writes", 0)),
        "odom_has_sample": bool(data.get("odom_has_sample", False)),
        "odom_standstill": bool(data.get("odom_standstill", False)),
        "streams": by_id,
    }


def parse_recorder_status(raw_json: str) -> Dict[str, Any]:
    """Parse /e2e/recorder/status JSON emitted by e2e_recorder_node."""
    data = json.loads(raw_json)
    return {
        "mode": str(data.get("mode", "IDLE")),
        "profile": str(data.get("profile", "training_full")),
        "recording": bool(data.get("recording", False)),
        "disk_health": str(data.get("disk_health", "OK")),
        "disk_free_gb": float(data.get("disk_free_gb", 0.0)),
        "write_rate_mb_s": float(data.get("write_rate_mb_s", 0.0)),
        "ring_duration_s": float(data.get("ring_duration_s", 0.0)),
        "ring_fill_pct": float(data.get("ring_fill_pct", 0.0)),
        "ring_bytes": int(data.get("ring_bytes", 0)),
        "pending_clips": int(data.get("pending_clips", 0)),
        "total_messages_written": int(data.get("total_messages_written", 0)),
        "total_bytes_written": int(data.get("total_bytes_written", 0)),
        "active_continuous_path": str(data.get("active_continuous_path", "")),
        "last_continuous_path": str(data.get("last_continuous_path", "")),
        "custom_topics": list(data.get("custom_topics", [])),
        "subscribed_topics": list(data.get("subscribed_topics", [])),
        "triggers": dict(data.get("triggers", {})),
        "clips": list(data.get("clips", [])),
    }


def parse_supervisor_status(raw_json: str) -> Dict[str, Any]:
    """Parse /e2e/safety_supervisor/status JSON emitted by e2e_safety_supervisor_node."""
    data = json.loads(raw_json)
    return {
        "stage": str(data.get("stage", "DISCONNECTED")),
        "stage_code": int(data.get("stage_code", 0)),
        "supervisor_state": str(data.get("supervisor_state", "DISCONNECTED")),
        "supervisor_state_code": int(data.get("supervisor_state_code", 0)),
        "mrm_profile": str(data.get("mrm_profile", "NONE")),
        "mrm_profile_code": int(data.get("mrm_profile_code", 0)),
        "relay_on": bool(data.get("relay_on", False)),
        "gate_source": int(data.get("gate_source", 0)),
        "gear_cmd": int(data.get("gear_cmd", 0)),
        "pre_arm_ok": bool(data.get("pre_arm_ok", False)),
        "pre_arm_mask": int(data.get("pre_arm_mask", 0)),
        "override_latched": bool(data.get("override_latched", False)),
        "estop_latched": bool(data.get("estop_latched", False)),
        "radar_ttc_s": float(data.get("radar_ttc_s", 99.9)),
        "traj_valid": bool(data.get("traj_valid", False)),
        "last_traj_age_ms": float(data.get("last_traj_age_ms", 0.0)),
        "mrm_reason": str(data.get("mrm_reason", "")),
    }


def pacmod_shift_to_ui_gear(shift_val: int) -> int:
    """Map PACMod3 SystemRptInt shift enum -> UI gear enum (0=NONE,1=N,2=D,3=R,4=P)."""
    if shift_val == 0:  # SHIFT_PARK
        return 4
    if shift_val == 1:  # SHIFT_REVERSE
        return 3
    if shift_val == 2:  # SHIFT_NEUTRAL
        return 1
    if shift_val in (3, 4):  # SHIFT_FORWARD / SHIFT_LOW
        return 2
    return 0


class Ros2Bridge:
    """Thread-safe ROS 2 bridge spinning rclpy in a daemon thread."""

    def __init__(
        self,
        *,
        lidar_topic: str = "/sensing/lidar/top/pointcloud_before_sync",
        camera_compressed: bool = False,
        radar_topic: str = "/radar_1/radar_tracks",
        odom_topic: str = "/localization/kinematic_state",
        accel_topic: str = "/localization/acceleration",
        sensor_config: Any = None,
    ) -> None:
        self.lidar_topic = lidar_topic
        self.camera_compressed = camera_compressed
        self.radar_topic = radar_topic
        self.odom_topic = odom_topic
        self.accel_topic = accel_topic
        self.sensor_config = sensor_config

        self._lock = threading.RLock()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._rclpy: Any = None
        self._node: Any = None
        self._executor: Any = None
        self._pub_mask: Any = None
        self._pub_sup_cmd: Any = None
        self._pub_rec_cmd: Any = None
        self._string_cls: Any = None
        self._uint32_cls: Any = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.ax = 0.0
        self.yaw_rate = 0.0
        self.steer_rad = 0.0
        self.brake_pct = 0.0
        self.throttle_pct = 0.0
        self.can_vx = 0.0
        self.can_gear = 0
        self.can_override = False
        self.last_can_ts: float = 0.0
        self.trail: Deque[Tuple[float, float]] = deque(maxlen=200)
        self.lidar_pts: List[Tuple[float, float, float, int]] = []
        self.radar_targets: List[Tuple[float, float, float, float, float]] = []
        self.cam_jpegs: Dict[str, Tuple[float, bytes]] = {}
        self.cam_view_active: bool = False
        self._last_cam_encode: Dict[str, float] = {}
        self._placeholder_cache: Dict[str, bytes] = {}
        self._topic_stamps: Dict[str, Deque[float]] = {}
        self._last_accel_ts: float = 0.0

        self.sensor_hub_status: Optional[Dict[str, Any]] = None
        self.recorder_status: Optional[Dict[str, Any]] = None
        self.supervisor_status: Optional[Dict[str, Any]] = None
        self.last_odom_ts: float = 0.0
        self.last_hub_ts: float = 0.0
        self.last_recorder_ts: float = 0.0
        self.last_supervisor_ts: float = 0.0

    def _record_topic_hit(self, sensor_id: str, ts: Optional[float] = None) -> None:
        now = time.monotonic() if ts is None else float(ts)
        with self._lock:
            buf = self._topic_stamps.get(sensor_id)
            if buf is None:
                buf = deque(maxlen=400)
                self._topic_stamps[sensor_id] = buf
            buf.append(now)

    def direct_sensor_stats(self, window_s: float = 2.5, now: Optional[float] = None) -> Dict[str, Dict[str, float]]:
        cur = time.monotonic() if now is None else float(now)
        cutoff = cur - window_s
        out: Dict[str, Dict[str, float]] = {}
        with self._lock:
            items = [(sid, list(buf)) for sid, buf in self._topic_stamps.items()]
        for sid, stamps in items:
            if not stamps:
                continue
            last_ts = stamps[-1]
            age_s = max(0.0, cur - last_ts)
            if age_s > window_s:
                out[sid] = {
                    "fps": 0.0,
                    "drop_pct": 0.0,
                    "skew_ms": 0.0,
                    "last_stamp_ns": 0.0,
                    "valid": 0.0,
                }
                continue
            recent = [t for t in stamps if t >= cutoff]
            n = len(recent)
            if n <= 1:
                fps = 0.0
            else:
                span = max(0.25, min(window_s, recent[-1] - recent[0]))
                fps = (n - 1) / span
            out[sid] = {
                "fps": round(fps, 2),
                "drop_pct": 0.0,
                "skew_ms": round(age_s * 1000.0, 1),
                "last_stamp_ns": float(int(last_ts * 1e9)),
                "valid": 1.0,
            }
        return out

    def _ensure_safe_dds_env(self) -> None:
        os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        e2e_root = Path(__file__).resolve().parent.parent.parent
        safe_xml = e2e_root / "e2e_bringup" / "config" / "cyclonedds_localhost.xml"
        if not safe_xml.is_file():
            return
        cur = os.environ.get("CYCLONEDDS_URI", "").strip()
        need_override = not cur
        if cur:
            cur_path = cur[7:] if cur.startswith("file://") else cur
            if cur_path == "/home/dev/cyclonedds.xml":
                need_override = True
            elif not cur.startswith("<") and Path(cur_path).is_file():
                try:
                    txt = Path(cur_path).read_text(encoding="utf-8", errors="ignore")
                    if 'min="10MB"' in txt or 'name="lo"' in txt:
                        need_override = True
                except OSError:
                    pass
        if need_override:
            os.environ["CYCLONEDDS_URI"] = f"file://{safe_xml}"

    def start(self) -> None:
        if self._running:
            return
        self._ensure_safe_dds_env()
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from geometry_msgs.msg import AccelWithCovarianceStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import CompressedImage, Image as RosImage, Imu, NavSatFix, PointCloud2
        from std_msgs.msg import String, UInt32

        self._rclpy = rclpy
        self._string_cls = String
        self._uint32_cls = UInt32
        if not rclpy.ok():
            rclpy.init(args=None)

        node = None
        executor = None
        try:
            node = rclpy.create_node("e2e_orchestrator_bridge")
            self._node = node

            tl_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._pub_mask = node.create_publisher(UInt32, "/e2e/sensor_hub/stream_enabled_mask", tl_qos)
            self._pub_sup_cmd = node.create_publisher(String, "/e2e/safety_supervisor/command", 10)
            self._pub_rec_cmd = node.create_publisher(String, "/e2e/recorder/command", 10)

            node.create_subscription(String, "/e2e/sensor_hub/status", self._on_hub_status, 10)
            node.create_subscription(String, "/e2e/recorder/status", self._on_rec_status, 10)
            node.create_subscription(String, "/e2e/safety_supervisor/status", self._on_sup_status, 10)
            node.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
            node.create_subscription(AccelWithCovarianceStamped, self.accel_topic, self._on_accel, 10)

            if self.sensor_config is not None:
                lidar_topics = self.sensor_config.lidar_topics_for_bridge(self.lidar_topic)
                imu_topics = self.sensor_config.imu_topics_for_bridge()
                gnss_topics = self.sensor_config.gnss_topics_for_bridge()
                radar_topics = self.sensor_config.radar_topics_for_bridge(self.radar_topic)
                cam_topic_map = self.sensor_config.cam_topic_map_for_bridge()
            else:
                lidar_topics = list(dict.fromkeys([self.lidar_topic, "/velodyne_points"]))
                imu_topics = ["/novatel/oem7/imu/data", "/sensing/imu/imu_data"]
                gnss_topics = ["/novatel/oem7/fix", "/sensing/gnss/ublox/nav_sat_fix"]
                radar_topics = list(
                    dict.fromkeys([self.radar_topic, "/radar_1/radar_tracks", "/sensing/radar/front_center/tracks"])
                )
                cam_topic_map = CAM_TOPIC_MAP

            for lt in lidar_topics:
                if lt:
                    node.create_subscription(PointCloud2, lt, self._on_lidar, qos_profile_sensor_data)

            for it in imu_topics:
                if it:
                    node.create_subscription(Imu, it, self._on_imu, qos_profile_sensor_data)

            for gt in gnss_topics:
                if gt:
                    node.create_subscription(NavSatFix, gt, self._on_gnss, qos_profile_sensor_data)

            try:
                from radar_msgs.msg import RadarTracks
                for rt_topic in radar_topics:
                    if rt_topic:
                        node.create_subscription(RadarTracks, rt_topic, self._on_radar, qos_profile_sensor_data)
            except Exception:
                pass

            try:
                from pacmod3_msgs.msg import GlobalRpt, SystemRptFloat, SystemRptInt, VehicleSpeedRpt
                ns = self.sensor_config.pacmod_namespace() if self.sensor_config is not None else "/pacmod"
                node.create_subscription(SystemRptFloat, f"{ns}/steering_rpt", self._on_pacmod_steer, qos_profile_sensor_data)
                node.create_subscription(SystemRptFloat, f"{ns}/brake_rpt", self._on_pacmod_brake, qos_profile_sensor_data)
                node.create_subscription(SystemRptFloat, f"{ns}/accel_rpt", self._on_pacmod_accel, qos_profile_sensor_data)
                node.create_subscription(VehicleSpeedRpt, f"{ns}/vehicle_speed_rpt", self._on_pacmod_speed, qos_profile_sensor_data)
                node.create_subscription(SystemRptInt, f"{ns}/shift_rpt", self._on_pacmod_shift, qos_profile_sensor_data)
                node.create_subscription(GlobalRpt, f"{ns}/global_rpt", self._on_pacmod_global, qos_profile_sensor_data)
            except Exception:
                pass

            for cam_id, topics in cam_topic_map.items():
                for topic in topics:
                    if self.camera_compressed:
                        ctopic = topic if topic.endswith("/compressed") else topic + "/compressed"
                        node.create_subscription(
                            CompressedImage,
                            ctopic,
                            lambda msg, cid=cam_id: self._on_cam_compressed(cid, msg),
                            qos_profile_sensor_data,
                        )
                    else:
                        node.create_subscription(
                            RosImage,
                            topic,
                            lambda msg, cid=cam_id: self._on_cam_raw(cid, msg),
                            qos_profile_sensor_data,
                        )

            executor = SingleThreadedExecutor()
            executor.add_node(node)
            self._executor = executor
            self._running = True
            self._thread = threading.Thread(target=self._spin_loop, daemon=True, name="e2e_ros2_bridge")
            self._thread.start()
        except Exception:
            self._running = False
            if executor is not None:
                try:
                    executor.shutdown()
                except Exception:
                    pass
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
            self._node = None
            self._executor = None
            raise

    def stop(self) -> None:
        self._running = False
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
            self._node = None
        self._executor = None

    def _spin_loop(self) -> None:
        while self._running and self._executor is not None:
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception:
                time.sleep(0.05)

    def _on_hub_status(self, msg: Any) -> None:
        try:
            parsed = parse_sensor_hub_status(msg.data)
            with self._lock:
                self.sensor_hub_status = parsed
                self.last_hub_ts = time.monotonic()
        except Exception:
            pass

    def _on_rec_status(self, msg: Any) -> None:
        try:
            parsed = parse_recorder_status(msg.data)
            with self._lock:
                self.recorder_status = parsed
                self.last_recorder_ts = time.monotonic()
        except Exception:
            pass

    def _on_sup_status(self, msg: Any) -> None:
        try:
            parsed = parse_supervisor_status(msg.data)
            with self._lock:
                self.supervisor_status = parsed
                self.last_supervisor_ts = time.monotonic()
        except Exception:
            pass

    def _on_odom(self, msg: Any) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self.x = float(p.x)
            self.y = float(p.y)
            self.yaw = float(yaw)
            self.vx = float(msg.twist.twist.linear.x)
            self.yaw_rate = float(msg.twist.twist.angular.z)
            self.last_odom_ts = time.monotonic()
            if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) >= 0.35:
                self.trail.append((self.x, self.y))

    def _on_accel(self, msg: Any) -> None:
        with self._lock:
            self.ax = float(msg.accel.accel.linear.x)
            self._last_accel_ts = time.monotonic()

    def _on_imu(self, msg: Any) -> None:
        now = time.monotonic()
        self._record_topic_hit("imu_raw", now)
        with self._lock:
            if (now - self._last_accel_ts) > 1.0:
                self.ax = float(msg.linear_acceleration.x)
            if (now - self.last_odom_ts) > 1.0:
                self.yaw_rate = float(msg.angular_velocity.z)

    def _on_gnss(self, _msg: Any) -> None:
        self._record_topic_hit("gnss_rx")

    def _on_pacmod_steer(self, msg: Any) -> None:
        now = time.monotonic()
        self._record_topic_hit("vehicle_can", now)
        with self._lock:
            self.steer_rad = float(msg.output)
            self.last_can_ts = now

    def _on_pacmod_brake(self, msg: Any) -> None:
        now = time.monotonic()
        with self._lock:
            self.brake_pct = max(0.0, min(100.0, float(msg.output) * 100.0))
            self.last_can_ts = now

    def _on_pacmod_accel(self, msg: Any) -> None:
        now = time.monotonic()
        with self._lock:
            self.throttle_pct = max(0.0, min(100.0, float(msg.output) * 100.0))
            self.last_can_ts = now

    def _on_pacmod_speed(self, msg: Any) -> None:
        now = time.monotonic()
        with self._lock:
            self.can_vx = float(msg.vehicle_speed)
            self.last_can_ts = now

    def _on_pacmod_shift(self, msg: Any) -> None:
        now = time.monotonic()
        with self._lock:
            self.can_gear = pacmod_shift_to_ui_gear(int(msg.output))
            self.last_can_ts = now

    def _on_pacmod_global(self, msg: Any) -> None:
        now = time.monotonic()
        with self._lock:
            self.can_override = bool(msg.override_active)
            self.last_can_ts = now

    def _on_lidar(self, msg: Any) -> None:
        self._record_topic_hit("lidar_main")
        fields = [(f.name, int(f.offset), int(f.datatype)) for f in msg.fields]
        pts = decimate_pointcloud2(bytes(msg.data), int(msg.point_step), fields, max_points=6000)
        with self._lock:
            self.lidar_pts = pts

    def _on_radar(self, msg: Any) -> None:
        self._record_topic_hit("radar_front")
        targets: List[Tuple[float, float, float, float, float]] = []
        for tr in msg.tracks[:64]:
            targets.append((
                float(tr.position.x),
                float(tr.position.y),
                float(tr.velocity.x),
                float(tr.velocity.y),
                12.0,
            ))
        with self._lock:
            self.radar_targets = targets

    def _on_cam_raw(self, cam_id: str, msg: Any) -> None:
        now = time.monotonic()
        self._record_topic_hit(cam_id, now)
        with self._lock:
            if not self.cam_view_active:
                return
            if now - self._last_cam_encode.get(cam_id, 0.0) < 0.095:
                return
            self._last_cam_encode[cam_id] = now
        jpg = encode_ros_image_to_jpeg(bytes(msg.data), int(msg.width), int(msg.height), str(msg.encoding))
        if jpg:
            with self._lock:
                self.cam_jpegs[cam_id] = (now, jpg)

    def _on_cam_compressed(self, cam_id: str, msg: Any) -> None:
        now = time.monotonic()
        self._record_topic_hit(cam_id, now)
        data = bytes(msg.data)
        if data[:3] == b"\xff\xd8\xff":
            with self._lock:
                self.cam_jpegs[cam_id] = (now, data)

    def publish_stream_mask(self, mask: int) -> bool:
        if not self._running or self._pub_mask is None or self._uint32_cls is None:
            return False
        m = self._uint32_cls()
        m.data = int(mask) & 0xFFFFFFFF
        self._pub_mask.publish(m)
        return True

    def send_supervisor_command(self, payload: Dict[str, Any]) -> bool:
        if not self._running or self._pub_sup_cmd is None or self._string_cls is None:
            return False
        m = self._string_cls()
        m.data = json.dumps(payload)
        self._pub_sup_cmd.publish(m)
        return True

    def send_recorder_command(self, payload: Dict[str, Any]) -> bool:
        if not self._running or self._pub_rec_cmd is None or self._string_cls is None:
            return False
        m = self._string_cls()
        m.data = json.dumps(payload)
        self._pub_rec_cmd.publish(m)
        return True

    def list_ros_topics(self) -> List[Dict[str, str]]:
        """Discover live ROS 2 topics and their primary message types."""
        if not self._running or self._node is None:
            return []
        try:
            pairs = self._node.get_topic_names_and_types()
        except Exception:
            return []
        out: List[Dict[str, str]] = []
        for topic_name, types in sorted(pairs, key=lambda kv: kv[0]):
            out.append({
                "topic": str(topic_name),
                "msg_type": str(types[0]) if types else "",
            })
        return out

    def node_liveness(self, max_age_s: float = 5.0) -> Dict[str, bool]:
        now = time.monotonic()
        with self._lock:
            return {
                "sensor_hub": (now - self.last_hub_ts) < max_age_s if self.last_hub_ts else False,
                "odom": (now - self.last_odom_ts) < max_age_s if self.last_odom_ts else False,
                "supervisor": (now - self.last_supervisor_ts) < max_age_s if self.last_supervisor_ts else False,
                "recorder": (now - self.last_recorder_ts) < max_age_s if self.last_recorder_ts else False,
                "vehicle_can": (now - self.last_can_ts) < max_age_s if self.last_can_ts else False,
            }

    def snapshot_state(self) -> Dict[str, Any]:
        direct = self.direct_sensor_stats()
        with self._lock:
            return {
                "x": self.x,
                "y": self.y,
                "yaw": self.yaw,
                "vx": self.vx,
                "ax": self.ax,
                "yaw_rate": self.yaw_rate,
                "steer_rad": self.steer_rad,
                "brake_pct": self.brake_pct,
                "throttle_pct": self.throttle_pct,
                "can_vx": self.can_vx,
                "can_gear": self.can_gear,
                "can_override": self.can_override,
                "trail_xy": list(self.trail),
                "lidar_pts": list(self.lidar_pts),
                "radar_targets": list(self.radar_targets),
                "sensor_hub": dict(self.sensor_hub_status) if self.sensor_hub_status else None,
                "recorder": dict(self.recorder_status) if self.recorder_status else None,
                "supervisor": dict(self.supervisor_status) if self.supervisor_status else None,
                "direct_sensors": direct,
            }

    def get_camera_jpeg(self, cam_id: str, max_age_s: float = 2.0) -> bytes:
        self.cam_view_active = True
        now = time.monotonic()
        with self._lock:
            entry = self.cam_jpegs.get(cam_id)
            if entry is not None and (now - entry[0]) < max_age_s:
                return entry[1]
            cached = self._placeholder_cache.get(cam_id)
            if cached is None:
                cached = render_placeholder_jpeg(cam_id, "WAITING FOR ROS2 TOPIC")
                self._placeholder_cache[cam_id] = cached
            return cached
