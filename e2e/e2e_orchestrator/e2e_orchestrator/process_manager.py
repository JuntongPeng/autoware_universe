"""Real subprocess manager, colcon build runner, and VimbaX GenICam tuner for e2e_orchestrator.

Manages host vehicle sensor drivers (VimbaX cameras, Velodyne VLP32C, NovAtel OEM7,
Delphi ESR Radar, platform TF, PACMod3 DBW) and E2E middleware nodes (e2e_sensor_hub,
e2e_recorder, e2e_safety_supervisor) inside isolated process groups with ring logs.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

BUILDABLE_PACKAGES: List[str] = [
    "e2e_proto",
    "e2e_sensor_hub",
    "e2e_recorder",
    "e2e_safety_supervisor",
    "e2e_bringup",
]

HOST_ROS_SETUPS: List[str] = [
    "/opt/ros/humble/setup.bash",
    "/home/dev/autoware/install/setup.bash",
    "/home/dev/velodyne_ws/install/setup.bash",
    "/home/dev/standard_ws/install/setup.bash",
    "/home/dev/vimbax_ros2_driver/install/setup.bash",
]

SYSTEM_PRESETS: List[Dict[str, Any]] = [
    {
        "id": "data_collection_sensors",
        "label": "Data Collection",
        "description": "Platform TF + Velodyne + NovAtel + VimbaX 0/1 + Sensor Hub + Recorder + Read-only Safety",
        "processes": [
            "platform_tf",
            "velodyne_vlp32c",
            "novatel_oem7",
            "delphi_radar",
            "pacmod3_dbw",
            "vimbax_camera0",
            "vimbax_camera1",
            "e2e_sensor_hub",
            "e2e_recorder",
            "e2e_safety_supervisor",
        ],
    },
    {
        "id": "e2e_core_only",
        "label": "E2E Core Only",
        "description": "e2e_sensor_hub + e2e_recorder + e2e_safety_supervisor (DISCONNECTED)",
        "processes": [
            "e2e_sensor_hub",
            "e2e_recorder",
            "e2e_safety_supervisor",
        ],
    },
    {
        "id": "cameras_only",
        "label": "VimbaX Cameras",
        "description": "Start VimbaX camera0 and camera1 drivers only",
        "processes": [
            "vimbax_camera0",
            "vimbax_camera1",
        ],
    },
    {
        "id": "stop_all",
        "label": "Stop All",
        "description": "Stop all managed sensor and E2E processes cleanly",
        "processes": [],
    },
]

# VimbaX GenICam service routing (Mako cameras require ExposureTimeAbs, NOT ExposureTime!)
VIMBAX_FEATURES: Dict[str, Tuple[str, str, type]] = {
    "ExposureAuto": ("enum_set", "vimbax_camera_msgs/srv/FeatureEnumSet", str),
    "GainAuto": ("enum_set", "vimbax_camera_msgs/srv/FeatureEnumSet", str),
    "BalanceWhiteAuto": ("enum_set", "vimbax_camera_msgs/srv/FeatureEnumSet", str),
    "PixelFormat": ("enum_set", "vimbax_camera_msgs/srv/FeatureEnumSet", str),
    "ExposureTimeAbs": ("float_set", "vimbax_camera_msgs/srv/FeatureFloatSet", float),
    "Gain": ("float_set", "vimbax_camera_msgs/srv/FeatureFloatSet", float),
    "AcquisitionFrameRateAbs": ("float_set", "vimbax_camera_msgs/srv/FeatureFloatSet", float),
    "StreamBytesPerSecond": ("int_set", "vimbax_camera_msgs/srv/FeatureIntSet", int),
}

DEFAULT_VIMBAX_SETTINGS: Dict[str, Any] = {
    "ExposureAuto": "Off",
    "ExposureTimeAbs": 5000.0,
    "GainAuto": "Off",
    "Gain": 13.0,
    "BalanceWhiteAuto": "Continuous",
    "AcquisitionFrameRateAbs": 11.3,
    "PixelFormat": "RGB8",
    "StreamBytesPerSecond": 115000000,
}

_SAFE_NS_RE = re.compile(r"^[A-Za-z0-9_]+$")


def parse_vimbax_xml_summary(xml_path: str) -> Dict[str, Any]:
    """Read key GenICam defaults from an Allied Vision VimbaX XML settings file."""
    summary: Dict[str, Any] = dict(DEFAULT_VIMBAX_SETTINGS)
    summary["xml_path"] = xml_path
    summary["exists"] = False
    p = Path(xml_path)
    if not xml_path or not p.is_file():
        return summary
    try:
        tree = ET.parse(str(p))
        root = tree.getroot()
        summary["exists"] = True
        for feat in root.iter("Feature"):
            name = feat.attrib.get("Name", "")
            val = feat.attrib.get("Value")
            if name not in VIMBAX_FEATURES or val is None:
                continue
            _, _, py_type = VIMBAX_FEATURES[name]
            try:
                if py_type is float:
                    summary[name] = float(val)
                elif py_type is int:
                    summary[name] = int(float(val))
                else:
                    summary[name] = str(val)
            except ValueError:
                continue
    except (OSError, ET.ParseError):
        pass
    return summary


@dataclass
class ManagedProcessState:
    id: str
    label: str
    group: str  # "sensor" | "e2e"
    description: str
    params: Dict[str, Any]
    state: str = "STOPPED"  # STOPPED | STARTING | RUNNING | FAILED
    pid: Optional[int] = None
    pgid: Optional[int] = None
    started_at: float = 0.0
    exit_code: Optional[int] = None
    last_command: str = ""
    proc: Optional[subprocess.Popen[str]] = None
    intentional_stop: bool = False
    logs: Deque[str] = field(default_factory=lambda: deque(maxlen=2000))

    def append_log(self, line: str) -> None:
        stamp = time.strftime("%H:%M:%S", time.localtime())
        self.logs.append(f"[{stamp}] [{self.id}] {line.rstrip()}")

    def to_dict(self) -> Dict[str, Any]:
        return {
            "id": self.id,
            "label": self.label,
            "group": self.group,
            "description": self.description,
            "state": self.state,
            "pid": self.pid,
            "pgid": self.pgid,
            "started_at": self.started_at,
            "exit_code": self.exit_code,
            "last_command": self.last_command,
            "params": dict(self.params),
            "log_lines": len(self.logs),
        }


class ProcessManager:
    """Thread-safe manager for vehicle sensors, E2E ROS 2 nodes, rebuilds, and VimbaX tuning."""

    def __init__(
        self,
        *,
        e2e_root: Path | None = None,
        bag_dir: str | None = None,
        ros_localhost_only: bool = True,
        sensor_config: Any = None,
    ) -> None:
        self.e2e_root = e2e_root or Path(__file__).resolve().parent.parent.parent
        self.bag_dir = bag_dir or str(self.e2e_root / "bags")
        self.ros_localhost_only = ros_localhost_only
        self.sensor_config = sensor_config
        self.detach_on_exit: bool = False

        self._lock = threading.RLock()
        self.processes: Dict[str, ManagedProcessState] = self._init_catalog()

        # Colcon build state
        self.build_state: str = "IDLE"  # IDLE | BUILDING | SUCCEEDED | FAILED
        self.build_packages: List[str] = []
        self.build_started_at: float = 0.0
        self.build_finished_at: float = 0.0
        self.build_duration_s: float = 0.0
        self.build_exit_code: Optional[int] = None
        self.build_logs: Deque[str] = deque(maxlen=2000)

    def set_sensor_config(self, sensor_config: Any) -> None:
        with self._lock:
            self.sensor_config = sensor_config

    def _filtered_presets(self) -> List[Dict[str, Any]]:
        if self.sensor_config is None:
            return [dict(p) for p in SYSTEM_PRESETS]
        enabled_procs = set(self.sensor_config.enabled_process_ids())
        managed_sensor_procs = {
            "vimbax_camera0",
            "vimbax_camera1",
            "velodyne_vlp32c",
            "novatel_oem7",
            "delphi_radar",
            "pacmod3_dbw",
        }
        out: List[Dict[str, Any]] = []
        for p in SYSTEM_PRESETS:
            procs = list(p["processes"])
            if p["id"] in ("data_collection_sensors", "cameras_only"):
                procs = [pid for pid in procs if (pid not in managed_sensor_procs or pid in enabled_procs)]
            out.append({**p, "processes": procs})
        return out

    def _init_catalog(self) -> Dict[str, ManagedProcessState]:
        specs = [
            ManagedProcessState(
                id="vimbax_camera0",
                label="VimbaX Camera 0 (Front Wide)",
                group="sensor",
                description="Front Wide Allied Vision Mako (/camera0/image_raw)",
                params={
                    "camera_id": "DEV_000F315E05D0",
                    "settings_file": "/home/dev/Desktop/camera0_rgb8.xml",
                    "camera_info_url": "",
                    "buffer_count": 7,
                    "autostream": 1,
                    "use_ros_time": True,
                },
            ),
            ManagedProcessState(
                id="vimbax_camera1",
                label="VimbaX Camera 1 (Front Tele)",
                group="sensor",
                description="Front Tele Allied Vision Mako (/camera1/image_raw)",
                params={
                    "camera_id": "DEV_000F315E05CE",
                    "settings_file": "/home/dev/Desktop/camera1_rgb8.xml",
                    "camera_info_url": "",
                    "buffer_count": 7,
                    "autostream": 1,
                    "use_ros_time": True,
                },
            ),
            ManagedProcessState(
                id="velodyne_vlp32c",
                label="Velodyne VLP-32C",
                group="sensor",
                description="Primary LiDAR driver (/velodyne_points)",
                params={"min_range": 0.4},
            ),
            ManagedProcessState(
                id="novatel_oem7",
                label="NovAtel OEM7 GNSS+IMU",
                group="sensor",
                description="Network GNSS/IMU (/novatel/oem7/imu/data, fix, inspva)",
                params={"oem7_ip_addr": "192.168.74.122", "oem7_port": 2000},
            ),
            ManagedProcessState(
                id="delphi_radar",
                label="Delphi ESR Radar",
                group="sensor",
                description="Front-center CAN radar driver",
                params={},
            ),
            ManagedProcessState(
                id="platform_tf",
                label="Platform Static TF",
                group="sensor",
                description="robot_state_publisher from vehicle_platform/platform.urdf",
                params={},
            ),
            ManagedProcessState(
                id="pacmod3_dbw",
                label="PACMod3 DBW",
                group="sensor",
                description="Vehicle CAN status & DBW (/pacmod/steering_rpt, brake_rpt, accel_rpt, speed, shift)",
                params={},
            ),
            ManagedProcessState(
                id="e2e_sensor_hub",
                label="E2E Sensor Hub",
                group="e2e",
                description="Wheel-IMU local odom, soft-sync, /dev/shm ring, status JSON",
                params={
                    "lidar_topic": "/velodyne_points",
                    "imu_topic": "/novatel/oem7/imu/data",
                    "use_vehicle_camera_topics": True,
                    "camera_compressed": False,
                    "anchor_mode": "AUTO",
                },
            ),
            ManagedProcessState(
                id="e2e_recorder",
                label="E2E MCAP Recorder",
                group="e2e",
                description="Dynamic-topic MCAP v0 ring + continuous recorder",
                params={
                    "bag_dir": self.bag_dir,
                    "mode": "SHADOW_RING",
                    "profile": "training_full",
                    "session_id": "data_collection",
                },
            ),
            ManagedProcessState(
                id="e2e_safety_supervisor",
                label="E2E Safety Supervisor",
                group="e2e",
                description="100 Hz safety state machine & status monitor",
                params={"initial_dbw_stage": "DISCONNECTED"},
            ),
        ]
        return {s.id: s for s in specs}

    def _ros_env_setup_snippet(self) -> str:
        setups = list(HOST_ROS_SETUPS) + [str(self.e2e_root / "install" / "setup.bash")]
        parts: List[str] = []
        for s in setups:
            prefix = str(Path(s).parent)
            parts.append(
                f'if [ -f {shlex.quote(s)} ] && [[ ":${{AMENT_PREFIX_PATH:-}}:" != *":{prefix}"* ]]; then source {shlex.quote(s)}; fi'
            )
        parts.append("export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp")
        if self.ros_localhost_only:
            parts.append("export ROS_LOCALHOST_ONLY=1")
            cyclone_cfg = self.e2e_root / "e2e_bringup" / "config" / "cyclonedds_localhost.xml"
            if cyclone_cfg.is_file():
                parts.append(f"export CYCLONEDDS_URI={shlex.quote('file://' + str(cyclone_cfg))}")
        # Use ONLY VimbaX 2025-1 CTI to avoid 6-15s duplicate GenTL discovery timeouts from legacy Vimba 6.0.
        vimbax_cti = "/home/dev/Downloads/VimbaX_2025-1/cti"
        gentl = os.environ.get("E2E_GENICAM_GENTL64_PATH", "").strip() or vimbax_cti
        parts.append(f"export GENICAM_GENTL64_PATH={shlex.quote(gentl)}")
        return " && ".join(parts)

    def _raw_ros_command(self, proc_id: str, params: Dict[str, Any]) -> str:
        q = shlex.quote
        if proc_id in ("vimbax_camera0", "vimbax_camera1"):
            ns = "camera0" if proc_id == "vimbax_camera0" else "camera1"
            args = [
                "ros2", "run", "vimbax_camera", "vimbax_camera_node",
                "--ros-args",
                "-r", f"__ns:=/{ns}",
                "-r", f"__node:={ns}",
                "-p", f"camera_id:={params.get('camera_id', '')}",
                "-p", f"settings_file:={params.get('settings_file', '')}",
                "-p", f"buffer_count:={int(params.get('buffer_count', 7))}",
                "-p", f"autostream:={int(params.get('autostream', 1))}",
                "-p", f"use_ros_time:={'true' if params.get('use_ros_time', True) else 'false'}",
            ]
            cam_info = str(params.get("camera_info_url", "") or "").strip()
            if cam_info:
                args.extend(["-p", f"camera_info_url:={cam_info}"])
            return " ".join(q(a) for a in args)

        if proc_id == "velodyne_vlp32c":
            min_range = float(params.get("min_range", 0.4))
            return f"ros2 launch velodyne velodyne-all-nodes-VLP32C-launch.py {q(f'min_range:={min_range}')}"

        if proc_id == "novatel_oem7":
            ip = str(params.get("oem7_ip_addr", "192.168.74.122"))
            port = int(params.get("oem7_port", 2000))
            return (
                "ros2 launch novatel_oem7_driver oem7_net.launch.py "
                f"{q(f'oem7_ip_addr:={ip}')} {q(f'oem7_port:={port}')}"
            )

        if proc_id == "delphi_radar":
            return "ros2 launch delphi_esr delphi_esr_can.launch.xml"

        if proc_id == "platform_tf":
            return (
                "ros2 launch vehicle_platform platform.launch.xml "
                "use_lidar:=false use_gps:=false use_radar_fc:=false "
                "use_dbw:=false use_camera:=false use_tf:=true"
            )

        if proc_id == "pacmod3_dbw":
            return "ros2 launch pacmod3 pacmod3.launch.xml"

        if proc_id == "e2e_sensor_hub":
            default_lidar = "/velodyne_points"
            default_imu = "/novatel/oem7/imu/data"
            default_radar = "/radar_1/radar_tracks"
            if self.sensor_config is not None:
                l_spec = self.sensor_config.sensor_by_id("lidar_main")
                i_spec = self.sensor_config.sensor_by_id("imu_raw")
                r_spec = self.sensor_config.sensor_by_id("radar_front")
                if l_spec and l_spec.get("topic"):
                    default_lidar = str(l_spec["topic"])
                if i_spec and i_spec.get("topic"):
                    default_imu = str(i_spec["topic"])
                if r_spec and r_spec.get("topic"):
                    default_radar = str(r_spec["topic"])
            args = [
                "ros2", "run", "e2e_sensor_hub", "e2e_sensor_hub_node",
                "--ros-args",
                "-r", "__ns:=/e2e",
                "-r", "__node:=e2e_sensor_hub",
                "-p", f"lidar_topic:={params.get('lidar_topic', default_lidar)}",
                "-p", f"imu_topic:={params.get('imu_topic', default_imu)}",
                "-p", f"radar_topic:={params.get('radar_topic', default_radar)}",
                "-p", f"anchor_mode:={params.get('anchor_mode', 'AUTO')}",
                "-p", f"camera_compressed:={'true' if params.get('camera_compressed', False) else 'false'}",
            ]
            if params.get("use_vehicle_camera_topics", True):
                if self.sensor_config is not None:
                    cam_topics, cam_info_topics = self.sensor_config.camera_topics_for_hub()
                else:
                    cam_topics = ["/camera0/image_raw", "", "/camera1/image_raw"]
                    cam_info_topics = ["/camera0/camera_info", "", "/camera1/camera_info"]
                if cam_topics:
                    cam_yaml = "[" + ",".join(f"'{t}'" for t in cam_topics) + "]"
                    info_yaml = "[" + ",".join(f"'{t}'" for t in cam_info_topics) + "]"
                    args.extend([
                        "-p", f"camera_topics:={cam_yaml}",
                        "-p", f"camera_info_topics:={info_yaml}",
                    ])
            return " ".join(q(a) for a in args)

        if proc_id == "e2e_recorder":
            bag_dir = str(params.get("bag_dir", self.bag_dir))
            args = [
                "ros2", "run", "e2e_recorder", "e2e_recorder_node",
                "--ros-args",
                "-r", "__ns:=/e2e",
                "-r", "__node:=e2e_recorder",
                "-p", f"bag_dir:={bag_dir}",
                "-p", f"mode:={params.get('mode', 'SHADOW_RING')}",
                "-p", f"profile:={params.get('profile', 'training_full')}",
                "-p", f"session_id:={params.get('session_id', 'data_collection')}",
            ]
            return " ".join(q(a) for a in args)

        if proc_id == "e2e_safety_supervisor":
            stage = str(params.get("initial_dbw_stage", "DISCONNECTED"))
            args = [
                "ros2", "run", "e2e_safety_supervisor", "e2e_safety_supervisor_node",
                "--ros-args",
                "-r", "__ns:=/e2e",
                "-r", "__node:=e2e_safety_supervisor",
                "-p", f"initial_dbw_stage:={stage}",
            ]
            return " ".join(q(a) for a in args)

        raise KeyError(proc_id)

    def build_command(self, proc_id: str, params: Optional[Dict[str, Any]] = None) -> List[str]:
        with self._lock:
            state = self.processes.get(proc_id)
            if state is None:
                raise KeyError(proc_id)
            merged = dict(state.params)
            if params:
                merged.update(params)
        raw_cmd = self._raw_ros_command(proc_id, merged)
        env_setup = self._ros_env_setup_snippet()
        return ["bash", "-c", f"{env_setup} && exec {raw_cmd}"]

    def _spawn_reader(self, st: ManagedProcessState, proc: subprocess.Popen[str]) -> None:
        def _reader() -> None:
            try:
                if proc.stdout is not None:
                    for line in proc.stdout:
                        st.append_log(line)
            except Exception as exc:
                st.append_log(f"[stream error] {exc}")
            finally:
                rc = proc.wait()
                with self._lock:
                    if st.proc is proc:
                        st.exit_code = rc
                        st.pid = None
                        st.pgid = None
                        st.proc = None
                        if st.intentional_stop or rc == 0:
                            st.state = "STOPPED"
                        else:
                            st.state = "FAILED"
                        st.append_log(f"Exited (rc={rc}) -> {st.state}")

        t = threading.Thread(target=_reader, daemon=True, name=f"log-{st.id}")
        t.start()

    def start_process(self, proc_id: str, params: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        with self._lock:
            st = self.processes.get(proc_id)
            if st is None:
                raise KeyError(proc_id)
            if params:
                st.params.update(params)
            if st.proc is not None and st.proc.poll() is None:
                return st.to_dict()

            cmd = self.build_command(proc_id, st.params)
            st.last_command = self._raw_ros_command(proc_id, st.params)
            st.intentional_stop = False
            st.exit_code = None
            st.state = "STARTING"
            st.started_at = time.time()
            st.append_log(f"Launching: {st.last_command}")

            if proc_id == "e2e_recorder":
                Path(str(st.params.get("bag_dir", self.bag_dir))).mkdir(parents=True, exist_ok=True)

            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
            )
            st.proc = proc
            st.pid = proc.pid
            st.pgid = os.getpgid(proc.pid)
            st.state = "RUNNING"
            self._spawn_reader(st, proc)
            return st.to_dict()

    def stop_process(self, proc_id: str, grace_s: float = 3.0) -> Dict[str, Any]:
        with self._lock:
            st = self.processes.get(proc_id)
            if st is None:
                raise KeyError(proc_id)
            proc = st.proc
            pgid = st.pgid
            st.intentional_stop = True

        if proc is not None and proc.poll() is None:
            st.append_log("Sending SIGTERM to process group")
            if pgid is not None:
                try:
                    os.killpg(pgid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + grace_s
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    break
                time.sleep(0.05)
            if proc.poll() is None and pgid is not None:
                st.append_log("Grace expired; sending SIGKILL")
                try:
                    os.killpg(pgid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    pass

        with self._lock:
            if st.proc is proc:
                st.exit_code = proc.poll() if proc is not None else st.exit_code
                st.proc = None
                st.pid = None
                st.pgid = None
                st.state = "STOPPED"
            return st.to_dict()

    def restart_process(self, proc_id: str, params: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        self.stop_process(proc_id)
        return self.start_process(proc_id, params=params)

    def stop_all(self) -> List[Dict[str, Any]]:
        results: List[Dict[str, Any]] = []
        for pid in list(self.processes.keys()):
            if self.processes[pid].state in ("RUNNING", "STARTING"):
                results.append(self.stop_process(pid))
        return results

    def apply_preset(self, preset_id: str) -> Dict[str, Any]:
        presets = self._filtered_presets()
        preset = next((p for p in presets if p["id"] == preset_id), None)
        if preset is None:
            raise KeyError(preset_id)
        if preset_id == "stop_all":
            stopped = self.stop_all()
            return {"preset": preset_id, "stopped": [p["id"] for p in stopped], "started": []}

        started: List[str] = []
        for pid in preset["processes"]:
            self.start_process(pid)
            started.append(pid)
        return {"preset": preset_id, "started": started}

    def start_build(self, packages: Optional[List[str]] = None) -> Dict[str, Any]:
        with self._lock:
            if self.build_state == "BUILDING":
                raise RuntimeError("BUILD_IN_PROGRESS")
            selected = [p for p in (packages or BUILDABLE_PACKAGES) if p in BUILDABLE_PACKAGES]
            if not selected:
                raise ValueError("No valid buildable packages selected")

            self.build_state = "BUILDING"
            self.build_packages = selected
            self.build_started_at = time.time()
            self.build_finished_at = 0.0
            self.build_duration_s = 0.0
            self.build_exit_code = None
            self.build_logs.clear()
            self._append_build_log(f"Starting colcon build for: {', '.join(selected)}")

        def _runner() -> None:
            t0 = time.monotonic()
            base_paths = [str(self.e2e_root / p) for p in BUILDABLE_PACKAGES]
            setup_ros = "/opt/ros/humble/setup.bash"
            prefix = f"if [ -f {setup_ros} ]; then source {setup_ros}; fi && "
            cmd_parts = [
                "CCACHE_DISABLE=1",
                "colcon",
                "--log-base", shlex.quote(str(self.e2e_root / "log")),
                "build",
                "--base-paths", *[shlex.quote(bp) for bp in base_paths],
                "--build-base", shlex.quote(str(self.e2e_root / "build")),
                "--install-base", shlex.quote(str(self.e2e_root / "install")),
                "--packages-select", *[shlex.quote(pk) for pk in selected],
            ]
            full_cmd = ["bash", "-lc", prefix + " ".join(cmd_parts)]
            rc = 1
            try:
                proc = subprocess.Popen(
                    full_cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                )
                if proc.stdout is not None:
                    for line in proc.stdout:
                        self._append_build_log(line)
                rc = proc.wait()
            except Exception as exc:
                self._append_build_log(f"[build error] {exc}")
                rc = 1
            finally:
                dur = round(time.monotonic() - t0, 2)
                with self._lock:
                    self.build_exit_code = rc
                    self.build_duration_s = dur
                    self.build_finished_at = time.time()
                    self.build_state = "SUCCEEDED" if rc == 0 else "FAILED"
                    self._append_build_log(f"Build finished: {self.build_state} (rc={rc}, {dur}s)")

        t = threading.Thread(target=_runner, daemon=True, name="e2e-colcon-build")
        t.start()
        return self.build_status()

    def _append_build_log(self, line: str) -> None:
        stamp = time.strftime("%H:%M:%S", time.localtime())
        self.build_logs.append(f"[{stamp}] [build] {line.rstrip()}")

    def build_status(self) -> Dict[str, Any]:
        with self._lock:
            dur = self.build_duration_s
            if self.build_state == "BUILDING" and self.build_started_at > 0:
                dur = round(time.time() - self.build_started_at, 1)
            return {
                "state": self.build_state,
                "packages": list(self.build_packages),
                "duration_s": dur,
                "exit_code": self.build_exit_code,
                "finished_at": self.build_finished_at,
                "log_lines": len(self.build_logs),
            }

    def get_build_logs(self, tail: int = 500) -> List[str]:
        with self._lock:
            items = list(self.build_logs)
        return items[-tail:] if tail > 0 else items

    def get_process_logs(self, proc_id: str, tail: int = 500) -> List[str]:
        with self._lock:
            st = self.processes.get(proc_id)
            if st is None:
                return []
            items = list(st.logs)
        return items[-tail:] if tail > 0 else items

    def apply_vimbax_features(self, cam_ns: str, features: Dict[str, Any]) -> Dict[str, Any]:
        ns = cam_ns.strip().lstrip("/")
        if not _SAFE_NS_RE.match(ns):
            raise ValueError(f"Invalid VimbaX camera namespace '{cam_ns}'")
        proc_id = f"vimbax_{ns}"
        log_target = self.processes.get(proc_id)

        env_setup = self._ros_env_setup_snippet()
        results: Dict[str, Dict[str, Any]] = {}
        for feat_name, raw_val in features.items():
            if raw_val is None or raw_val == "":
                continue
            spec = VIMBAX_FEATURES.get(feat_name)
            if spec is None:
                results[feat_name] = {"ok": False, "output": f"Unsupported feature '{feat_name}'"}
                continue
            srv_suffix, srv_type, py_type = spec
            try:
                val = py_type(raw_val)
            except (TypeError, ValueError) as exc:
                results[feat_name] = {"ok": False, "output": str(exc)}
                continue
            if py_type is str:
                if not _SAFE_NS_RE.match(val):
                    results[feat_name] = {"ok": False, "output": f"Invalid enum value '{val}'"}
                    continue
                yaml_req = f"{{feature_name: '{feat_name}', value: '{val}'}}"
            else:
                yaml_req = f"{{feature_name: '{feat_name}', value: {val}}}"

            srv_name = f"/{ns}/features/{srv_suffix}"
            ros_cmd = f"ros2 service call {shlex.quote(srv_name)} {shlex.quote(srv_type)} {shlex.quote(yaml_req)}"
            full_cmd = ["bash", "-c", f"{env_setup} && {ros_cmd}"]
            try:
                cp = subprocess.run(full_cmd, capture_output=True, text=True, timeout=6.0)
                out = (cp.stdout + "\n" + cp.stderr).strip()
                ok = (cp.returncode == 0) and ("code=-" not in out)
            except subprocess.TimeoutExpired:
                out = "Timed out after 6.0s (is VimbaX camera node running?)"
                ok = False
            except Exception as exc:
                out = str(exc)
                ok = False
            results[feat_name] = {"ok": ok, "output": out}
            if log_target is not None:
                log_target.append_log(f"GenICam {feat_name}={val} -> {'OK' if ok else 'ERR'}: {out[:160]}")

        return {"camera": ns, "ok": all(r["ok"] for r in results.values()) if results else True, "results": results}

    def vimbax_defaults(self) -> Dict[str, Dict[str, Any]]:
        cam0_xml = str(self.processes["vimbax_camera0"].params.get("settings_file", ""))
        cam1_xml = str(self.processes["vimbax_camera1"].params.get("settings_file", ""))
        return {
            "camera0": parse_vimbax_xml_summary(cam0_xml),
            "camera1": parse_vimbax_xml_summary(cam1_xml),
        }

    def status_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            procs = [st.to_dict() for st in self.processes.values()]
        return {
            "detach_on_exit": self.detach_on_exit,
            "build": self.build_status(),
            "buildable_packages": list(BUILDABLE_PACKAGES),
            "presets": self._filtered_presets(),
            "processes": procs,
            "vimbax_defaults": self.vimbax_defaults(),
        }

    def shutdown(self) -> None:
        if not self.detach_on_exit:
            self.stop_all()
