"""Sensor profile & viewport layout configuration loader/saver for e2e_orchestrator.

Reads a YAML (or JSON) profile such as e2e/e2e_bringup/config/sensors.yaml to control
which of the 10 canonical sensors are mounted/enabled on the vehicle, their display
labels, ROS 2 topics, managed driver process mappings, e2e_sensor_hub camera slots,
and the default Cockpit viewport layout.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .dag_supervisor import MODALITY_MASK

VALID_LAYOUTS = ("split-side", "split", "bev", "cam")

CANONICAL_SENSORS: List[Dict[str, Any]] = [
    {
        "id": "cam_front",
        "label": "CAM Front",
        "kind": "camera",
        "mask_bit": MODALITY_MASK["cam_front"],
        "target_fps": 20.0,
        "process_id": "vimbax_camera0",
        "topic": "/camera0/image_raw",
        "info_topic": "/camera0/camera_info",
        "hub_slot": 0,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "cam_back",
        "label": "CAM Back",
        "kind": "camera",
        "mask_bit": MODALITY_MASK["cam_back"],
        "target_fps": 20.0,
        "process_id": "",
        "topic": "/sensing/camera/CAM_BACK/image_raw",
        "info_topic": "/sensing/camera/CAM_BACK/camera_info",
        "hub_slot": 1,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "cam_fl",
        "label": "CAM Front-Left",
        "kind": "camera",
        "mask_bit": MODALITY_MASK["cam_fl"],
        "target_fps": 20.0,
        "process_id": "vimbax_camera1",
        "topic": "/camera1/image_raw",
        "info_topic": "/camera1/camera_info",
        "hub_slot": 2,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "cam_bl",
        "label": "CAM Back-Left",
        "kind": "camera",
        "mask_bit": MODALITY_MASK["cam_bl"],
        "target_fps": 20.0,
        "process_id": "",
        "topic": "/sensing/camera/CAM_BACK_LEFT/image_raw",
        "info_topic": "/sensing/camera/CAM_BACK_LEFT/camera_info",
        "hub_slot": 3,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "cam_fr",
        "label": "CAM Front-Right",
        "kind": "camera",
        "mask_bit": MODALITY_MASK["cam_fr"],
        "target_fps": 20.0,
        "process_id": "",
        "topic": "/sensing/camera/CAM_FRONT_RIGHT/image_raw",
        "info_topic": "/sensing/camera/CAM_FRONT_RIGHT/camera_info",
        "hub_slot": 4,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "cam_br",
        "label": "CAM Back-Right",
        "kind": "camera",
        "mask_bit": MODALITY_MASK["cam_br"],
        "target_fps": 20.0,
        "process_id": "",
        "topic": "/sensing/camera/CAM_BACK_RIGHT/image_raw",
        "info_topic": "/sensing/camera/CAM_BACK_RIGHT/camera_info",
        "hub_slot": 5,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "lidar_main",
        "label": "LiDAR Main",
        "kind": "lidar",
        "mask_bit": MODALITY_MASK["lidar_main"],
        "target_fps": 10.0,
        "process_id": "velodyne_vlp32c",
        "topic": "/velodyne_points",
        "info_topic": "",
        "hub_slot": None,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "radar_front",
        "label": "Radar Front",
        "kind": "radar",
        "mask_bit": MODALITY_MASK["radar_front"],
        "target_fps": 15.0,
        "process_id": "delphi_radar",
        "topic": "/radar_1/radar_tracks",
        "info_topic": "",
        "hub_slot": None,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "imu_raw",
        "label": "IMU Raw",
        "kind": "imu",
        "mask_bit": MODALITY_MASK["imu_raw"],
        "target_fps": 100.0,
        "process_id": "novatel_oem7",
        "topic": "/novatel/oem7/imu/data",
        "info_topic": "",
        "hub_slot": None,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "gnss_rx",
        "label": "GNSS Rx",
        "kind": "gnss",
        "mask_bit": MODALITY_MASK["gnss_rx"],
        "target_fps": 10.0,
        "process_id": "novatel_oem7",
        "topic": "/novatel/oem7/fix",
        "info_topic": "",
        "hub_slot": None,
        "default_on": True,
        "enabled": True,
    },
    {
        "id": "vehicle_can",
        "label": "Vehicle CAN (PACMod3)",
        "kind": "can",
        "mask_bit": MODALITY_MASK["vehicle_can"],
        "target_fps": 50.0,
        "process_id": "pacmod3_dbw",
        "topic": "/pacmod/steering_rpt",
        "info_topic": "",
        "hub_slot": None,
        "default_on": True,
        "enabled": False,
    },
]

_CANONICAL_BY_ID: Dict[str, Dict[str, Any]] = {s["id"]: s for s in CANONICAL_SENSORS}


def default_viewport() -> Dict[str, Any]:
    return {
        "default_layout": "split",
        "show_bev": True,
        "cam_columns": "auto",
    }


def _normalize_viewport(raw: Optional[Dict[str, Any]], base: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    vp = dict(base or default_viewport())
    if not isinstance(raw, dict):
        return vp
    layout = str(raw.get("default_layout", vp["default_layout"])).strip().lower()
    if layout in VALID_LAYOUTS:
        vp["default_layout"] = layout
    if "show_bev" in raw:
        vp["show_bev"] = bool(raw["show_bev"])
    if "cam_columns" in raw:
        val = raw["cam_columns"]
        if str(val).lower() == "auto":
            vp["cam_columns"] = "auto"
        else:
            try:
                vp["cam_columns"] = max(1, min(6, int(val)))
            except (TypeError, ValueError):
                pass
    return vp


@dataclass
class SensorProfileConfig:
    config_path: Optional[str] = None
    profile_name: str = "default_all"
    viewport: Dict[str, Any] = field(default_factory=default_viewport)
    all_sensors: List[Dict[str, Any]] = field(
        default_factory=lambda: [dict(s) for s in CANONICAL_SENSORS]
    )

    def enabled_specs(self) -> List[Dict[str, Any]]:
        return [dict(s) for s in self.all_sensors if s.get("enabled", True)]

    def enabled_ids(self) -> List[str]:
        return [str(s["id"]) for s in self.all_sensors if s.get("enabled", True)]

    def enabled_camera_ids(self) -> List[str]:
        return [
            str(s["id"])
            for s in self.all_sensors
            if s.get("enabled", True) and s.get("kind") == "camera"
        ]

    def sensor_by_id(self, sensor_id: str) -> Optional[Dict[str, Any]]:
        for s in self.all_sensors:
            if s["id"] == sensor_id:
                return s
        return None

    def sensor_to_process(self) -> Dict[str, str]:
        return {
            str(s["id"]): str(s["process_id"])
            for s in self.all_sensors
            if s.get("enabled", True) and s.get("process_id")
        }

    def process_to_sensors(self) -> Dict[str, List[str]]:
        mapping: Dict[str, List[str]] = {}
        for s in self.all_sensors:
            if not s.get("enabled", True):
                continue
            pid = str(s.get("process_id", "") or "").strip()
            if not pid:
                continue
            mapping.setdefault(pid, []).append(str(s["id"]))
        return mapping

    def enabled_process_ids(self) -> List[str]:
        return list(self.process_to_sensors().keys())

    def camera_topics_for_hub(self) -> Tuple[List[str], List[str]]:
        """Return slot-aligned (camera_topics, camera_info_topics) for e2e_sensor_hub."""
        slot_entries: List[Tuple[int, str, str]] = []
        for s in self.all_sensors:
            if not s.get("enabled", True) or s.get("kind") != "camera":
                continue
            slot_raw = s.get("hub_slot")
            if slot_raw is None:
                continue
            slot = int(slot_raw)
            if 0 <= slot < 8:
                slot_entries.append(
                    (slot, str(s.get("topic", "") or ""), str(s.get("info_topic", "") or ""))
                )
        if not slot_entries:
            return [], []
        max_slot = max(idx for idx, _, _ in slot_entries)
        cam_topics = [""] * (max_slot + 1)
        info_topics = [""] * (max_slot + 1)
        for slot, topic, info_topic in slot_entries:
            cam_topics[slot] = topic
            info_topics[slot] = info_topic
        return cam_topics, info_topics

    def cam_topic_map_for_bridge(self) -> Dict[str, List[str]]:
        out: Dict[str, List[str]] = {}
        for s in self.all_sensors:
            if s.get("kind") != "camera" or not s.get("enabled", True):
                continue
            sid = str(s["id"])
            topics: List[str] = []
            cfg_topic = str(s.get("topic", "") or "").strip()
            if cfg_topic:
                topics.append(cfg_topic)
            default_topic = str(_CANONICAL_BY_ID[sid].get("topic", "") or "").strip()
            if default_topic and default_topic not in topics:
                topics.append(default_topic)
            out[sid] = topics
        return out

    def lidar_topics_for_bridge(self, default_lidar_topic: str) -> List[str]:
        topics: List[str] = []
        s = self.sensor_by_id("lidar_main")
        if s and s.get("enabled", True) and s.get("topic"):
            topics.append(str(s["topic"]).strip())
        for fallback in (default_lidar_topic, "/velodyne_points"):
            f = (fallback or "").strip()
            if f and f not in topics:
                topics.append(f)
        return topics

    def imu_topics_for_bridge(self) -> List[str]:
        topics: List[str] = []
        s = self.sensor_by_id("imu_raw")
        if s and s.get("enabled", True) and s.get("topic"):
            topics.append(str(s["topic"]).strip())
        for fallback in ("/novatel/oem7/imu/data", "/sensing/imu/imu_data"):
            if fallback not in topics:
                topics.append(fallback)
        return topics

    def gnss_topics_for_bridge(self) -> List[str]:
        topics: List[str] = []
        s = self.sensor_by_id("gnss_rx")
        if s and s.get("enabled", True) and s.get("topic"):
            topics.append(str(s["topic"]).strip())
        for fallback in ("/novatel/oem7/fix", "/sensing/gnss/ublox/nav_sat_fix"):
            if fallback not in topics:
                topics.append(fallback)
        return topics

    def radar_topics_for_bridge(self, default_radar_topic: str) -> List[str]:
        topics: List[str] = []
        s = self.sensor_by_id("radar_front")
        if s and s.get("enabled", True) and s.get("topic"):
            topics.append(str(s["topic"]).strip())
        for fallback in (default_radar_topic, "/radar_1/radar_tracks", "/sensing/radar/front_center/tracks"):
            f = (fallback or "").strip()
            if f and f not in topics:
                topics.append(f)
        return topics

    def pacmod_namespace(self) -> str:
        s = self.sensor_by_id("vehicle_can")
        topic = str(s.get("topic", "") if s else "").strip()
        if topic.startswith("/"):
            parts = topic.strip("/").split("/")
            if len(parts) >= 2:
                return "/" + parts[0]
        return "/pacmod"

    def apply_patch(self, patch: Dict[str, Any]) -> None:
        if "profile_name" in patch and patch["profile_name"]:
            self.profile_name = str(patch["profile_name"]).strip()
        if "viewport" in patch and isinstance(patch["viewport"], dict):
            self.viewport = _normalize_viewport(patch["viewport"], self.viewport)

        sensors_patch = patch.get("sensors")
        if isinstance(sensors_patch, dict):
            for sid, item in sensors_patch.items():
                target = self.sensor_by_id(str(sid))
                if target is None or not isinstance(item, dict):
                    continue
                _merge_sensor_item(target, item)
        elif isinstance(sensors_patch, list):
            for item in sensors_patch:
                if not isinstance(item, dict) or "id" not in item:
                    continue
                target = self.sensor_by_id(str(item["id"]))
                if target is None:
                    continue
                _merge_sensor_item(target, item)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "config_path": self.config_path,
            "profile_name": self.profile_name,
            "viewport": dict(self.viewport),
            "sensors": [dict(s) for s in self.all_sensors],
            "enabled_ids": self.enabled_ids(),
        }

    def to_file_dict(self) -> Dict[str, Any]:
        sensors_map: Dict[str, Dict[str, Any]] = {}
        for s in self.all_sensors:
            entry: Dict[str, Any] = {
                "enabled": bool(s.get("enabled", True)),
                "label": str(s.get("label", s["id"])),
            }
            if s.get("process_id"):
                entry["process_id"] = str(s["process_id"])
            if s.get("topic"):
                entry["topic"] = str(s["topic"])
            if s.get("info_topic"):
                entry["info_topic"] = str(s["info_topic"])
            entry["target_fps"] = float(s.get("target_fps", 10.0))
            if s.get("hub_slot") is not None:
                entry["hub_slot"] = int(s["hub_slot"])
            sensors_map[str(s["id"])] = entry
        return {
            "profile_name": self.profile_name,
            "viewport": dict(self.viewport),
            "sensors": sensors_map,
        }


def _merge_sensor_item(target: Dict[str, Any], item: Dict[str, Any]) -> None:
    if "enabled" in item:
        target["enabled"] = bool(item["enabled"])
    if "label" in item and item["label"] is not None:
        lbl = str(item["label"]).strip()
        if lbl:
            target["label"] = lbl
    if "process_id" in item and item["process_id"] is not None:
        target["process_id"] = str(item["process_id"]).strip()
    if "topic" in item and item["topic"] is not None:
        target["topic"] = str(item["topic"]).strip()
    if "info_topic" in item and item["info_topic"] is not None:
        target["info_topic"] = str(item["info_topic"]).strip()
    if "target_fps" in item and item["target_fps"] is not None:
        try:
            target["target_fps"] = max(0.5, float(item["target_fps"]))
        except (TypeError, ValueError):
            pass
    if "hub_slot" in item and item["hub_slot"] is not None:
        try:
            slot = int(item["hub_slot"])
            if 0 <= slot < 8:
                target["hub_slot"] = slot
        except (TypeError, ValueError):
            pass


def load_sensor_config(path: Optional[str]) -> SensorProfileConfig:
    """Load a sensor profile from YAML/JSON, or return all-10-enabled defaults."""
    if not path or str(path).strip().lower() in ("", "all", "default"):
        return SensorProfileConfig()

    cfg_path = Path(str(path)).expanduser().resolve()
    raw_text = cfg_path.read_text(encoding="utf-8")
    if cfg_path.suffix.lower() == ".json":
        parsed = json.loads(raw_text)
    else:
        import yaml  # Lazy import so offline JSON/default usage has zero PyYAML dependency.
        parsed = yaml.safe_load(raw_text)

    if not isinstance(parsed, dict):
        raise ValueError(f"Sensor config '{cfg_path}' must be a mapping at top level.")

    profile_name = str(parsed.get("profile_name") or cfg_path.stem)
    viewport = _normalize_viewport(parsed.get("viewport"))

    raw_sensors = parsed.get("sensors")
    ordered: List[Dict[str, Any]] = []
    seen: set[str] = set()
    if isinstance(raw_sensors, dict):
        for sid, item in raw_sensors.items():
            sid_s = str(sid)
            if sid_s not in _CANONICAL_BY_ID:
                continue
            merged = dict(_CANONICAL_BY_ID[sid_s])
            if isinstance(item, dict):
                _merge_sensor_item(merged, item)
            elif isinstance(item, bool):
                merged["enabled"] = item
            ordered.append(merged)
            seen.add(sid_s)
    elif isinstance(raw_sensors, list):
        for item in raw_sensors:
            if not isinstance(item, dict):
                continue
            sid_s = str(item.get("id", ""))
            if sid_s not in _CANONICAL_BY_ID:
                continue
            merged = dict(_CANONICAL_BY_ID[sid_s])
            _merge_sensor_item(merged, item)
            ordered.append(merged)
            seen.add(sid_s)

    # Append any omitted canonical sensors as disabled when a file explicitly lists sensors,
    # so partial configs cleanly declare only what's mounted while UI can still toggle others on.
    omitted_default_enabled = not isinstance(raw_sensors, (dict, list))
    for base in CANONICAL_SENSORS:
        if base["id"] not in seen:
            entry = dict(base)
            entry["enabled"] = omitted_default_enabled
            ordered.append(entry)

    return SensorProfileConfig(
        config_path=str(cfg_path),
        profile_name=profile_name,
        viewport=viewport,
        all_sensors=ordered,
    )


def save_sensor_config(cfg: SensorProfileConfig, path: str) -> str:
    """Persist sensor profile config to YAML or JSON."""
    out_path = Path(str(path)).expanduser().resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = cfg.to_file_dict()
    if out_path.suffix.lower() == ".json":
        out_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    else:
        import yaml
        out_path.write_text(
            yaml.safe_dump(payload, sort_keys=False, allow_unicode=True),
            encoding="utf-8",
        )
    cfg.config_path = str(out_path)
    return str(out_path)
