"""CLI entrypoint for e2e_orchestrator (uses uvicorn --ws wsproto)."""

from __future__ import annotations

import argparse
from pathlib import Path
import uvicorn

from .server import create_app


def main() -> None:
    parser = argparse.ArgumentParser(description="E2E Driving Middleware Orchestrator & Cockpit Server")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--agent-url", default="http://127.0.0.1:8420")
    parser.add_argument("--bag-dir", default="/tmp/e2e_bags")
    parser.add_argument("--safety-lib", default="/tmp/e2e_build/lib/libe2e_safety_supervisor.so")
    parser.add_argument("--mode", choices=["hil", "ros2"], default="ros2")
    parser.add_argument("--lidar-topic", default="/sensing/lidar/top/pointcloud_before_sync")
    parser.add_argument("--camera-compressed", action="store_true")
    parser.add_argument("--sensor-config", default="")
    args = parser.parse_args()

    sensor_cfg = args.sensor_config.strip()
    if not sensor_cfg and args.mode == "ros2":
        default_yaml = Path(__file__).resolve().parent.parent.parent / "e2e_bringup" / "config" / "sensors.yaml"
        if default_yaml.is_file():
            sensor_cfg = str(default_yaml)

    app = create_app(
        agent_url=args.agent_url,
        bag_dir=args.bag_dir,
        safety_lib_path=args.safety_lib,
        mode=args.mode,
        lidar_topic=args.lidar_topic,
        camera_compressed=args.camera_compressed,
        sensor_config=sensor_cfg or None,
    )
    uvicorn.run(app, host=args.host, port=args.port, ws="wsproto", log_level="info")


if __name__ == "__main__":
    main()
