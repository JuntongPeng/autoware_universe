# E2E Middleware & Data Collection — Known Issues

Updated: 2026-12-19

## Verification Status (On-Vehicle Test)

Verified working on the vehicle (`feat/e2e-middleware`):
- **VimbaX Camera 0 (Front Wide)** `/camera0/image_raw/compressed` + `camera_info`: **11.3 Hz** (valid JPEG payloads in MCAP).
- **VimbaX Camera 1 (Front Tele)** `/camera1/image_raw/compressed` + `camera_info`: **11.3 Hz**.
- **Velodyne VLP-32C** `/velodyne_points`: **10.0 Hz** (verified in `20261219_235303_manual_data_collection.mcap`; intentionally turned off by operator for the subsequent road-test runs).
- **NovAtel OEM7 IMU + GNSS**: `imu/data` **100.0 Hz**, `imu/data_raw` **200.0 Hz**, `fix` & `inspva` **50.0 Hz**.
- **Delphi ESR Radar** `/radar_1/radar_tracks`: publishing live on `can0` (topic alignment updated).
- **PACMod3 (partial)** on `can1`: `vehicle_speed_rpt` (verified 0–15.38 m/s / 55.4 km/h), `wheel_speed_rpt`, `shift_rpt`, `shift_aux_rpt` at **29.4 Hz**.
- **Streaming MCAP v0 Recorder**: `MANUAL` / `SHADOW_CONTINUOUS` stream directly to disk in O(1) RAM; latest 464.1 s road-test bag (`20261220_000620_manual_data_collection.mcap`, 9.67 GB, 20.84 MB/s, 264,018 msgs) passed magic/DataEnd/Statistics/Footer integrity checks.
- **Automated Tests**: `e2e_sensor_hub` 7/7, `e2e_recorder` 5/5, `e2e_safety_supervisor` 6/6, `e2e_orchestrator` 14/14.

---

## Remaining Open Issues

### 1. PACMod3 Steering / Brake / Accel / Global CAN reports missing on `can1` (High)
- **Observed**: Across all 6 road-test MCAP bags (including `20261220_000620_manual_data_collection.mcap` driven up to 55.4 km/h), the following topics had **0 messages**:
  - `/pacmod/steering_rpt`, `/pacmod/steering_aux_rpt`
  - `/pacmod/brake_rpt`, `/pacmod/brake_aux_rpt`
  - `/pacmod/accel_rpt`, `/pacmod/accel_aux_rpt`
  - `/pacmod/global_rpt`, `/pacmod/turn_rpt`
  - Meanwhile, `/pacmod/vehicle_speed_rpt`, `/pacmod/wheel_speed_rpt`, `/pacmod/shift_rpt`, `/pacmod/shift_aux_rpt` recorded cleanly at 29.4 Hz.
- **Evidence**: `e2e_recorder` and `e2e_orchestrator_bridge` subscriptions and QoS match the publisher (`RELIABLE` / `VOLATILE`). Running `candump can1` on the live bus showed CAN IDs `0x100/104/128/12C/130/228/324/328/400/407/416/419/41A/41B/41F/422/600` and **no** `0x200` (accel), `0x204` (brake), or `0x22C` (steering) frames. `/pacmod/all_system_statuses` only listed `Shifter`.
- **Root Cause**: Hardware/vehicle-side (PACMod3 steering/brake/accel boards not reporting on `can1`, e.g., DBW sub-modules unpowered or wired to a different CAN interface).
- **Next Steps**:
  1. Check vehicle DBW/PACMod3 power/enable switches and inspect `can0`/`can2`/`can3` (or vehicle gateway docs) for steering/brake/throttle CAN IDs.
  2. In `e2e/e2e_orchestrator/e2e_orchestrator/ros_bridge.py`, also record `vehicle_can` topic hits on `/pacmod/vehicle_speed_rpt` as a fallback so `vehicle_can` reports live FPS even when steering frames are absent.

### 2. MCAP `ros2msg` schema definitions are empty (Medium)
- **Observed**: In `e2e/e2e_recorder/src/recorder_ros_node.cpp`, `register_schema(type_name, "ros2msg", {})` writes the schema name and encoding with an empty byte vector `{}`.
- **Impact**: Files are valid MCAP v0 with complete CDR payloads and CRC32 (decodable with ROS 2 message definitions), but dragging `.mcap` directly into **Foxglove Studio** cannot decode payloads without embedded transitive `.msg` schema text.
- **Next Steps**: Load and embed full transitive `.msg` definitions from `ament_index_cpp` (or record via `rosbag2_cpp` MCAP storage plugin) when registering each ROS 2 schema.

### 3. Single-file continuous MCAP lacks auto-split rotation (Medium)
- **Observed**: `MANUAL` / `SHADOW_CONTINUOUS` stream continuously into one `.mcap` file and write `DataEnd` / `Summary` / `Footer` on `STOP`.
- **Impact**: RAM usage stays constant (safe for long drives), but an unexpected power loss before clicking `STOP` leaves the trailing `Footer`/`Summary` unwritten.
- **Next Steps**: Add optional time/size-based auto-split rotation (e.g., every 120 s or 2 GB) in `RingRecorder`.

### 4. VimbaX GigE occasional dropped frames & low kernel UDP buffer (Low)
- **Observed**: Occasional `[WARN] Frame with status -1 received` / `1 frames missing` logged by both `vimbax_camera0` and `vimbax_camera1`. Kernel `net.core.rmem_max` is `212992` (host sysctl not modified due to workspace scope boundary).
- **Mitigations Applied**: `ProcessManager` now uses `bash -c`, skips duplicate workspace sourcing, and locks `GENICAM_GENTL64_PATH` to `/home/dev/Downloads/VimbaX_2025-1/cti` only (avoiding legacy Vimba 6.0 CTI timeouts). `cyclonedds_localhost.xml` uses `max="10MB"` instead of `min="10MB"`.
- **Next Steps**: If GigE frame drops increase under full load, tune `StreamBytesPerSecond` / `AcquisitionFrameRateAbs` in System Control Center -> VimbaX Live GenICam Tuning, or raise host `net.core.rmem_max` manually outside this repo.

### 5. Model inference not yet deployed (Info)
- **Observed**: No trained E2E model weights are deployed yet. `e2e_agentd` `vla_async_demo_v1` preflight correctly fails on the host RTX A4000 (requires 16384 MB VRAM vs ~15517 MB free).
- **Next Steps**: Deploy quantized/smaller TensorRT checkpoint when model artifacts are ready.
