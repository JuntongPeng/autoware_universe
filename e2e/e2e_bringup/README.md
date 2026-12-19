# e2e_bringup

Minimal Autoware launch & configuration package for running End-to-End (E2E) driving middleware on an Autoware-based test car.

## Retained vs Dropped Nodes

**Retained (map-free, perception-object-free):**
- `autoware_imu_corrector` (`correct_for_dynamic_bias: false` — drops NDT-dependent `gyro_bias_estimator`)
- `autoware_trajectory_follower_node` (`controller_node_exe`, MPC lateral + PID longitudinal @ 33.3 Hz in `odom` frame)
- `autoware_control_command_gate` (`control_command_gate_node`, sources `11: stop`, `12: main`, `22: in_lane_stop`)
- `autoware_mrm_steering_hold_stop_operator` (`moderate: -3.0/-5.0`, `emergency: -6.0/-20.0`)
- `autoware_autonomous_emergency_braking` (`check_autoware_state: false`, raw pointcloud + IMU path)
- `autoware_raw_vehicle_cmd_converter` (calibrated `accel_map.csv`/`brake_map.csv` + VGR/`steer_map`, `use_vehicle_adaptor: false`)
- `autoware_topic_relay_controller` (`/control/command/actuation_cmd` -> `/vehicle/dbw/actuation_cmd`)
- `e2e_safety_supervisor` (100 Hz kinematic gate, hazard monitors, 3-stage DBW interlocks, gear logic)

**Dropped:** `autoware_default_adapi_universe`, `autoware_diagnostic_graph_*`, `autoware_driving_mode_manager`, `autoware_operation_mode_transition_manager`, `autoware_shift_decider`, `autoware_stop_mode_operator`, HD-map/perception safety checkers (`lane_departure_checker`, `collision_detector`, `spheric_collision_detector`, `predicted_path_checker`).

## Repo-Verified Bugs Fixed / Handled

1. **Bug 1 (`control_command_filter` clips MRM emergency braking):**
   `control/autoware_control_command_gate/src/common/control_command_filter.cpp` clamps symmetrically to `±lon_acc_lim_for_lon_vel` / `±lon_jerk_lim_for_lon_acc`. Stock defaults (`5.0`/`4.0` m/s², `5.0`/`4.0` m/s³) clip `-6.0 m/s² / -20.0 m/s³` emergency braking. `config/control_command_gate.e2e.param.yaml` raises `nominal_filter` to `6.5 m/s²` and `25.0 m/s³` (while `e2e_safety_supervisor` enforces `5.0 m/s² / 8.0 m/s³` on E2E trajectories).
2. **Bug 2 (`InLaneStopTrigger` field name):**
   `system/autoware_mrm_steering_hold_stop_operator/src/mrm_steering_hold_stop_operator_node.cpp:87` reads `msg->trigger` (`bool`), not `msg->active`.
3. **Startup `TimeoutDiag` tick (`control_command_gate`):**
   `TimeoutDiag` initializes to `STALE(3) >= ERROR(2)` and only updates on the `0.5s` diagnostic timer. Stream finite commands on `stop`, `main`, and `in_lane_stop` for `>=0.5s` before calling `~/source/change`.
4. **`autoware_topic_relay_controller` default state:**
   Stock `topic_relay_controller_node.cpp:23` initializes `is_relaying_(true)`. Keep `launch_dbw_actuation_path:=false` in `DBW_DISCONNECTED`, and have `e2e_safety_supervisor` call `/e2e/actuation_relay/operate {relay_on: false}` immediately on startup in `DBW_STANDBY`.
5. **Network Isolation:**
   `launch/e2e_minimal_vehicle.launch.xml` sets `ROS_LOCALHOST_ONLY=1` and `CYCLONEDDS_URI` to `config/cyclonedds_localhost.xml` (loopback `lo` only) so LAN inference traffic never stalls 33 Hz vehicle control.
