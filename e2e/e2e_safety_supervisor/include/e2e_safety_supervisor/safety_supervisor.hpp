// Copyright 2026 E2E Middleware Project.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef E2E_SAFETY_SUPERVISOR__SAFETY_SUPERVISOR_HPP_
#define E2E_SAFETY_SUPERVISOR__SAFETY_SUPERVISOR_HPP_

#include <e2e_proto/e2e_proto.hpp>

#include "e2e_safety_supervisor/c_api.h"

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace e2e::safety
{

// Standard Autoware message constants used without pulling ROS 2 headers into core.
inline constexpr uint8_t kControlModeNoCommand = 0;
inline constexpr uint8_t kControlModeAutonomous = 1;
inline constexpr uint8_t kControlModeManual = 4;
inline constexpr uint8_t kControlModeDisengaged = 5;

inline constexpr uint8_t kOpModeStop = 1;
inline constexpr uint8_t kOpModeAutonomous = 2;

inline constexpr uint8_t kHazardDisable = 1;
inline constexpr uint8_t kHazardEnable = 2;
inline constexpr uint8_t kTurnDisable = 1;

inline constexpr uint8_t kDiagOk = 0;
inline constexpr uint8_t kDiagWarn = 1;
inline constexpr uint8_t kDiagError = 2;
inline constexpr uint8_t kDiagStale = 3;

inline constexpr uint16_t kGateBuiltin = E2E_GATE_SRC_BUILTIN;
inline constexpr uint16_t kGateStop = E2E_GATE_SRC_STOP;
inline constexpr uint16_t kGateMain = E2E_GATE_SRC_MAIN;
inline constexpr uint16_t kGateInLaneStop = E2E_GATE_SRC_IN_LANE_STOP;

inline constexpr uint8_t kGearNone = E2E_GEAR_NONE;
inline constexpr uint8_t kGearNeutral = E2E_GEAR_NEUTRAL;
inline constexpr uint8_t kGearDrive = E2E_GEAR_DRIVE;
inline constexpr uint8_t kGearReverse = E2E_GEAR_REVERSE;
inline constexpr uint8_t kGearPark = E2E_GEAR_PARK;

namespace WarnFlags
{
inline constexpr uint32_t kTrajAge = 1u << 0;
inline constexpr uint32_t kAeb = 1u << 1;
inline constexpr uint32_t kRadarTtc = 1u << 2;
inline constexpr uint32_t kLeaseLost = 1u << 3;
inline constexpr uint32_t kTrajRejected = 1u << 4;
}  // namespace WarnFlags

struct SupervisorConfig
{
  // Vehicle geometry (used for curvature & radar corridor checks)
  double wheel_base_m{2.79};
  double vehicle_width_m{1.92};
  double max_steer_angle_rad{0.61};

  // Kinematic trajectory gate thresholds
  double v_min_mps{-3.0};
  double v_max_mps{25.0};
  double reverse_ego_speed_guard_mps{0.3};
  double max_abs_accel_mps2{5.0};
  double max_abs_jerk_mps3{8.0};
  double max_ego_lat_offset_m{1.5};
  double max_ego_yaw_dev_rad{0.5};
  double max_jump_1s_m{1.5};

  // Age limits [ms]: TRT default (350 warn / 400 reject / 500 MRM); VLA (600 / 600 / 750)
  double traj_warn_age_ms{350.0};
  double traj_reject_age_ms{400.0};
  double traj_mrm_timeout_ms{500.0};
  double single_frame_hold_ms{250.0};

  // Monitor freshness & transition timings [ns]
  uint64_t odom_stale_ns{100'000'000ULL};
  uint64_t aeb_stale_ns{500'000'000ULL};
  uint64_t transition_ramp_ns{1'200'000'000ULL};
  uint64_t radar_stale_ns{500'000'000ULL};

  // Stop & gear thresholds
  float stop_hold_accel_mps2{-1.5f};
  double reverse_standstill_speed_mps{0.1};
  uint64_t reverse_standstill_ns{500'000'000ULL};
  double park_standstill_speed_mps{0.05};
  uint64_t park_standstill_ns{2'000'000'000ULL};
  double mrm_reset_speed_mps{0.05};
  bool auto_park_on_mrm_stop{false};

  // Radar Doppler TTC shield
  double radar_max_range_m{30.0};
  double radar_emerg_range_m{15.0};
  double radar_corridor_margin_m{0.4};
  double radar_min_closing_mps{0.5};
  double radar_clutter_mps{0.5};
  double radar_ttc_warn_s{2.2};
  double radar_ttc_emerg_s{1.2};
  uint32_t radar_emerg_consec_frames{2};

  // Static extrinsic transform radar -> base_link (row-major 3x3 rotation + translation)
  std::array<double, 9> R_baselink_radar{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  std::array<double, 3> t_baselink_radar{3.5, 0.0, 0.5};
};

struct EgoState
{
  bool received{false};
  uint64_t stamp_ns{0};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double steer_rad{0.0};
  uint8_t control_mode_report{kControlModeNoCommand};
};

struct GateStatusInput
{
  bool timeout_stop_ok{false};
  bool timeout_main_ok{false};
  bool timeout_in_lane_stop_ok{false};
  bool diag_tick_elapsed{false};
  bool reported_source_valid{false};
  uint16_t reported_source_id{kGateBuiltin};
  bool stop_streaming_ok{false};
};

struct ModelHealthInput
{
  bool warmed_up{false};
  bool agent_lease_ok{false};
  uint32_t valid_modality_mask{0};
  uint32_t required_modality_mask{ModalityMask::EGO_ODOM};
};

struct RadarTargetInput
{
  uint64_t frame_id{0};
  uint64_t stamp_ns{0};
  double pos_x_radar{0.0};
  double pos_y_radar{0.0};
  double pos_z_radar{0.0};
  double vel_x_radar{0.0};
  double vel_y_radar{0.0};
  double vel_z_radar{0.0};
  double v_radial{0.0};
};

struct AebDiagInput
{
  bool present{false};
  uint64_t stamp_ns{0};
  uint8_t level{kDiagStale};
};

class SafetySupervisor
{
public:
  explicit SafetySupervisor(SupervisorConfig cfg = {});

  void set_config(const SupervisorConfig & cfg);
  SupervisorConfig get_config() const;

  // Apply preset E2E age budgets (TRT: 350/400/500ms, VLA: 600/600/750ms).
  void set_vla_age_profile(bool is_vla);

  void update_ego(const EgoState & ego);
  void update_gate_ready(const GateStatusInput & gate);
  void update_model_health(const ModelHealthInput & health);
  void set_aeb_status(const AebDiagInput & aeb);

  // Validates trajectory against kinematic gate. Returns true if accepted & published.
  bool feed_trajectory(uint64_t now_ns, const TrajectoryMsg & traj);

  // Transforms both position and velocity into base_link using R_baselink_radar,
  // filters static Doppler clutter, and updates consecutive TTC trigger streak.
  void feed_radar_target(const RadarTargetInput & target);

  // Zero-debounce driver override check. Preempts AUTO and MRM_STOP immediately.
  void set_human_override(uint64_t now_ns, bool override_active, uint8_t control_mode_report);

  bool request_dbw_stage(uint64_t now_ns, DbwStage target_stage, bool confirm);
  bool request_mode(uint64_t now_ns, SupervisorState target_state);
  void trigger_estop(uint64_t now_ns, MrmProfile profile);
  bool reset_mrm(uint64_t now_ns);

  // Advances 100 Hz monitors, transition ramp, hold timers, and gear logic.
  void step(uint64_t now_ns);

  E2ESupervisorSnapshot get_snapshot() const;
  std::optional<TrajectoryMsg> get_last_accepted_trajectory() const;

private:
  uint32_t evaluate_pre_arm_mask_locked(uint64_t now_ns, bool * out_all_ok) const;
  bool validate_trajectory_locked(
    uint64_t now_ns, const TrajectoryMsg & traj, std::string & reject_reason,
    float & out_age_ms, float & out_max_kappa, float & out_lat_off, float & out_yaw_dev) const;
  void enter_mrm_locked(uint64_t now_ns, MrmProfile profile, const char * reason);
  void drop_to_manual_override_locked(uint64_t now_ns, const char * reason);
  void enter_auto_locked(uint64_t now_ns);
  void set_standby_safe_outputs_locked(SupervisorState next_state);
  void finalize_radar_frame_locked(uint64_t stamp_ns);
  void update_gear_logic_locked(uint64_t now_ns);
  void update_standstill_timers_locked(uint64_t now_ns);
  void update_warn_flags_locked(uint64_t now_ns);

  static double interp_lateral_at_time(const TrajectoryMsg & traj, double target_t_s);

  mutable std::mutex mutex_;
  SupervisorConfig cfg_;

  // Inputs
  EgoState ego_;
  GateStatusInput gate_in_;
  ModelHealthInput model_in_;
  AebDiagInput aeb_in_;
  bool human_override_active_{false};

  // Core state
  DbwStage dbw_stage_{DbwStage::DISCONNECTED};
  SupervisorState state_{SupervisorState::DISCONNECTED};
  MrmProfile mrm_profile_{MrmProfile::NONE};
  bool relay_on_{false};
  uint16_t gate_source_id_{kGateBuiltin};
  bool transition_filter_{false};
  bool in_lane_stop_trigger_{false};  // Bug 2: InLaneStopTrigger.trigger
  uint8_t op_mode_{kOpModeStop};
  bool op_mode_autoware_enabled_{false};
  uint8_t gear_cmd_{kGearNone};
  uint8_t hazard_lights_cmd_{kHazardDisable};
  uint8_t turn_indicators_cmd_{kTurnDisable};
  bool override_latched_{false};
  bool estop_latched_{false};

  uint64_t auto_engage_start_ns_{0};
  uint64_t last_step_ns_{0};

  // Standstill timers for reverse & auto-park logic
  std::optional<uint64_t> rev_standstill_start_ns_;
  std::optional<uint64_t> park_standstill_start_ns_;

  // Trajectory gate state
  std::optional<TrajectoryMsg> last_accepted_traj_;
  uint64_t last_accepted_traj_ns_{0};
  uint64_t last_capture_timestamp_ns_{0};
  uint64_t accepted_traj_count_{0};
  uint64_t rejected_traj_count_{0};
  bool last_traj_valid_{false};
  float last_traj_age_ms_{0.0f};
  float last_max_curvature_{0.0f};
  float last_ego_lat_offset_m_{0.0f};
  float last_ego_yaw_dev_rad_{0.0f};
  std::string last_traj_reject_reason_;

  // Radar Doppler TTC tracker
  bool radar_frame_active_{false};
  uint64_t active_radar_frame_id_{0};
  uint64_t last_radar_stamp_ns_{0};
  double active_frame_min_ttc_s_{999.0};
  bool active_frame_had_emerg_{false};
  bool active_frame_had_warn_{false};
  uint32_t radar_emerg_streak_{0};
  bool radar_ttc_warn_{false};
  bool radar_ttc_emerg_{false};
  double min_radar_ttc_s_{999.0};

  // Diagnostics & fault state
  uint32_t last_pre_arm_mask_{0};
  bool last_pre_arm_ok_{false};
  uint32_t warn_flags_{0};
  std::string fault_reason_;
};

}  // namespace e2e::safety

#endif  // E2E_SAFETY_SUPERVISOR__SAFETY_SUPERVISOR_HPP_
