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

#include "e2e_safety_supervisor/safety_supervisor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace e2e::safety
{

namespace
{

void copy_cstr(char * dst, size_t dst_size, const std::string & src) noexcept
{
  if (dst == nullptr || dst_size == 0) {
    return;
  }
  const size_t n = std::min(dst_size - 1u, src.size());
  if (n > 0) {
    std::memcpy(dst, src.data(), n);
  }
  dst[n] = '\0';
}

bool is_waypoint_finite(const Waypoint2D & p) noexcept
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw) &&
         std::isfinite(p.vx) && std::isfinite(p.ax) && std::isfinite(p.time_from_start_s);
}

struct PoseAtTime
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

PoseAtTime sample_pose_at_time(const TrajectoryMsg & traj, double target_t_s)
{
  const auto & pts = traj.points;
  if (pts.size() == 1 || target_t_s <= static_cast<double>(pts.front().time_from_start_s)) {
    return {pts.front().x, pts.front().y, pts.front().yaw};
  }
  if (target_t_s >= static_cast<double>(pts.back().time_from_start_s)) {
    return {pts.back().x, pts.back().y, pts.back().yaw};
  }
  for (size_t i = 1; i < pts.size(); ++i) {
    const double t0 = static_cast<double>(pts[i - 1].time_from_start_s);
    const double t1 = static_cast<double>(pts[i].time_from_start_s);
    if (target_t_s <= t1) {
      const double dt = t1 - t0;
      const double alpha = (dt > 1e-6) ? std::clamp((target_t_s - t0) / dt, 0.0, 1.0) : 0.0;
      const double dyaw = wrap_angle_d(static_cast<double>(pts[i].yaw) - pts[i - 1].yaw);
      return {
        pts[i - 1].x + (pts[i].x - pts[i - 1].x) * alpha,
        pts[i - 1].y + (pts[i].y - pts[i - 1].y) * alpha,
        wrap_angle_d(pts[i - 1].yaw + dyaw * alpha)};
    }
  }
  return {pts.back().x, pts.back().y, pts.back().yaw};
}

}  // namespace

SafetySupervisor::SafetySupervisor(SupervisorConfig cfg) : cfg_(cfg) {}

void SafetySupervisor::set_config(const SupervisorConfig & cfg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  cfg_ = cfg;
}

SupervisorConfig SafetySupervisor::get_config() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return cfg_;
}

void SafetySupervisor::set_vla_age_profile(bool is_vla)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (is_vla) {
    cfg_.traj_warn_age_ms = 550.0;
    cfg_.traj_reject_age_ms = 600.0;
    cfg_.traj_mrm_timeout_ms = 750.0;
  } else {
    cfg_.traj_warn_age_ms = 350.0;
    cfg_.traj_reject_age_ms = 400.0;
    cfg_.traj_mrm_timeout_ms = 500.0;
  }
}

void SafetySupervisor::update_ego(const EgoState & ego)
{
  std::lock_guard<std::mutex> lock(mutex_);
  ego_ = ego;
  ego_.received = true;
}

void SafetySupervisor::update_gate_ready(const GateStatusInput & gate)
{
  std::lock_guard<std::mutex> lock(mutex_);
  gate_in_ = gate;
}

void SafetySupervisor::update_model_health(const ModelHealthInput & health)
{
  std::lock_guard<std::mutex> lock(mutex_);
  model_in_ = health;
}

void SafetySupervisor::set_aeb_status(const AebDiagInput & aeb)
{
  std::lock_guard<std::mutex> lock(mutex_);
  aeb_in_ = aeb;
  if (aeb_in_.present && aeb_in_.level >= kDiagError) {
    if (state_ == SupervisorState::AUTO) {
      enter_mrm_locked(aeb_in_.stamp_ns, MrmProfile::EMERGENCY, "AEB_EMERGENCY_STOP");
    } else if (
      state_ == SupervisorState::MRM_STOP && mrm_profile_ == MrmProfile::MODERATE) {
      enter_mrm_locked(aeb_in_.stamp_ns, MrmProfile::EMERGENCY, "AEB_EMERGENCY_STOP");
    }
  }
}

double SafetySupervisor::interp_lateral_at_time(const TrajectoryMsg & traj, double target_t_s)
{
  const auto p = sample_pose_at_time(traj, target_t_s);
  return p.y;
}

bool SafetySupervisor::validate_trajectory_locked(
  uint64_t now_ns, const TrajectoryMsg & traj, std::string & reject_reason,
  float & out_age_ms, float & out_max_kappa, float & out_lat_off, float & out_yaw_dev) const
{
  out_age_ms = 0.0f;
  out_max_kappa = 0.0f;
  out_lat_off = 0.0f;
  out_yaw_dev = 0.0f;

  // 1. Structural check
  if (traj.points.size() < 2u) {
    reject_reason = "TOO_FEW_POINTS";
    return false;
  }
  if (traj.capture_timestamp_ns == 0u || now_ns < traj.capture_timestamp_ns) {
    reject_reason = "INVALID_CAPTURE_STAMP";
    return false;
  }

  for (const auto & p : traj.points) {
    if (!is_waypoint_finite(p)) {
      reject_reason = "NON_FINITE_WAYPOINT";
      return false;
    }
  }

  // 2. End-to-end age check (immune to remote LAN clock skew)
  const double age_ms = static_cast<double>(now_ns - traj.capture_timestamp_ns) * 1e-6;
  out_age_ms = static_cast<float>(age_ms);
  if (age_ms > cfg_.traj_reject_age_ms) {
    reject_reason = "TRAJ_AGE_EXCEEDED";
    return false;
  }

  // 3. Velocity, reverse guard, accel, jerk, curvature
  const double kappa_max = std::tan(cfg_.max_steer_angle_rad) / std::max(cfg_.wheel_base_m, 0.5);
  double max_kappa = 0.0;

  for (size_t i = 0; i < traj.points.size(); ++i) {
    const auto & p = traj.points[i];
    if (p.vx < cfg_.v_min_mps || p.vx > cfg_.v_max_mps) {
      reject_reason = "VELOCITY_LIMIT";
      return false;
    }
    if (ego_.received && ego_.vx > cfg_.reverse_ego_speed_guard_mps && p.vx < -0.1f) {
      reject_reason = "REVERSE_WHILE_MOVING";
      return false;
    }
    if (std::abs(static_cast<double>(p.ax)) > cfg_.max_abs_accel_mps2) {
      reject_reason = "ACCEL_LIMIT";
      return false;
    }

    if (i > 0) {
      const auto & prev = traj.points[i - 1];
      const double dt = static_cast<double>(p.time_from_start_s) - prev.time_from_start_s;
      if (dt < -1e-4) {
        reject_reason = "NON_MONOTONIC_TIME";
        return false;
      }
      if (dt >= 0.02) {
        const double dv_dt = std::abs((static_cast<double>(p.vx) - prev.vx) / dt);
        if (dv_dt > cfg_.max_abs_accel_mps2 + 1e-3) {
          reject_reason = "DVDT_ACCEL_LIMIT";
          return false;
        }
        const double da_dt = std::abs((static_cast<double>(p.ax) - prev.ax) / dt);
        if (da_dt > cfg_.max_abs_jerk_mps3 + 1e-3) {
          reject_reason = "JERK_LIMIT";
          return false;
        }
      }

      const double ds = std::hypot(
        static_cast<double>(p.x) - prev.x, static_cast<double>(p.y) - prev.y);
      if (ds >= 0.1) {
        const double dyaw = std::abs(wrap_angle_d(static_cast<double>(p.yaw) - prev.yaw));
        const double kappa = dyaw / ds;
        max_kappa = std::max(max_kappa, kappa);
        if (kappa > kappa_max) {
          out_max_kappa = static_cast<float>(max_kappa);
          reject_reason = "CURVATURE_LIMIT";
          return false;
        }
      }
    }
  }
  out_max_kappa = static_cast<float>(max_kappa);

  // 4. Ego lateral offset & yaw deviation continuity
  if (ego_.received) {
    size_t closest_idx = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < traj.points.size(); ++i) {
      const double dx = static_cast<double>(traj.points[i].x) - ego_.x;
      const double dy = static_cast<double>(traj.points[i].y) - ego_.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        closest_idx = i;
      }
    }
    const auto & cp = traj.points[closest_idx];
    const double dx = ego_.x - static_cast<double>(cp.x);
    const double dy = ego_.y - static_cast<double>(cp.y);
    const double lat_off = std::abs(-std::sin(cp.yaw) * dx + std::cos(cp.yaw) * dy);
    const double yaw_dev = std::abs(wrap_angle_d(ego_.yaw - static_cast<double>(cp.yaw)));
    out_lat_off = static_cast<float>(lat_off);
    out_yaw_dev = static_cast<float>(yaw_dev);

    if (lat_off > cfg_.max_ego_lat_offset_m) {
      reject_reason = "EGO_LATERAL_OFFSET";
      return false;
    }
    if (yaw_dev > cfg_.max_ego_yaw_dev_rad) {
      reject_reason = "EGO_YAW_DEVIATION";
      return false;
    }
  }

  // 5. Frame-to-frame lateral jump at t = 1.0s (ignores normal forward progress)
  if (last_accepted_traj_.has_value()) {
    const double max_common_t = std::min(
      1.0,
      std::min(
        static_cast<double>(last_accepted_traj_->points.back().time_from_start_s),
        static_cast<double>(traj.points.back().time_from_start_s)));
    const auto prev_p = sample_pose_at_time(*last_accepted_traj_, max_common_t);
    const auto curr_p = sample_pose_at_time(traj, max_common_t);
    const double jdx = curr_p.x - prev_p.x;
    const double jdy = curr_p.y - prev_p.y;
    const double lat_jump = std::abs(-std::sin(prev_p.yaw) * jdx + std::cos(prev_p.yaw) * jdy);
    if (lat_jump > cfg_.max_jump_1s_m) {
      reject_reason = "TRAJ_JUMP_1S";
      return false;
    }
  }

  reject_reason.clear();
  return true;
}

bool SafetySupervisor::feed_trajectory(uint64_t now_ns, const TrajectoryMsg & traj)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::string reason;
  float age_ms = 0.0f;
  float max_kappa = 0.0f;
  float lat_off = 0.0f;
  float yaw_dev = 0.0f;

  const bool ok = validate_trajectory_locked(
    now_ns, traj, reason, age_ms, max_kappa, lat_off, yaw_dev);

  last_traj_age_ms_ = age_ms;
  last_max_curvature_ = max_kappa;
  last_ego_lat_offset_m_ = lat_off;
  last_ego_yaw_dev_rad_ = yaw_dev;

  if (ok) {
    last_accepted_traj_ = traj;
    last_accepted_traj_ns_ = now_ns;
    last_capture_timestamp_ns_ = traj.capture_timestamp_ns;
    ++accepted_traj_count_;
    last_traj_valid_ = true;
    last_traj_reject_reason_.clear();
    return true;
  }

  ++rejected_traj_count_;
  last_traj_valid_ = false;
  last_traj_reject_reason_ = reason;

  // Single-frame hold guard: if hold expired in AUTO, trigger MRM_STOP immediately.
  if (state_ == SupervisorState::AUTO) {
    const double hold_ms =
      (last_accepted_traj_ns_ > 0 && now_ns >= last_accepted_traj_ns_)
        ? static_cast<double>(now_ns - last_accepted_traj_ns_) * 1e-6
        : 1e9;
    if (hold_ms > cfg_.single_frame_hold_ms) {
      enter_mrm_locked(now_ns, MrmProfile::MODERATE, "TRAJ_REJECT_TIMEOUT");
    }
  }
  return false;
}

void SafetySupervisor::finalize_radar_frame_locked(uint64_t /*stamp_ns*/)
{
  if (!radar_frame_active_) {
    return;
  }
  if (active_frame_had_emerg_) {
    // Already incremented when emergency target was seen in this frame.
    radar_ttc_emerg_ = (radar_emerg_streak_ >= cfg_.radar_emerg_consec_frames);
  } else {
    radar_emerg_streak_ = 0;
    radar_ttc_emerg_ = false;
  }
  radar_ttc_warn_ = active_frame_had_warn_;
  min_radar_ttc_s_ = active_frame_min_ttc_s_;
  radar_frame_active_ = false;
  active_frame_min_ttc_s_ = 999.0;
  active_frame_had_emerg_ = false;
  active_frame_had_warn_ = false;
}

void SafetySupervisor::feed_radar_target(const RadarTargetInput & target)
{
  std::lock_guard<std::mutex> lock(mutex_);

  const bool is_single_shot = (target.frame_id == 0u);
  if (!is_single_shot && radar_frame_active_ && target.frame_id != active_radar_frame_id_) {
    finalize_radar_frame_locked(target.stamp_ns);
  }
  if (is_single_shot || !radar_frame_active_) {
    radar_frame_active_ = true;
    active_radar_frame_id_ = target.frame_id;
    active_frame_min_ttc_s_ = 999.0;
    active_frame_had_emerg_ = false;
    active_frame_had_warn_ = false;
  }
  last_radar_stamp_ns_ = target.stamp_ns;

  // Transform BOTH position and velocity vector from radar frame into base_link.
  const auto & R = cfg_.R_baselink_radar;
  const auto & t = cfg_.t_baselink_radar;

  const double px = R[0] * target.pos_x_radar + R[1] * target.pos_y_radar +
                    R[2] * target.pos_z_radar + t[0];
  const double py = R[3] * target.pos_x_radar + R[4] * target.pos_y_radar +
                    R[5] * target.pos_z_radar + t[1];

  const double vx = R[0] * target.vel_x_radar + R[1] * target.vel_y_radar +
                    R[2] * target.vel_z_radar;

  const double half_corridor = cfg_.vehicle_width_m * 0.5 + cfg_.radar_corridor_margin_m;
  const bool in_corridor = (px > 0.0 && px < cfg_.radar_max_range_m &&
                            std::abs(py) < half_corridor);

  if (in_corridor) {
    const double v_ego = ego_.received ? ego_.vx : 0.0;
    const double theta = std::atan2(py, px);
    const double doppler_residual = std::abs(target.v_radial + v_ego * std::cos(theta));
    const double v_close = -vx;

    if (doppler_residual > cfg_.radar_clutter_mps && v_close > cfg_.radar_min_closing_mps) {
      const double ttc_s = px / v_close;
      active_frame_min_ttc_s_ = std::min(active_frame_min_ttc_s_, ttc_s);
      min_radar_ttc_s_ = std::min(min_radar_ttc_s_, ttc_s);

      if (ttc_s < cfg_.radar_ttc_warn_s) {
        active_frame_had_warn_ = true;
        radar_ttc_warn_ = true;
      }
      if (ttc_s < cfg_.radar_ttc_emerg_s && px < cfg_.radar_emerg_range_m) {
        if (!active_frame_had_emerg_) {
          active_frame_had_emerg_ = true;
          ++radar_emerg_streak_;
        }
        if (radar_emerg_streak_ >= cfg_.radar_emerg_consec_frames) {
          radar_ttc_emerg_ = true;
          if (
            state_ == SupervisorState::AUTO ||
            (state_ == SupervisorState::MRM_STOP && mrm_profile_ == MrmProfile::MODERATE)) {
            enter_mrm_locked(target.stamp_ns, MrmProfile::EMERGENCY, "RADAR_TTC_EMERGENCY");
          }
        }
      }
    }
  }

  if (is_single_shot) {
    finalize_radar_frame_locked(target.stamp_ns);
  }
}

void SafetySupervisor::set_standby_safe_outputs_locked(SupervisorState next_state)
{
  state_ = next_state;
  mrm_profile_ = MrmProfile::NONE;
  relay_on_ = false;
  gate_source_id_ = (dbw_stage_ == DbwStage::DISCONNECTED) ? kGateBuiltin : kGateStop;
  transition_filter_ = false;
  in_lane_stop_trigger_ = false;  // Bug 2 fix: InLaneStopTrigger.trigger
  op_mode_ = kOpModeStop;
  op_mode_autoware_enabled_ = false;
  gear_cmd_ = kGearNone;
  hazard_lights_cmd_ = kHazardDisable;
  turn_indicators_cmd_ = kTurnDisable;
  rev_standstill_start_ns_.reset();
  park_standstill_start_ns_.reset();
}

void SafetySupervisor::drop_to_manual_override_locked(uint64_t /*now_ns*/, const char * reason)
{
  // Zero-debounce immediate drop to MANUAL; driver always preempts AUTO & MRM_STOP.
  if (dbw_stage_ == DbwStage::ENGAGED) {
    dbw_stage_ = DbwStage::STANDBY;
  }
  set_standby_safe_outputs_locked(SupervisorState::MANUAL);
  override_latched_ = true;
  estop_latched_ = false;
  fault_reason_ = reason;
}

void SafetySupervisor::enter_mrm_locked(
  uint64_t /*now_ns*/, MrmProfile profile, const char * reason)
{
  if (dbw_stage_ == DbwStage::DISCONNECTED) {
    mrm_profile_ = (profile > mrm_profile_) ? profile : mrm_profile_;
    relay_on_ = false;
    fault_reason_ = reason;
    return;
  }

  // Never downgrade EMERGENCY -> MODERATE.
  const bool escalating = (state_ != SupervisorState::MRM_STOP) ||
                          (static_cast<uint8_t>(profile) > static_cast<uint8_t>(mrm_profile_));
  if (escalating) {
    mrm_profile_ = profile;
    fault_reason_ = reason;
  }

  state_ = SupervisorState::MRM_STOP;
  // Keep relay closed ONLY when DBW is actively engaged so MRM can brake the car;
  // in DBW_STANDBY (human driving), stay muted and surface alert.
  relay_on_ = (dbw_stage_ == DbwStage::ENGAGED);
  // Setting STOP/false resets MPC/PID integrators while DBW holds ControlModeCommand.
  op_mode_ = kOpModeStop;
  op_mode_autoware_enabled_ = false;
  // Bug 2 fix: InLaneStopTrigger.trigger bool = true.
  in_lane_stop_trigger_ = true;
  // Switch directly to pre-warmed in_lane_stop source with nominal_filter (Bug 1 fix).
  gate_source_id_ = kGateInLaneStop;
  transition_filter_ = false;
  hazard_lights_cmd_ = kHazardEnable;
  turn_indicators_cmd_ = kTurnDisable;
  gear_cmd_ = kGearNone;
  park_standstill_start_ns_.reset();
}

void SafetySupervisor::enter_auto_locked(uint64_t now_ns)
{
  dbw_stage_ = DbwStage::ENGAGED;
  state_ = SupervisorState::AUTO;
  mrm_profile_ = MrmProfile::NONE;
  fault_reason_.clear();
  // Arm sequence: relay_on -> transition_filter (1.2s) -> gate main -> OpMode AUTONOMOUS.
  relay_on_ = true;
  transition_filter_ = true;
  in_lane_stop_trigger_ = false;
  gate_source_id_ = kGateMain;
  op_mode_ = kOpModeAutonomous;
  op_mode_autoware_enabled_ = true;
  hazard_lights_cmd_ = kHazardDisable;
  turn_indicators_cmd_ = kTurnDisable;
  auto_engage_start_ns_ = now_ns;
  park_standstill_start_ns_.reset();
  update_gear_logic_locked(now_ns);
}

void SafetySupervisor::set_human_override(
  uint64_t now_ns, bool override_active, uint8_t control_mode_report)
{
  std::lock_guard<std::mutex> lock(mutex_);
  human_override_active_ = override_active;
  ego_.control_mode_report = control_mode_report;

  const bool mode_lost =
    (state_ == SupervisorState::AUTO || state_ == SupervisorState::MRM_STOP) &&
    (dbw_stage_ == DbwStage::ENGAGED) &&
    (control_mode_report != kControlModeAutonomous);

  if (override_active || mode_lost) {
    drop_to_manual_override_locked(
      now_ns, override_active ? "HUMAN_OVERRIDE" : "CONTROL_MODE_LOST");
  }
}

uint32_t SafetySupervisor::evaluate_pre_arm_mask_locked(uint64_t now_ns, bool * out_all_ok) const
{
  uint32_t mask = 0;

  // 1. DBW standby/engaged ready
  if (dbw_stage_ != DbwStage::DISCONNECTED && ego_.received) {
    mask |= E2E_PREARM_DBW_STANDBY;
  }

  // 2. local_odom fresh (< 100 ms)
  if (ego_.received && now_ns >= ego_.stamp_ns && (now_ns - ego_.stamp_ns) < cfg_.odom_stale_ns) {
    mask |= E2E_PREARM_ODOM_FRESH;
  }

  // 3. AEB healthy (< 500 ms and OK/WARN)
  if (
    aeb_in_.present && now_ns >= aeb_in_.stamp_ns &&
    (now_ns - aeb_in_.stamp_ns) < cfg_.aeb_stale_ns && aeb_in_.level < kDiagError) {
    mask |= E2E_PREARM_AEB_HEALTHY;
  }

  // 4. Model warmed up & valid trajectory fresh (< traj_warn_age_ms, 350ms TRT)
  if (model_in_.warmed_up && last_accepted_traj_ns_ > 0 && last_capture_timestamp_ns_ > 0 &&
      now_ns >= last_capture_timestamp_ns_) {
    const double age_ms = static_cast<double>(now_ns - last_capture_timestamp_ns_) * 1e-6;
    if (age_ms < cfg_.traj_warn_age_ms) {
      mask |= E2E_PREARM_MODEL_TRAJ_FRESH;
    }
  }

  // 5. LAN/local agent lease healthy
  if (model_in_.agent_lease_ok) {
    mask |= E2E_PREARM_AGENT_LEASE_OK;
  }

  // 6. Required modalities valid
  if ((model_in_.valid_modality_mask & model_in_.required_modality_mask) ==
      model_in_.required_modality_mask) {
    mask |= E2E_PREARM_MODALITIES_VALID;
  }

  // 7. control_command_gate timeout_stop/main/in_lane_stop past 0.5s TimeoutDiag tick
  if (gate_in_.timeout_stop_ok && gate_in_.timeout_main_ok && gate_in_.timeout_in_lane_stop_ok &&
      gate_in_.diag_tick_elapsed) {
    mask |= E2E_PREARM_GATE_READY;
  }

  // 8. stop source actively streaming -1.5 m/s^2 hold decel before closing relay
  if (gate_in_.stop_streaming_ok) {
    mask |= E2E_PREARM_STOP_STREAMING;
  }

  // 9. No latched override, estop, MRM, or active radar emergency
  if (!override_latched_ && !estop_latched_ && !human_override_active_ &&
      state_ != SupervisorState::MRM_STOP && !radar_ttc_emerg_) {
    mask |= E2E_PREARM_NO_LATCHED_FAULT;
  }

  if (out_all_ok != nullptr) {
    *out_all_ok = ((mask & E2E_PREARM_ALL_MASK) == E2E_PREARM_ALL_MASK);
  }
  return mask;
}

bool SafetySupervisor::request_dbw_stage(
  uint64_t now_ns, DbwStage target_stage, bool confirm)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (target_stage == DbwStage::DISCONNECTED) {
    dbw_stage_ = DbwStage::DISCONNECTED;
    set_standby_safe_outputs_locked(SupervisorState::DISCONNECTED);
    estop_latched_ = false;
    override_latched_ = false;
    fault_reason_.clear();
    return true;
  }

  if (target_stage == DbwStage::STANDBY) {
    const bool keep_shadow = (state_ == SupervisorState::SHADOW);
    dbw_stage_ = DbwStage::STANDBY;
    set_standby_safe_outputs_locked(
      keep_shadow ? SupervisorState::SHADOW : SupervisorState::MANUAL);
    return true;
  }

  // target_stage == DbwStage::ENGAGED
  if (!confirm || dbw_stage_ == DbwStage::DISCONNECTED) {
    return false;
  }
  bool all_ok = false;
  last_pre_arm_mask_ = evaluate_pre_arm_mask_locked(now_ns, &all_ok);
  last_pre_arm_ok_ = all_ok;
  if (!all_ok) {
    return false;
  }
  enter_auto_locked(now_ns);
  return true;
}

bool SafetySupervisor::request_mode(uint64_t now_ns, SupervisorState target_state)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (target_state == SupervisorState::DISCONNECTED) {
    dbw_stage_ = DbwStage::DISCONNECTED;
    set_standby_safe_outputs_locked(SupervisorState::DISCONNECTED);
    return true;
  }

  if (target_state == SupervisorState::MANUAL) {
    if (dbw_stage_ == DbwStage::DISCONNECTED) {
      return false;
    }
    if (dbw_stage_ == DbwStage::ENGAGED) {
      dbw_stage_ = DbwStage::STANDBY;
    }
    set_standby_safe_outputs_locked(SupervisorState::MANUAL);
    return true;
  }

  if (target_state == SupervisorState::SHADOW) {
    // Allowed in both DBW_DISCONNECTED and DBW_STANDBY (disarms if currently ENGAGED).
    if (dbw_stage_ == DbwStage::ENGAGED) {
      dbw_stage_ = DbwStage::STANDBY;
    }
    set_standby_safe_outputs_locked(SupervisorState::SHADOW);
    return true;
  }

  if (target_state == SupervisorState::AUTO) {
    bool all_ok = false;
    last_pre_arm_mask_ = evaluate_pre_arm_mask_locked(now_ns, &all_ok);
    last_pre_arm_ok_ = all_ok;
    if (!all_ok) {
      return false;
    }
    enter_auto_locked(now_ns);
    return true;
  }

  if (target_state == SupervisorState::MRM_STOP) {
    enter_mrm_locked(now_ns, MrmProfile::MODERATE, "REQUESTED_MRM_STOP");
    return true;
  }

  return false;
}

void SafetySupervisor::trigger_estop(uint64_t now_ns, MrmProfile profile)
{
  std::lock_guard<std::mutex> lock(mutex_);
  estop_latched_ = true;
  const MrmProfile effective = (profile == MrmProfile::NONE) ? MrmProfile::EMERGENCY : profile;
  enter_mrm_locked(now_ns, effective, "ESTOP_TRIGGERED");
}

bool SafetySupervisor::reset_mrm(uint64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (human_override_active_) {
    return false;
  }

  // In MANUAL/SHADOW/DISCONNECTED, allow clearing a latched override/estop when faults cleared.
  if (state_ != SupervisorState::MRM_STOP) {
    if (radar_ttc_emerg_ || (aeb_in_.present && aeb_in_.level >= kDiagError)) {
      return false;
    }
    override_latched_ = false;
    estop_latched_ = false;
    fault_reason_.clear();
    return true;
  }

  // Exiting MRM_STOP requires |v_ego| < 0.05 m/s AND all active hazards cleared.
  const double abs_v = ego_.received ? std::abs(ego_.vx) : 0.0;
  if (!ego_.received || abs_v >= cfg_.mrm_reset_speed_mps) {
    return false;
  }

  const bool aeb_ok =
    aeb_in_.present && now_ns >= aeb_in_.stamp_ns &&
    (now_ns - aeb_in_.stamp_ns) < cfg_.aeb_stale_ns && aeb_in_.level < kDiagError;
  if (!aeb_ok || radar_ttc_emerg_ || !model_in_.agent_lease_ok) {
    return false;
  }

  if (dbw_stage_ == DbwStage::ENGAGED) {
    dbw_stage_ = DbwStage::STANDBY;
  }
  estop_latched_ = false;
  override_latched_ = false;
  fault_reason_.clear();
  set_standby_safe_outputs_locked(SupervisorState::MANUAL);
  return true;
}

void SafetySupervisor::update_standstill_timers_locked(uint64_t now_ns)
{
  if (!ego_.received) {
    rev_standstill_start_ns_.reset();
    park_standstill_start_ns_.reset();
    return;
  }
  const double abs_v = std::abs(ego_.vx);
  if (abs_v < cfg_.reverse_standstill_speed_mps) {
    if (!rev_standstill_start_ns_) {
      rev_standstill_start_ns_ = now_ns;
    }
  } else {
    rev_standstill_start_ns_.reset();
  }
  if (abs_v < cfg_.park_standstill_speed_mps) {
    if (!park_standstill_start_ns_) {
      park_standstill_start_ns_ = now_ns;
    }
  } else {
    park_standstill_start_ns_.reset();
  }
}

void SafetySupervisor::update_gear_logic_locked(uint64_t now_ns)
{
  if (state_ == SupervisorState::AUTO) {
    if (!last_accepted_traj_.has_value() || last_accepted_traj_->points.empty()) {
      return;
    }
    const double v_cmd = static_cast<double>(last_accepted_traj_->points.front().vx);
    if (v_cmd > 0.05) {
      const bool can_shift_fwd =
        (gear_cmd_ != kGearReverse) ||
        (rev_standstill_start_ns_.has_value() &&
         now_ns >= *rev_standstill_start_ns_ &&
         (now_ns - *rev_standstill_start_ns_) >= cfg_.reverse_standstill_ns);
      if (can_shift_fwd) {
        gear_cmd_ = kGearDrive;
      }
    } else if (v_cmd < -0.05) {
      const bool can_shift_rev =
        (gear_cmd_ == kGearReverse) ||
        (rev_standstill_start_ns_.has_value() &&
         now_ns >= *rev_standstill_start_ns_ &&
         (now_ns - *rev_standstill_start_ns_) >= cfg_.reverse_standstill_ns);
      if (can_shift_rev) {
        gear_cmd_ = kGearReverse;
      }
    }
    // Hysteresis band [-0.05, +0.05] holds previous gear.
    return;
  }

  if (state_ == SupervisorState::MRM_STOP) {
    if (cfg_.auto_park_on_mrm_stop && park_standstill_start_ns_.has_value() &&
        now_ns >= *park_standstill_start_ns_ &&
        (now_ns - *park_standstill_start_ns_) >= cfg_.park_standstill_ns) {
      gear_cmd_ = kGearPark;
    } else {
      gear_cmd_ = kGearNone;
    }
    return;
  }

  gear_cmd_ = kGearNone;
}

void SafetySupervisor::update_warn_flags_locked(uint64_t now_ns)
{
  uint32_t wf = 0;
  if (last_capture_timestamp_ns_ > 0 && now_ns >= last_capture_timestamp_ns_) {
    const double age_ms = static_cast<double>(now_ns - last_capture_timestamp_ns_) * 1e-6;
    if (age_ms > cfg_.traj_warn_age_ms) {
      wf |= WarnFlags::kTrajAge;
    }
  }
  if (aeb_in_.present && aeb_in_.level >= kDiagWarn) {
    wf |= WarnFlags::kAeb;
  }
  if (radar_ttc_warn_ || radar_ttc_emerg_) {
    wf |= WarnFlags::kRadarTtc;
  }
  if (!model_in_.agent_lease_ok) {
    wf |= WarnFlags::kLeaseLost;
  }
  if (!last_traj_reject_reason_.empty()) {
    wf |= WarnFlags::kTrajRejected;
  }
  warn_flags_ = wf;
}

void SafetySupervisor::step(uint64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_step_ns_ = now_ns;

  update_standstill_timers_locked(now_ns);

  // Clear stale radar alerts so reset_mrm can succeed after obstacle clears.
  if (last_radar_stamp_ns_ > 0 && now_ns >= last_radar_stamp_ns_ &&
      (now_ns - last_radar_stamp_ns_) > cfg_.radar_stale_ns) {
    radar_ttc_warn_ = false;
    radar_ttc_emerg_ = false;
    radar_emerg_streak_ = 0;
    min_radar_ttc_s_ = 999.0;
  }

  // Advance AUTO engagement & continuous safety watchdogs.
  if (state_ == SupervisorState::AUTO) {
    // End 1.2s transition_filter ramp smoothly into nominal_filter.
    if (transition_filter_ && now_ns >= auto_engage_start_ns_ &&
        (now_ns - auto_engage_start_ns_) >= cfg_.transition_ramp_ns) {
      transition_filter_ = false;
    }

    if (human_override_active_) {
      drop_to_manual_override_locked(now_ns, "HUMAN_OVERRIDE");
    } else if (gate_in_.reported_source_valid && gate_in_.reported_source_id == kGateBuiltin) {
      enter_mrm_locked(now_ns, MrmProfile::MODERATE, "GATE_BUILTIN_FALLBACK");
    } else if (!model_in_.agent_lease_ok) {
      enter_mrm_locked(now_ns, MrmProfile::MODERATE, "AGENT_LEASE_LOST");
    } else if (aeb_in_.present && aeb_in_.level >= kDiagError) {
      enter_mrm_locked(now_ns, MrmProfile::EMERGENCY, "AEB_EMERGENCY_STOP");
    } else if (
      !aeb_in_.present || now_ns < aeb_in_.stamp_ns ||
      (now_ns - aeb_in_.stamp_ns) > cfg_.aeb_stale_ns) {
      enter_mrm_locked(now_ns, MrmProfile::MODERATE, "AEB_DIAG_STALE");
    } else if (radar_ttc_emerg_) {
      enter_mrm_locked(now_ns, MrmProfile::EMERGENCY, "RADAR_TTC_EMERGENCY");
    } else {
      const double since_accept_ms =
        (last_accepted_traj_ns_ > 0 && now_ns >= last_accepted_traj_ns_)
          ? static_cast<double>(now_ns - last_accepted_traj_ns_) * 1e-6
          : 1e9;
      const double capture_age_ms =
        (last_capture_timestamp_ns_ > 0 && now_ns >= last_capture_timestamp_ns_)
          ? static_cast<double>(now_ns - last_capture_timestamp_ns_) * 1e-6
          : 1e9;
      if (since_accept_ms > cfg_.traj_mrm_timeout_ms) {
        enter_mrm_locked(now_ns, MrmProfile::MODERATE, "TRAJ_TIMEOUT");
      } else if (capture_age_ms > cfg_.traj_mrm_timeout_ms) {
        enter_mrm_locked(now_ns, MrmProfile::MODERATE, "TRAJ_AGE_EXPIRED");
      }
    }
  } else if (state_ == SupervisorState::MRM_STOP) {
    if (human_override_active_) {
      drop_to_manual_override_locked(now_ns, "HUMAN_OVERRIDE");
    } else if (aeb_in_.present && aeb_in_.level >= kDiagError &&
               mrm_profile_ == MrmProfile::MODERATE) {
      enter_mrm_locked(now_ns, MrmProfile::EMERGENCY, "AEB_EMERGENCY_STOP");
    } else if (radar_ttc_emerg_ && mrm_profile_ == MrmProfile::MODERATE) {
      enter_mrm_locked(now_ns, MrmProfile::EMERGENCY, "RADAR_TTC_EMERGENCY");
    }
  }

  update_gear_logic_locked(now_ns);
  update_warn_flags_locked(now_ns);

  if (last_capture_timestamp_ns_ > 0 && now_ns >= last_capture_timestamp_ns_) {
    last_traj_age_ms_ = static_cast<float>(
      static_cast<double>(now_ns - last_capture_timestamp_ns_) * 1e-6);
  }

  last_pre_arm_mask_ = evaluate_pre_arm_mask_locked(now_ns, &last_pre_arm_ok_);
}

E2ESupervisorSnapshot SafetySupervisor::get_snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  E2ESupervisorSnapshot s{};
  s.dbw_stage = static_cast<uint8_t>(dbw_stage_);
  s.state = static_cast<uint8_t>(state_);
  s.mrm_profile = static_cast<uint8_t>(mrm_profile_);
  s.relay_on = relay_on_ ? 1u : 0u;

  s.gate_source_id = gate_source_id_;
  s.transition_filter = transition_filter_ ? 1u : 0u;
  s.in_lane_stop_trigger = in_lane_stop_trigger_ ? 1u : 0u;

  s.op_mode = op_mode_;
  s.op_mode_autoware_enabled = op_mode_autoware_enabled_ ? 1u : 0u;
  s.gear_cmd = gear_cmd_;
  s.hazard_lights_cmd = hazard_lights_cmd_;

  s.turn_indicators_cmd = turn_indicators_cmd_;
  s.override_latched = override_latched_ ? 1u : 0u;
  s.estop_latched = estop_latched_ ? 1u : 0u;
  s.pre_arm_ok = last_pre_arm_ok_ ? 1u : 0u;

  s.pre_arm_mask = last_pre_arm_mask_;
  s.warn_flags = warn_flags_;

  s.aeb_emerg_active = (aeb_in_.present && aeb_in_.level >= kDiagError) ? 1u : 0u;
  s.radar_ttc_warn = radar_ttc_warn_ ? 1u : 0u;
  s.radar_ttc_emerg = radar_ttc_emerg_ ? 1u : 0u;
  s.traj_valid = last_traj_valid_ ? 1u : 0u;

  s.stop_cmd_velocity = 0.0f;
  s.stop_cmd_acceleration = cfg_.stop_hold_accel_mps2;
  s.stop_cmd_steering = static_cast<float>(ego_.received ? ego_.steer_rad : 0.0);
  s.last_traj_age_ms = last_traj_age_ms_;

  s.min_radar_ttc_s = static_cast<float>(min_radar_ttc_s_);
  s.max_traj_curvature = last_max_curvature_;
  s.ego_lat_offset_m = last_ego_lat_offset_m_;
  s.ego_yaw_dev_rad = last_ego_yaw_dev_rad_;

  s.accepted_traj_count = accepted_traj_count_;
  s.rejected_traj_count = rejected_traj_count_;
  s.last_accepted_traj_ns = last_accepted_traj_ns_;
  s.last_capture_timestamp_ns = last_capture_timestamp_ns_;

  copy_cstr(s.fault_reason, sizeof(s.fault_reason), fault_reason_);
  copy_cstr(s.traj_reject_reason, sizeof(s.traj_reject_reason), last_traj_reject_reason_);
  return s;
}

std::optional<TrajectoryMsg> SafetySupervisor::get_last_accepted_trajectory() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_accepted_traj_;
}

}  // namespace e2e::safety
