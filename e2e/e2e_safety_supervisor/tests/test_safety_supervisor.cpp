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

#include "e2e_safety_supervisor/c_api.h"
#include "e2e_safety_supervisor/safety_supervisor.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>

#define CHECK(expr)                                                                     \
  do {                                                                                  \
    if (!(expr)) {                                                                      \
      std::fprintf(stderr, "[FAIL] %s:%d: CHECK(%s) failed\n", __FILE__, __LINE__, #expr); \
      std::abort();                                                                     \
    }                                                                                   \
  } while (0)

using e2e::DbwStage;
using e2e::ModalityMask::CAM_FRONT;
using e2e::ModalityMask::EGO_ODOM;
using e2e::ModalityMask::LIDAR_MAIN;
using e2e::MrmProfile;
using e2e::SupervisorState;
using e2e::TrajectoryMsg;
using e2e::Waypoint2D;
using e2e::safety::kControlModeAutonomous;
using e2e::safety::kControlModeManual;
using e2e::safety::kDiagError;
using e2e::safety::kDiagOk;
using e2e::safety::kGateBuiltin;
using e2e::safety::kGateInLaneStop;
using e2e::safety::kGateMain;
using e2e::safety::kGateStop;
using e2e::safety::kGearDrive;
using e2e::safety::kGearNone;
using e2e::safety::kGearPark;
using e2e::safety::kGearReverse;
using e2e::safety::kHazardEnable;
using e2e::safety::kOpModeAutonomous;
using e2e::safety::kOpModeStop;
using e2e::safety::SafetySupervisor;
using e2e::safety::SupervisorConfig;

namespace
{

constexpr uint64_t ms_to_ns(uint64_t ms) { return ms * 1'000'000ULL; }

TrajectoryMsg make_straight_traj(
  uint64_t capture_ns, double x0 = 0.0, double y0 = 0.0, double vx = 5.0,
  double ax = 0.0, size_t n = 15, double dt = 0.2)
{
  TrajectoryMsg traj;
  traj.capture_timestamp_ns = capture_ns;
  for (size_t i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) * dt;
    Waypoint2D w;
    w.x = static_cast<float>(x0 + vx * t);
    w.y = static_cast<float>(y0);
    w.yaw = 0.0f;
    w.vx = static_cast<float>(vx);
    w.ax = static_cast<float>(ax);
    w.time_from_start_s = static_cast<float>(t);
    traj.points.push_back(w);
  }
  return traj;
}

void prime_all_prearm(SafetySupervisor & sup, uint64_t now_ns, double ego_vx = 5.0)
{
  sup.request_dbw_stage(now_ns, DbwStage::STANDBY, false);
  sup.update_ego({true, now_ns, 0.0, 0.0, 0.0, ego_vx, 0.0, kControlModeAutonomous});
  sup.set_aeb_status({true, now_ns, kDiagOk});
  sup.update_model_health({true, true, CAM_FRONT | LIDAR_MAIN | EGO_ODOM,
                           CAM_FRONT | LIDAR_MAIN | EGO_ODOM});
  sup.update_gate_ready({true, true, true, true, true, kGateStop, true});
  CHECK(sup.feed_trajectory(now_ns, make_straight_traj(now_ns - ms_to_ns(50), 0.0, 0.0, ego_vx)));
  sup.step(now_ns);
}

void test_prearm_and_engage_ramp()
{
  SafetySupervisor sup;
  const uint64_t t0 = ms_to_ns(10'000);

  // Initially DISCONNECTED: relay off, cannot engage without STANDBY/prearm.
  CHECK(!sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));
  auto s = sup.get_snapshot();
  CHECK(s.dbw_stage == static_cast<uint8_t>(DbwStage::DISCONNECTED));
  CHECK(s.relay_on == 0u);

  // STANDBY without diag_tick_elapsed / stop_streaming fails pre-arm.
  prime_all_prearm(sup, t0);
  sup.update_gate_ready({true, true, true, false, true, kGateStop, false});
  sup.step(t0);
  s = sup.get_snapshot();
  CHECK(s.pre_arm_ok == 0u);
  CHECK((s.pre_arm_mask & E2E_PREARM_GATE_READY) == 0u);
  CHECK((s.pre_arm_mask & E2E_PREARM_STOP_STREAMING) == 0u);
  CHECK(!sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));

  // Restore full pre-arm; confirm=false still rejected.
  sup.update_gate_ready({true, true, true, true, true, kGateStop, true});
  sup.step(t0);
  CHECK(sup.get_snapshot().pre_arm_ok == 1u);
  CHECK(!sup.request_dbw_stage(t0, DbwStage::ENGAGED, false));

  // Engage with confirm=true: relay on, transition_filter=1 for 1.2s, gate=12, OpMode=AUTO.
  CHECK(sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));
  s = sup.get_snapshot();
  CHECK(s.dbw_stage == static_cast<uint8_t>(DbwStage::ENGAGED));
  CHECK(s.state == static_cast<uint8_t>(SupervisorState::AUTO));
  CHECK(s.relay_on == 1u);
  CHECK(s.transition_filter == 1u);
  CHECK(s.gate_source_id == kGateMain);
  CHECK(s.op_mode == kOpModeAutonomous);
  CHECK(s.op_mode_autoware_enabled == 1u);
  CHECK(s.gear_cmd == kGearDrive);

  // Keep feeds fresh across 1.2s -> transition_filter drops to 0 (nominal_filter).
  for (uint64_t dt_ms = 200; dt_ms <= 1200; dt_ms += 200) {
    const uint64_t t = t0 + ms_to_ns(dt_ms);
    sup.update_ego({true, t, 0.0, 0.0, 0.0, 5.0, 0.0, kControlModeAutonomous});
    sup.set_aeb_status({true, t, kDiagOk});
    CHECK(sup.feed_trajectory(t, make_straight_traj(t - ms_to_ns(50), 0.0, 0.0, 5.0)));
    sup.step(t);
    if (dt_ms < 1200) {
      CHECK(sup.get_snapshot().transition_filter == 1u);
    }
  }
  CHECK(sup.get_snapshot().transition_filter == 0u);
  std::puts("[PASS] test_prearm_and_engage_ramp");
}

void test_kinematic_trajectory_gate()
{
  SafetySupervisor sup;
  const uint64_t t0 = ms_to_ns(20'000);
  prime_all_prearm(sup, t0, 5.0);

  // NaN rejected
  {
    auto bad = make_straight_traj(t0 - ms_to_ns(50));
    bad.points[3].x = std::numeric_limits<float>::quiet_NaN();
    CHECK(!sup.feed_trajectory(t0, bad));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "NON_FINITE_WAYPOINT") == 0);
  }
  // Too few points rejected
  {
    TrajectoryMsg bad;
    bad.capture_timestamp_ns = t0 - ms_to_ns(50);
    bad.points.push_back(Waypoint2D{0.0f, 0.0f, 0.0f, 5.0f, 0.0f, 0.0f});
    CHECK(!sup.feed_trajectory(t0, bad));
  }
  // Age > 400ms rejected in TRT profile, accepted in VLA profile (600ms)
  {
    auto old = make_straight_traj(t0 - ms_to_ns(450));
    CHECK(!sup.feed_trajectory(t0, old));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "TRAJ_AGE_EXCEEDED") == 0);
    sup.set_vla_age_profile(true);
    CHECK(sup.feed_trajectory(t0, old));
    sup.set_vla_age_profile(false);
  }
  // High curvature rejected
  {
    auto curvy = make_straight_traj(t0 - ms_to_ns(50));
    curvy.points[1].yaw = 0.5f;  // 0.5 rad / 1.0 m = 0.5 m^-1 > kappa_max (~0.25)
    CHECK(!sup.feed_trajectory(t0, curvy));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "CURVATURE_LIMIT") == 0);
  }
  // Excessive accel & jerk rejected
  {
    auto hi_acc = make_straight_traj(t0 - ms_to_ns(50), 0.0, 0.0, 5.0, 6.0);
    CHECK(!sup.feed_trajectory(t0, hi_acc));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "ACCEL_LIMIT") == 0);
  }
  {
    auto hi_jerk = make_straight_traj(t0 - ms_to_ns(50), 0.0, 0.0, 5.0, 0.0);
    hi_jerk.points[1].ax = 3.0f;  // 3.0 / 0.2s = 15 m/s^3 > 8.0 m/s^3
    CHECK(!sup.feed_trajectory(t0, hi_jerk));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "JERK_LIMIT") == 0);
  }
  // Reverse while moving forward rejected
  {
    auto rev = make_straight_traj(t0 - ms_to_ns(50), 0.0, 0.0, -1.0, 0.0);
    CHECK(!sup.feed_trajectory(t0, rev));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "REVERSE_WHILE_MOVING") == 0);
  }
  // Ego lateral offset jump rejected
  {
    auto off = make_straight_traj(t0 - ms_to_ns(50), 0.0, 2.0, 5.0, 0.0);
    CHECK(!sup.feed_trajectory(t0, off));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "EGO_LATERAL_OFFSET") == 0);
  }
  // 1s lateral jump rejected (ego at y=0, point 0 at y=0, later at y=2.5m)
  {
    auto jump = make_straight_traj(t0 - ms_to_ns(50), 0.0, 0.0, 5.0, 0.0);
    for (size_t i = 1; i < jump.points.size(); ++i) {
      jump.points[i].y = (i >= 5) ? 2.5f : 0.0f;
    }
    CHECK(!sup.feed_trajectory(t0, jump));
    CHECK(std::strcmp(sup.get_snapshot().traj_reject_reason, "TRAJ_JUMP_1S") == 0);
  }
  std::puts("[PASS] test_kinematic_trajectory_gate");
}

void test_aeb_lease_override_and_reset()
{
  SafetySupervisor sup;
  const uint64_t t0 = ms_to_ns(30'000);
  prime_all_prearm(sup, t0, 8.0);
  CHECK(sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));

  // LAN lease loss triggers MRM_STOP(MODERATE), relay stays closed, InLaneStopTrigger=1!
  sup.update_model_health({true, false, CAM_FRONT | LIDAR_MAIN | EGO_ODOM,
                           CAM_FRONT | LIDAR_MAIN | EGO_ODOM});
  sup.step(t0 + ms_to_ns(10));
  auto s = sup.get_snapshot();
  CHECK(s.state == static_cast<uint8_t>(SupervisorState::MRM_STOP));
  CHECK(s.mrm_profile == static_cast<uint8_t>(MrmProfile::MODERATE));
  CHECK(s.relay_on == 1u);
  CHECK(s.in_lane_stop_trigger == 1u);  // Bug 2 fix
  CHECK(s.gate_source_id == kGateInLaneStop);
  CHECK(s.transition_filter == 0u);     // Bug 1 fix: nominal_filter allows full decel
  CHECK(s.op_mode == kOpModeStop && s.op_mode_autoware_enabled == 0u);
  CHECK(s.hazard_lights_cmd == kHazardEnable);

  // AEB ERROR escalates MODERATE -> EMERGENCY (never downgrades).
  sup.set_aeb_status({true, t0 + ms_to_ns(20), kDiagError});
  sup.step(t0 + ms_to_ns(20));
  CHECK(sup.get_snapshot().mrm_profile == static_cast<uint8_t>(MrmProfile::EMERGENCY));

  // Cannot reset while moving or faults active.
  CHECK(!sup.reset_mrm(t0 + ms_to_ns(30)));

  // Human override preempts MRM_STOP instantaneously (zero debounce).
  sup.set_human_override(t0 + ms_to_ns(30), true, kControlModeManual);
  s = sup.get_snapshot();
  CHECK(s.state == static_cast<uint8_t>(SupervisorState::MANUAL));
  CHECK(s.dbw_stage == static_cast<uint8_t>(DbwStage::STANDBY));
  CHECK(s.relay_on == 0u);
  CHECK(s.gate_source_id == kGateStop);
  CHECK(s.in_lane_stop_trigger == 0u);
  CHECK(s.override_latched == 1u);

  // Test clean MRM reset after stop + faults cleared.
  sup.set_human_override(t0 + ms_to_ns(40), false, kControlModeAutonomous);
  sup.set_aeb_status({true, t0 + ms_to_ns(40), kDiagOk});
  sup.update_model_health({true, true, CAM_FRONT | LIDAR_MAIN | EGO_ODOM,
                           CAM_FRONT | LIDAR_MAIN | EGO_ODOM});
  CHECK(sup.reset_mrm(t0 + ms_to_ns(40)));
  CHECK(sup.feed_trajectory(
    t0 + ms_to_ns(40), make_straight_traj(t0 + ms_to_ns(10), 0.0, 0.0, 8.0)));
  sup.update_ego({true, t0 + ms_to_ns(40), 0.0, 0.0, 0.0, 8.0, 0.0, kControlModeAutonomous});
  sup.step(t0 + ms_to_ns(40));
  CHECK(sup.request_mode(t0 + ms_to_ns(40), SupervisorState::AUTO));
  sup.trigger_estop(t0 + ms_to_ns(50), MrmProfile::EMERGENCY);
  CHECK(sup.get_snapshot().state == static_cast<uint8_t>(SupervisorState::MRM_STOP));
  // Still moving -> reset rejected
  CHECK(!sup.reset_mrm(t0 + ms_to_ns(60)));
  // Stopped + healthy -> reset accepted
  sup.update_ego({true, t0 + ms_to_ns(70), 0.0, 0.0, 0.0, 0.01, 0.0, kControlModeAutonomous});
  sup.set_aeb_status({true, t0 + ms_to_ns(70), kDiagOk});
  CHECK(sup.reset_mrm(t0 + ms_to_ns(70)));
  CHECK(sup.get_snapshot().state == static_cast<uint8_t>(SupervisorState::MANUAL));
  std::puts("[PASS] test_aeb_lease_override_and_reset");
}

void test_radar_doppler_rotation_and_ttc()
{
  SupervisorConfig cfg;
  // Mount radar rotated +90 deg yaw (radar +Y points along base_link -X, radar +X points base_link +Y).
  // R_baselink_radar = Rz(+90 deg): [0 -1 0; 1 0 0; 0 0 1]
  // Put obstacle ahead along base_link +X at radar (0, -8, 0) with vel (0, +10, 0) -> base_link (+8, 0) vel (-10, 0).
  cfg.R_baselink_radar = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
  cfg.t_baselink_radar = {0.0, 0.0, 0.5};

  SafetySupervisor sup(cfg);
  const uint64_t t0 = ms_to_ns(40'000);
  prime_all_prearm(sup, t0, 10.0);
  CHECK(sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));

  // Stationary clutter (v_radial == -v_ego * cos(0) = -10.0) must NOT trigger!
  sup.feed_radar_target({1, t0 + ms_to_ns(10), 0.0, -8.0, 0.0, 0.0, 10.0, 0.0, -10.0});
  sup.feed_radar_target({2, t0 + ms_to_ns(20), 0.0, -8.0, 0.0, 0.0, 10.0, 0.0, -10.0});
  CHECK(sup.get_snapshot().state == static_cast<uint8_t>(SupervisorState::AUTO));
  CHECK(sup.get_snapshot().radar_ttc_emerg == 0u);

  // Moving oncoming/braking target: Doppler residual = |-15 + 10| = 5 > 0.5; TTC = 8 / 15 = 0.53s < 1.2s.
  // 1st frame does NOT trigger yet (requires 2 consecutive frames).
  sup.feed_radar_target({3, t0 + ms_to_ns(30), 0.0, -8.0, 0.0, 0.0, 15.0, 0.0, -15.0});
  CHECK(sup.get_snapshot().state == static_cast<uint8_t>(SupervisorState::AUTO));
  // 2nd consecutive frame triggers MRM_STOP(EMERGENCY)!
  sup.feed_radar_target({4, t0 + ms_to_ns(40), 0.0, -8.0, 0.0, 0.0, 15.0, 0.0, -15.0});
  auto s = sup.get_snapshot();
  CHECK(s.radar_ttc_emerg == 1u);
  CHECK(s.state == static_cast<uint8_t>(SupervisorState::MRM_STOP));
  CHECK(s.mrm_profile == static_cast<uint8_t>(MrmProfile::EMERGENCY));
  CHECK(std::strcmp(s.fault_reason, "RADAR_TTC_EMERGENCY") == 0);
  std::puts("[PASS] test_radar_doppler_rotation_and_ttc");
}

void test_gear_logic_and_c_api()
{
  // Test gear hysteresis + reverse standstill guard + auto_park_on_mrm_stop via C++
  SupervisorConfig cfg;
  cfg.auto_park_on_mrm_stop = true;
  SafetySupervisor sup(cfg);
  const uint64_t t0 = ms_to_ns(50'000);
  prime_all_prearm(sup, t0, 0.0);
  CHECK(sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));
  CHECK(sup.get_snapshot().gear_cmd == kGearNone);

  // Forward cmd -> DRIVE
  sup.update_ego({true, t0 + ms_to_ns(10), 0.0, 0.0, 0.0, 0.0, 0.0, kControlModeAutonomous});
  CHECK(sup.feed_trajectory(
    t0 + ms_to_ns(10), make_straight_traj(t0, 0.0, 0.0, 1.0)));
  sup.step(t0 + ms_to_ns(10));
  CHECK(sup.get_snapshot().gear_cmd == kGearDrive);

  // Reverse cmd after >= 0.5s standstill -> REVERSE
  sup.update_ego({true, t0 + ms_to_ns(600), 0.0, 0.0, 0.0, 0.0, 0.0, kControlModeAutonomous});
  sup.set_aeb_status({true, t0 + ms_to_ns(600), kDiagOk});
  CHECK(sup.feed_trajectory(
    t0 + ms_to_ns(600), make_straight_traj(t0 + ms_to_ns(550), 0.0, 0.0, -1.0)));
  sup.step(t0 + ms_to_ns(600));
  CHECK(sup.get_snapshot().gear_cmd == kGearReverse);

  // MRM_STOP holds NONE initially, then PARK after >= 2.0s standstill
  sup.trigger_estop(t0 + ms_to_ns(700), MrmProfile::MODERATE);
  sup.step(t0 + ms_to_ns(700));
  CHECK(sup.get_snapshot().gear_cmd == kGearNone);
  sup.update_ego({true, t0 + ms_to_ns(2800), 0.0, 0.0, 0.0, 0.0, 0.0, kControlModeAutonomous});
  sup.step(t0 + ms_to_ns(2800));
  CHECK(sup.get_snapshot().gear_cmd == kGearPark);

  // C API end-to-end smoke check (matches Python ctypes surface)
  E2ESupervisorHandle * h = e2e_sup_create();
  CHECK(h != nullptr);
  e2e_sup_request_dbw_stage(h, t0, 1, 0);
  e2e_sup_update_ego(h, t0, 0.0, 0.0, 0.0, 4.0, 0.0, kControlModeAutonomous);
  e2e_sup_set_aeb_status(h, t0, kDiagOk, 1);
  e2e_sup_update_model_health(h, 1, 1, EGO_ODOM, EGO_ODOM);
  e2e_sup_update_gate_ready(h, 1, 1, 1, 1, kGateStop, 1);
  std::vector<E2EWaypointC> pts;
  for (int i = 0; i < 10; ++i) {
    pts.push_back(E2EWaypointC{static_cast<float>(i) * 0.8f, 0.0f, 0.0f, 4.0f, 0.0f,
                               static_cast<float>(i) * 0.2f});
  }
  CHECK(e2e_sup_feed_trajectory(h, t0, t0 - ms_to_ns(40), pts.data(), pts.size()) == 1);
  e2e_sup_step(h, t0);
  E2ESupervisorSnapshot snap{};
  e2e_sup_get_snapshot(h, &snap);
  CHECK(snap.pre_arm_ok == 1u);
  CHECK(e2e_sup_request_mode(h, t0, static_cast<uint8_t>(SupervisorState::AUTO)) == 1);
  e2e_sup_trigger_estop(h, t0 + ms_to_ns(10), static_cast<uint8_t>(MrmProfile::EMERGENCY));
  e2e_sup_get_snapshot(h, &snap);
  CHECK(snap.in_lane_stop_trigger == 1u);
  CHECK(snap.state == static_cast<uint8_t>(SupervisorState::MRM_STOP));
  e2e_sup_set_human_override(h, t0 + ms_to_ns(20), 1, kControlModeManual);
  e2e_sup_get_snapshot(h, &snap);
  CHECK(snap.state == static_cast<uint8_t>(SupervisorState::MANUAL));
  CHECK(snap.relay_on == 0u);
  e2e_sup_destroy(h);
  std::puts("[PASS] test_gear_logic_and_c_api");
}

void test_gate_builtin_fallback_and_shadow_mode()
{
  SafetySupervisor sup;
  const uint64_t t0 = ms_to_ns(60'000);
  // SHADOW works even in DBW_DISCONNECTED without touching actuation relay.
  CHECK(sup.request_mode(t0, SupervisorState::SHADOW));
  auto s = sup.get_snapshot();
  CHECK(s.state == static_cast<uint8_t>(SupervisorState::SHADOW));
  CHECK(s.dbw_stage == static_cast<uint8_t>(DbwStage::DISCONNECTED));
  CHECK(s.relay_on == 0u);

  // Engage then simulate unexpected gate builtin fallback -> MRM_STOP.
  prime_all_prearm(sup, t0, 5.0);
  CHECK(sup.request_dbw_stage(t0, DbwStage::ENGAGED, true));
  sup.update_gate_ready({true, true, true, true, true, kGateBuiltin, true});
  sup.step(t0 + ms_to_ns(10));
  s = sup.get_snapshot();
  CHECK(s.state == static_cast<uint8_t>(SupervisorState::MRM_STOP));
  CHECK(std::strcmp(s.fault_reason, "GATE_BUILTIN_FALLBACK") == 0);
  std::puts("[PASS] test_gate_builtin_fallback_and_shadow_mode");
}

}  // namespace

int main()
{
  test_prearm_and_engage_ramp();
  test_kinematic_trajectory_gate();
  test_aeb_lease_override_and_reset();
  test_radar_doppler_rotation_and_ttc();
  test_gear_logic_and_c_api();
  test_gate_builtin_fallback_and_shadow_mode();
  std::puts("ALL e2e_safety_supervisor TESTS PASSED");
  return 0;
}
