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

#include <cstring>

struct E2ESupervisorHandle
{
  e2e::safety::SafetySupervisor impl;
};

extern "C" {

E2ESupervisorHandle * e2e_sup_create(void)
{
  return new E2ESupervisorHandle{};
}

void e2e_sup_destroy(E2ESupervisorHandle * handle)
{
  delete handle;
}

void e2e_sup_update_ego(
  E2ESupervisorHandle * handle,
  uint64_t stamp_ns,
  double x,
  double y,
  double yaw,
  double vx,
  double steer_rad,
  uint8_t control_mode_report)
{
  if (handle == nullptr) return;
  e2e::safety::EgoState ego;
  ego.received = true;
  ego.stamp_ns = stamp_ns;
  ego.x = x;
  ego.y = y;
  ego.yaw = yaw;
  ego.vx = vx;
  ego.steer_rad = steer_rad;
  ego.control_mode_report = control_mode_report;
  handle->impl.update_ego(ego);
}

void e2e_sup_update_gate_ready(
  E2ESupervisorHandle * handle,
  uint8_t timeout_stop_ok,
  uint8_t timeout_main_ok,
  uint8_t timeout_in_lane_stop_ok,
  uint8_t diag_tick_elapsed,
  uint16_t reported_source_id,
  uint8_t stop_streaming_ok)
{
  if (handle == nullptr) return;
  e2e::safety::GateStatusInput gate;
  gate.timeout_stop_ok = (timeout_stop_ok != 0u);
  gate.timeout_main_ok = (timeout_main_ok != 0u);
  gate.timeout_in_lane_stop_ok = (timeout_in_lane_stop_ok != 0u);
  gate.diag_tick_elapsed = (diag_tick_elapsed != 0u);
  gate.reported_source_valid = true;
  gate.reported_source_id = reported_source_id;
  gate.stop_streaming_ok = (stop_streaming_ok != 0u);
  handle->impl.update_gate_ready(gate);
}

void e2e_sup_update_model_health(
  E2ESupervisorHandle * handle,
  uint8_t warmed_up,
  uint8_t agent_lease_ok,
  uint32_t valid_modality_mask,
  uint32_t required_modality_mask)
{
  if (handle == nullptr) return;
  e2e::safety::ModelHealthInput health;
  health.warmed_up = (warmed_up != 0u);
  health.agent_lease_ok = (agent_lease_ok != 0u);
  health.valid_modality_mask = valid_modality_mask;
  health.required_modality_mask = required_modality_mask;
  handle->impl.update_model_health(health);
}

int32_t e2e_sup_feed_trajectory(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint64_t capture_timestamp_ns,
  const E2EWaypointC * points,
  size_t count)
{
  if (handle == nullptr) return 0;
  e2e::TrajectoryMsg traj;
  traj.capture_timestamp_ns = capture_timestamp_ns;
  if (points != nullptr && count > 0) {
    traj.points.reserve(count);
    for (size_t i = 0; i < count; ++i) {
      traj.points.push_back(e2e::Waypoint2D{
        points[i].x,
        points[i].y,
        points[i].yaw,
        points[i].vx,
        points[i].ax,
        points[i].time_from_start_s});
    }
  }
  return handle->impl.feed_trajectory(now_ns, traj) ? 1 : 0;
}

void e2e_sup_feed_radar_target(
  E2ESupervisorHandle * handle,
  uint64_t frame_id,
  uint64_t stamp_ns,
  double pos_x_radar,
  double pos_y_radar,
  double pos_z_radar,
  double vel_x_radar,
  double vel_y_radar,
  double vel_z_radar,
  double v_radial)
{
  if (handle == nullptr) return;
  e2e::safety::RadarTargetInput t;
  t.frame_id = frame_id;
  t.stamp_ns = stamp_ns;
  t.pos_x_radar = pos_x_radar;
  t.pos_y_radar = pos_y_radar;
  t.pos_z_radar = pos_z_radar;
  t.vel_x_radar = vel_x_radar;
  t.vel_y_radar = vel_y_radar;
  t.vel_z_radar = vel_z_radar;
  t.v_radial = v_radial;
  handle->impl.feed_radar_target(t);
}

void e2e_sup_set_aeb_status(
  E2ESupervisorHandle * handle,
  uint64_t stamp_ns,
  uint8_t diag_level,
  uint8_t present)
{
  if (handle == nullptr) return;
  e2e::safety::AebDiagInput aeb;
  aeb.stamp_ns = stamp_ns;
  aeb.level = diag_level;
  aeb.present = (present != 0u);
  handle->impl.set_aeb_status(aeb);
}

void e2e_sup_set_human_override(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t override_active,
  uint8_t control_mode_report)
{
  if (handle == nullptr) return;
  handle->impl.set_human_override(now_ns, override_active != 0u, control_mode_report);
}

int32_t e2e_sup_request_dbw_stage(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t target_stage,
  uint8_t confirm)
{
  if (handle == nullptr || target_stage > 2u) return 0;
  return handle->impl.request_dbw_stage(
           now_ns, static_cast<e2e::DbwStage>(target_stage), confirm != 0u)
           ? 1
           : 0;
}

int32_t e2e_sup_request_mode(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t target_state)
{
  if (handle == nullptr || target_state > 4u) return 0;
  return handle->impl.request_mode(now_ns, static_cast<e2e::SupervisorState>(target_state)) ? 1 : 0;
}

void e2e_sup_trigger_estop(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t mrm_profile)
{
  if (handle == nullptr || mrm_profile > 2u) return;
  handle->impl.trigger_estop(now_ns, static_cast<e2e::MrmProfile>(mrm_profile));
}

int32_t e2e_sup_reset_mrm(
  E2ESupervisorHandle * handle,
  uint64_t now_ns)
{
  if (handle == nullptr) return 0;
  return handle->impl.reset_mrm(now_ns) ? 1 : 0;
}

void e2e_sup_step(
  E2ESupervisorHandle * handle,
  uint64_t now_ns)
{
  if (handle == nullptr) return;
  handle->impl.step(now_ns);
}

void e2e_sup_get_snapshot(
  const E2ESupervisorHandle * handle,
  E2ESupervisorSnapshot * out_snapshot)
{
  if (out_snapshot == nullptr) return;
  if (handle == nullptr) {
    std::memset(out_snapshot, 0, sizeof(*out_snapshot));
    return;
  }
  *out_snapshot = handle->impl.get_snapshot();
}

}  // extern "C"
