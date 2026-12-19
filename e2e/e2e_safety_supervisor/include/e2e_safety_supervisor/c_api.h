/*
 * Copyright 2026 E2E Middleware Project.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef E2E_SAFETY_SUPERVISOR__C_API_H_
#define E2E_SAFETY_SUPERVISOR__C_API_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Opaque handle to e2e::safety::SafetySupervisor */
typedef struct E2ESupervisorHandle E2ESupervisorHandle;

/* Pure-C POD waypoint matching e2e::Waypoint2D */
typedef struct E2EWaypointC {
  float x;
  float y;
  float yaw;
  float vx;
  float ax;
  float time_from_start_s;
} E2EWaypointC;

/* Gate source IDs (aligned with control_command_gate.e2e.param.yaml) */
enum {
  E2E_GATE_SRC_BUILTIN = 0,
  E2E_GATE_SRC_STOP = 11,
  E2E_GATE_SRC_MAIN = 12,
  E2E_GATE_SRC_IN_LANE_STOP = 22
};

/* GearCommand values (aligned with autoware_vehicle_msgs/msg/GearCommand) */
enum {
  E2E_GEAR_NONE = 0,
  E2E_GEAR_NEUTRAL = 1,
  E2E_GEAR_DRIVE = 2,
  E2E_GEAR_REVERSE = 20,
  E2E_GEAR_PARK = 22
};

/* Pre-arm checklist bit positions in E2ESupervisorSnapshot::pre_arm_mask */
enum {
  E2E_PREARM_DBW_STANDBY = 1u << 0,
  E2E_PREARM_ODOM_FRESH = 1u << 1,
  E2E_PREARM_AEB_HEALTHY = 1u << 2,
  E2E_PREARM_MODEL_TRAJ_FRESH = 1u << 3,
  E2E_PREARM_AGENT_LEASE_OK = 1u << 4,
  E2E_PREARM_MODALITIES_VALID = 1u << 5,
  E2E_PREARM_GATE_READY = 1u << 6,
  E2E_PREARM_STOP_STREAMING = 1u << 7,
  E2E_PREARM_NO_LATCHED_FAULT = 1u << 8,
  E2E_PREARM_ALL_MASK = 0x1FFu
};

/* Snapshot of supervisor outputs & diagnostics for ctypes / telemetry consumers */
typedef struct E2ESupervisorSnapshot {
  uint8_t dbw_stage;                  /* 0=DISCONNECTED, 1=STANDBY, 2=ENGAGED */
  uint8_t state;                      /* 0=DISCONNECTED, 1=MANUAL, 2=SHADOW, 3=AUTO, 4=MRM_STOP */
  uint8_t mrm_profile;                /* 0=NONE, 1=MODERATE, 2=EMERGENCY */
  uint8_t relay_on;                   /* 0=muted, 1=closed */

  uint16_t gate_source_id;            /* 0, 11, 12, 22 */
  uint8_t transition_filter;          /* 1 while in 1.2s engagement ramp */
  uint8_t in_lane_stop_trigger;       /* Bug 2 fix: maps to InLaneStopTrigger.trigger */

  uint8_t op_mode;                    /* 1=STOP, 2=AUTONOMOUS */
  uint8_t op_mode_autoware_enabled;   /* 0 or 1 */
  uint8_t gear_cmd;                   /* 0=NONE, 1=NEUTRAL, 2=DRIVE, 20=REVERSE, 22=PARK */
  uint8_t hazard_lights_cmd;          /* 1=DISABLE, 2=ENABLE */

  uint8_t turn_indicators_cmd;        /* 1=DISABLE */
  uint8_t override_latched;           /* 0 or 1 */
  uint8_t estop_latched;              /* 0 or 1 */
  uint8_t pre_arm_ok;                 /* 1 iff (pre_arm_mask & ALL) == ALL */

  uint32_t pre_arm_mask;              /* 9-bit mask (E2E_PREARM_*) */
  uint32_t warn_flags;                /* bit0=TRAJ_AGE, bit1=AEB, bit2=TTC, bit3=LEASE, bit4=REJECT */

  uint8_t aeb_emerg_active;           /* 0 or 1 */
  uint8_t radar_ttc_warn;             /* 0 or 1 */
  uint8_t radar_ttc_emerg;            /* 0 or 1 */
  uint8_t traj_valid;                 /* 1 if last fed frame passed kinematic gate */

  float stop_cmd_velocity;            /* 0.0 m/s */
  float stop_cmd_acceleration;        /* -1.5 m/s^2 hold decel */
  float stop_cmd_steering;            /* current steering tire angle [rad] */
  float last_traj_age_ms;             /* now - capture_timestamp_ns [ms] */

  float min_radar_ttc_s;              /* INF / 999.0 if no closing target */
  float max_traj_curvature;           /* [1/m] of last checked trajectory */
  float ego_lat_offset_m;             /* [m] closest-point lateral offset */
  float ego_yaw_dev_rad;              /* [rad] closest-point yaw deviation */

  uint64_t accepted_traj_count;
  uint64_t rejected_traj_count;
  uint64_t last_accepted_traj_ns;
  uint64_t last_capture_timestamp_ns;

  char fault_reason[64];
  char traj_reject_reason[64];
} E2ESupervisorSnapshot;

E2ESupervisorHandle * e2e_sup_create(void);
void e2e_sup_destroy(E2ESupervisorHandle * handle);

void e2e_sup_update_ego(
  E2ESupervisorHandle * handle,
  uint64_t stamp_ns,
  double x,
  double y,
  double yaw,
  double vx,
  double steer_rad,
  uint8_t control_mode_report);

void e2e_sup_update_gate_ready(
  E2ESupervisorHandle * handle,
  uint8_t timeout_stop_ok,
  uint8_t timeout_main_ok,
  uint8_t timeout_in_lane_stop_ok,
  uint8_t diag_tick_elapsed,
  uint16_t reported_source_id,
  uint8_t stop_streaming_ok);

void e2e_sup_update_model_health(
  E2ESupervisorHandle * handle,
  uint8_t warmed_up,
  uint8_t agent_lease_ok,
  uint32_t valid_modality_mask,
  uint32_t required_modality_mask);

int32_t e2e_sup_feed_trajectory(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint64_t capture_timestamp_ns,
  const E2EWaypointC * points,
  size_t count);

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
  double v_radial);

void e2e_sup_set_aeb_status(
  E2ESupervisorHandle * handle,
  uint64_t stamp_ns,
  uint8_t diag_level,
  uint8_t present);

void e2e_sup_set_human_override(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t override_active,
  uint8_t control_mode_report);

int32_t e2e_sup_request_dbw_stage(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t target_stage,
  uint8_t confirm);

int32_t e2e_sup_request_mode(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t target_state);

void e2e_sup_trigger_estop(
  E2ESupervisorHandle * handle,
  uint64_t now_ns,
  uint8_t mrm_profile);

int32_t e2e_sup_reset_mrm(
  E2ESupervisorHandle * handle,
  uint64_t now_ns);

void e2e_sup_step(
  E2ESupervisorHandle * handle,
  uint64_t now_ns);

void e2e_sup_get_snapshot(
  const E2ESupervisorHandle * handle,
  E2ESupervisorSnapshot * out_snapshot);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif  /* E2E_SAFETY_SUPERVISOR__C_API_H_ */
