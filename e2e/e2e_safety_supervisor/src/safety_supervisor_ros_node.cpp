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

#ifdef E2E_WITH_ROS2

#include "e2e_safety_supervisor/safety_supervisor.hpp"

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_control_msgs/msg/control.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <autoware_vehicle_msgs/msg/control_mode_report.hpp>
#include <autoware_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_vehicle_msgs/msg/hazard_lights_command.hpp>
#include <autoware_vehicle_msgs/msg/steering_report.hpp>
#include <autoware_vehicle_msgs/msg/turn_indicators_command.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <radar_msgs/msg/radar_tracks.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#ifdef E2E_WITH_CONTROL_MODE_SRV
#include <autoware_vehicle_msgs/srv/control_mode_command.hpp>
#endif

#ifdef E2E_WITH_CONTROL_GATE_MSGS
#include <tier4_system_msgs/msg/command_source_status.hpp>
#include <tier4_system_msgs/srv/change_command_filter.hpp>
#include <tier4_system_msgs/srv/change_command_source.hpp>
#endif

#ifdef E2E_WITH_IN_LANE_STOP_MSGS
#include <tier4_system_msgs/msg/in_lane_stop_trigger.hpp>
#endif

#ifdef E2E_WITH_RELAY_MSGS
#include <tier4_system_msgs/srv/change_topic_relay_control.hpp>
#endif

#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>

namespace e2e::safety
{

namespace
{

std::string json_get_string(const std::string & json, const std::string & key)
{
  const std::string needle = "\"" + key + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string::npos) return "";
  pos = json.find(':', pos + needle.size());
  if (pos == std::string::npos) return "";
  pos = json.find_first_not_of(" \t\r\n", pos + 1);
  if (pos == std::string::npos || json[pos] != '"') return "";
  std::string out;
  for (std::size_t i = pos + 1; i < json.size(); ++i) {
    if (json[i] == '\\' && i + 1 < json.size()) {
      out.push_back(json[++i]);
    } else if (json[i] == '"') {
      break;
    } else {
      out.push_back(json[i]);
    }
  }
  return out;
}

bool json_get_bool(const std::string & json, const std::string & key, bool fallback = false)
{
  const std::string needle = "\"" + key + "\"";
  std::size_t pos = json.find(needle);
  if (pos == std::string::npos) return fallback;
  pos = json.find(':', pos + needle.size());
  if (pos == std::string::npos) return fallback;
  pos = json.find_first_not_of(" \t\r\n", pos + 1);
  if (pos == std::string::npos) return fallback;
  if (json.compare(pos, 4, "true") == 0) return true;
  if (json.compare(pos, 5, "false") == 0) return false;
  return fallback;
}

std::string json_escape(const std::string & s)
{
  std::ostringstream oss;
  for (char c : s) {
    switch (c) {
      case '\\': oss << "\\\\"; break;
      case '"': oss << "\\\""; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      default: oss << c; break;
    }
  }
  return oss.str();
}

const char * dbw_stage_name(uint8_t s)
{
  switch (s) {
    case 1: return "STANDBY";
    case 2: return "ENGAGED";
    default: return "DISCONNECTED";
  }
}

const char * supervisor_state_name(uint8_t s)
{
  switch (s) {
    case 1: return "MANUAL";
    case 2: return "SHADOW";
    case 3: return "AUTO";
    case 4: return "MRM_STOP";
    default: return "DISCONNECTED";
  }
}

const char * mrm_profile_name(uint8_t p)
{
  switch (p) {
    case 1: return "MODERATE";
    case 2: return "EMERGENCY";
    default: return "NONE";
  }
}

}  // namespace

class SafetySupervisorRosNode : public rclcpp::Node
{
public:
  explicit SafetySupervisorRosNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("e2e_safety_supervisor", options), start_time_(this->now())
  {
    const auto initial_stage = declare_parameter<std::string>("initial_dbw_stage", "DISCONNECTED");
    SupervisorConfig cfg;
    cfg.wheel_base_m = declare_parameter<double>("wheel_base_m", cfg.wheel_base_m);
    cfg.vehicle_width_m = declare_parameter<double>("vehicle_width_m", cfg.vehicle_width_m);
    supervisor_.set_config(cfg);

    if (initial_stage == "STANDBY") {
      supervisor_.request_dbw_stage(now_ns(), DbwStage::STANDBY, false);
    }

    // Publishers aligned with e2e_minimal_vehicle.launch.xml
    const auto tl_qos = rclcpp::QoS(1).reliable().transient_local();
    pub_valid_traj_ = create_publisher<autoware_planning_msgs::msg::Trajectory>(
      "/e2e/validated_trajectory", rclcpp::QoS(1));
    pub_op_mode_ = create_publisher<autoware_adapi_v1_msgs::msg::OperationModeState>(
      "/e2e/operation_mode_state", tl_qos);
    pub_status_ = create_publisher<std_msgs::msg::String>(
      "/e2e/safety_supervisor/status", rclcpp::QoS(10));

#ifdef E2E_WITH_IN_LANE_STOP_MSGS
    pub_in_lane_stop_ = create_publisher<tier4_system_msgs::msg::InLaneStopTrigger>(
      "/system/in_lane_stop/trigger", tl_qos);
#endif

    // Control command gate per-source publishers
    pub_stop_ctrl_ = create_publisher<autoware_control_msgs::msg::Control>(
      "/e2e/cmd/stop/control", rclcpp::QoS(5));
    pub_stop_gear_ = create_publisher<autoware_vehicle_msgs::msg::GearCommand>(
      "/e2e/cmd/stop/gear", rclcpp::QoS(1));
    pub_stop_turn_ = create_publisher<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>(
      "/e2e/cmd/stop/turn_indicators", rclcpp::QoS(1));
    pub_stop_hazard_ = create_publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>(
      "/e2e/cmd/stop/hazard_lights", rclcpp::QoS(1));

    pub_main_gear_ = create_publisher<autoware_vehicle_msgs::msg::GearCommand>(
      "/e2e/cmd/main/gear", rclcpp::QoS(1));
    pub_main_turn_ = create_publisher<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>(
      "/e2e/cmd/main/turn_indicators", rclcpp::QoS(1));
    pub_main_hazard_ = create_publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>(
      "/e2e/cmd/main/hazard_lights", rclcpp::QoS(1));

    pub_mrm_gear_ = create_publisher<autoware_vehicle_msgs::msg::GearCommand>(
      "/e2e/cmd/in_lane_stop/gear", rclcpp::QoS(1));
    pub_mrm_turn_ = create_publisher<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>(
      "/e2e/cmd/in_lane_stop/turn_indicators", rclcpp::QoS(1));
    pub_mrm_hazard_ = create_publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>(
      "/e2e/cmd/in_lane_stop/hazard_lights", rclcpp::QoS(1));

    // Clients for gate & actuation relay (immediately mute relay since stock defaults true!)
#ifdef E2E_WITH_CONTROL_GATE_MSGS
    cli_gate_source_ = create_client<tier4_system_msgs::srv::ChangeCommandSource>(
      "/control/control_command_gate/source/change");
    cli_gate_filter_ = create_client<tier4_system_msgs::srv::ChangeCommandFilter>(
      "/control/control_command_gate/filter/change");
#endif
#ifdef E2E_WITH_RELAY_MSGS
    cli_relay_ = create_client<tier4_system_msgs::srv::ChangeTopicRelayControl>(
      "/e2e/actuation_relay/operate");
#endif
#ifdef E2E_WITH_CONTROL_MODE_SRV
    cli_control_mode_ = create_client<autoware_vehicle_msgs::srv::ControlModeCommand>(
      "/control/control_mode_request");
#endif

    // Control-plane JSON command subscriber (for e2e_orchestrator / CLI).
    sub_cmd_ = create_subscription<std_msgs::msg::String>(
      "/e2e/safety_supervisor/command", rclcpp::QoS(10).reliable(),
      [this](const std_msgs::msg::String::ConstSharedPtr msg) { on_command(msg->data); });

    // Subscribers
    sub_raw_traj_ = create_subscription<autoware_planning_msgs::msg::Trajectory>(
      "/e2e/raw_trajectory", rclcpp::QoS(1),
      [this](const autoware_planning_msgs::msg::Trajectory::ConstSharedPtr msg) {
        TrajectoryMsg out;
        out.capture_timestamp_ns =
          static_cast<uint64_t>(msg->header.stamp.sec) * 1'000'000'000ULL +
          static_cast<uint64_t>(msg->header.stamp.nanosec);
        out.points.reserve(msg->points.size());
        for (const auto & p : msg->points) {
          const double siny = 2.0 * (p.pose.orientation.w * p.pose.orientation.z +
                                     p.pose.orientation.x * p.pose.orientation.y);
          const double cosy = 1.0 - 2.0 * (p.pose.orientation.y * p.pose.orientation.y +
                                           p.pose.orientation.z * p.pose.orientation.z);
          Waypoint2D w;
          w.x = static_cast<float>(p.pose.position.x);
          w.y = static_cast<float>(p.pose.position.y);
          w.yaw = static_cast<float>(std::atan2(siny, cosy));
          w.vx = p.longitudinal_velocity_mps;
          w.ax = p.acceleration_mps2;
          w.time_from_start_s =
            static_cast<float>(p.time_from_start.sec) +
            static_cast<float>(p.time_from_start.nanosec) * 1e-9f;
          out.points.push_back(w);
        }
        if (supervisor_.feed_trajectory(now_ns(), out)) {
          pub_valid_traj_->publish(*msg);
        }
      });

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::QoS(1),
      [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        const double siny = 2.0 * (msg->pose.pose.orientation.w * msg->pose.pose.orientation.z +
                                   msg->pose.pose.orientation.x * msg->pose.pose.orientation.y);
        const double cosy = 1.0 - 2.0 * (msg->pose.pose.orientation.y * msg->pose.pose.orientation.y +
                                         msg->pose.pose.orientation.z * msg->pose.pose.orientation.z);
        ego_.received = true;
        ego_.stamp_ns = now_ns();
        ego_.x = msg->pose.pose.position.x;
        ego_.y = msg->pose.pose.position.y;
        ego_.yaw = std::atan2(siny, cosy);
        ego_.vx = msg->twist.twist.linear.x;
        supervisor_.update_ego(ego_);
      });

    sub_steer_ = create_subscription<autoware_vehicle_msgs::msg::SteeringReport>(
      "/vehicle/status/steering_status", rclcpp::QoS(1),
      [this](const autoware_vehicle_msgs::msg::SteeringReport::ConstSharedPtr msg) {
        ego_.steer_rad = msg->steering_tire_angle;
        supervisor_.update_ego(ego_);
      });

    sub_ctrl_mode_ = create_subscription<autoware_vehicle_msgs::msg::ControlModeReport>(
      "/vehicle/status/control_mode", rclcpp::QoS(1),
      [this](const autoware_vehicle_msgs::msg::ControlModeReport::ConstSharedPtr msg) {
        ego_.control_mode_report = msg->mode;
        supervisor_.set_human_override(now_ns(), false, msg->mode);
      });

#ifdef E2E_WITH_CONTROL_GATE_MSGS
    sub_gate_src_ = create_subscription<tier4_system_msgs::msg::CommandSourceStatus>(
      "/control/control_command_gate/source/status", tl_qos,
      [this](const tier4_system_msgs::msg::CommandSourceStatus::ConstSharedPtr msg) {
        gate_in_.reported_source_valid = true;
        gate_in_.reported_source_id = msg->source;
        supervisor_.update_gate_ready(gate_in_);
      });
#endif

    sub_diag_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", rclcpp::QoS(10),
      [this](const diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr msg) {
        const uint64_t t = now_ns();
        for (const auto & st : msg->status) {
          if (
            st.hardware_id == "autonomous_emergency_braking" &&
            st.name.find("aeb_emergency_stop") != std::string::npos) {
            AebDiagInput aeb;
            aeb.present = true;
            aeb.stamp_ns = t;
            aeb.level = st.level;
            supervisor_.set_aeb_status(aeb);
          } else if (st.name.find("timeout_stop") != std::string::npos) {
            gate_in_.timeout_stop_ok = (st.level == diagnostic_msgs::msg::DiagnosticStatus::OK);
          } else if (st.name.find("timeout_main") != std::string::npos) {
            gate_in_.timeout_main_ok = (st.level == diagnostic_msgs::msg::DiagnosticStatus::OK);
          } else if (st.name.find("timeout_in_lane_stop") != std::string::npos) {
            gate_in_.timeout_in_lane_stop_ok =
              (st.level == diagnostic_msgs::msg::DiagnosticStatus::OK);
          }
        }
        gate_in_.diag_tick_elapsed = ((this->now() - start_time_).seconds() >= 0.5);
        supervisor_.update_gate_ready(gate_in_);
      });

    sub_radar_ = create_subscription<radar_msgs::msg::RadarTracks>(
      "/sensing/radar/front_center/tracks", rclcpp::SensorDataQoS(),
      [this](const radar_msgs::msg::RadarTracks::ConstSharedPtr msg) {
        ++radar_frame_id_;
        const uint64_t t = now_ns();
        for (const auto & tr : msg->tracks) {
          RadarTargetInput r;
          r.frame_id = radar_frame_id_;
          r.stamp_ns = t;
          r.pos_x_radar = tr.position.x;
          r.pos_y_radar = tr.position.y;
          r.pos_z_radar = tr.position.z;
          r.vel_x_radar = tr.velocity.x;
          r.vel_y_radar = tr.velocity.y;
          r.vel_z_radar = tr.velocity.z;
          const double d = std::hypot(tr.position.x, tr.position.y);
          r.v_radial =
            (d > 1e-3) ? ((tr.position.x * tr.velocity.x + tr.position.y * tr.velocity.y) / d) : 0.0;
          supervisor_.feed_radar_target(r);
        }
      });

    // 100 Hz supervisor control-plane loop
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() { on_timer(); });
  }

private:
  uint64_t now_ns()
  {
    const int64_t ns = this->get_clock()->now().nanoseconds();
    return (ns > 0) ? static_cast<uint64_t>(ns) : 0ULL;
  }

  void on_command(const std::string & payload)
  {
    const uint64_t t = now_ns();
    const std::string cmd = json_get_string(payload, "cmd");
    if (cmd == "dbw_stage") {
      const std::string target = json_get_string(payload, "target");
      const bool confirm = json_get_bool(payload, "confirm", false);
      if (target == "DISCONNECTED") {
        supervisor_.request_dbw_stage(t, DbwStage::DISCONNECTED, confirm);
      } else if (target == "STANDBY") {
        supervisor_.request_dbw_stage(t, DbwStage::STANDBY, confirm);
      } else if (target == "ENGAGED") {
        supervisor_.request_dbw_stage(t, DbwStage::ENGAGED, confirm);
      }
    } else if (cmd == "mode") {
      const std::string mode = json_get_string(payload, "mode");
      if (mode == "MANUAL") {
        supervisor_.request_mode(t, SupervisorState::MANUAL);
      } else if (mode == "SHADOW") {
        supervisor_.request_mode(t, SupervisorState::SHADOW);
      } else if (mode == "AUTO") {
        supervisor_.request_mode(t, SupervisorState::AUTO);
      }
    } else if (cmd == "estop") {
      const std::string profile = json_get_string(payload, "profile");
      const MrmProfile p = (profile == "MODERATE") ? MrmProfile::MODERATE : MrmProfile::EMERGENCY;
      supervisor_.trigger_estop(t, p);
    } else if (cmd == "reset_mrm") {
      supervisor_.reset_mrm(t);
    }
    publish_status(supervisor_.get_snapshot());
  }

  void publish_status(const E2ESupervisorSnapshot & snap)
  {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "{\"stage\":\"" << dbw_stage_name(snap.dbw_stage) << "\""
        << ",\"stage_code\":" << static_cast<int>(snap.dbw_stage)
        << ",\"supervisor_state\":\"" << supervisor_state_name(snap.state) << "\""
        << ",\"supervisor_state_code\":" << static_cast<int>(snap.state)
        << ",\"mrm_profile\":\"" << mrm_profile_name(snap.mrm_profile) << "\""
        << ",\"mrm_profile_code\":" << static_cast<int>(snap.mrm_profile)
        << ",\"relay_on\":" << ((snap.relay_on != 0u) ? "true" : "false")
        << ",\"gate_source\":" << snap.gate_source_id
        << ",\"gear_cmd\":" << static_cast<int>(snap.gear_cmd)
        << ",\"pre_arm_ok\":" << ((snap.pre_arm_ok != 0u) ? "true" : "false")
        << ",\"pre_arm_mask\":" << snap.pre_arm_mask
        << ",\"override_latched\":" << ((snap.override_latched != 0u) ? "true" : "false")
        << ",\"estop_latched\":" << ((snap.estop_latched != 0u) ? "true" : "false")
        << ",\"radar_ttc_s\":" << snap.min_radar_ttc_s
        << ",\"traj_valid\":" << ((snap.traj_valid != 0u) ? "true" : "false")
        << ",\"last_traj_age_ms\":" << snap.last_traj_age_ms
        << ",\"mrm_reason\":\"" << json_escape(snap.fault_reason) << "\"}";
    std_msgs::msg::String msg;
    msg.data = oss.str();
    pub_status_->publish(msg);
  }

  void on_timer()
  {
    const uint64_t t = now_ns();
    const auto pre_snap = supervisor_.get_snapshot();
    gate_in_.stop_streaming_ok = true;
    supervisor_.update_gate_ready(gate_in_);
    supervisor_.step(t);
    const auto snap = supervisor_.get_snapshot();

    // Publish stop source control + gear/lights
    autoware_control_msgs::msg::Control stop_ctrl;
    stop_ctrl.stamp = this->now();
    stop_ctrl.longitudinal.stamp = stop_ctrl.stamp;
    stop_ctrl.lateral.stamp = stop_ctrl.stamp;
    stop_ctrl.longitudinal.velocity = snap.stop_cmd_velocity;
    stop_ctrl.longitudinal.acceleration = snap.stop_cmd_acceleration;
    stop_ctrl.lateral.steering_tire_angle = snap.stop_cmd_steering;
    pub_stop_ctrl_->publish(stop_ctrl);

    autoware_vehicle_msgs::msg::GearCommand gear;
    gear.stamp = stop_ctrl.stamp;
    gear.command = snap.gear_cmd;
    autoware_vehicle_msgs::msg::TurnIndicatorsCommand turn;
    turn.stamp = stop_ctrl.stamp;
    turn.command = snap.turn_indicators_cmd;
    autoware_vehicle_msgs::msg::HazardLightsCommand hazard;
    hazard.stamp = stop_ctrl.stamp;
    hazard.command = snap.hazard_lights_cmd;

    pub_stop_gear_->publish(gear);
    pub_stop_turn_->publish(turn);
    pub_stop_hazard_->publish(hazard);
    pub_main_gear_->publish(gear);
    pub_main_turn_->publish(turn);
    pub_main_hazard_->publish(hazard);
    pub_mrm_gear_->publish(gear);
    pub_mrm_turn_->publish(turn);
    pub_mrm_hazard_->publish(hazard);

    // Publish OperationModeState
    autoware_adapi_v1_msgs::msg::OperationModeState op;
    op.stamp = stop_ctrl.stamp;
    op.mode = snap.op_mode;
    op.is_autoware_control_enabled = (snap.op_mode_autoware_enabled != 0u);
    op.is_in_transition = (snap.transition_filter != 0u);
    op.is_autonomous_mode_available = (snap.pre_arm_ok != 0u);
    op.is_stop_mode_available = true;
    pub_op_mode_->publish(op);

#ifdef E2E_WITH_IN_LANE_STOP_MSGS
    // Bug 2 fix: publish InLaneStopTrigger.trigger bool
    if (snap.in_lane_stop_trigger != last_trigger_ || snap.mrm_profile != last_mrm_profile_) {
      tier4_system_msgs::msg::InLaneStopTrigger trig;
      trig.stamp = stop_ctrl.stamp;
      trig.trigger = (snap.in_lane_stop_trigger != 0u);
      trig.profile = (snap.mrm_profile == static_cast<uint8_t>(MrmProfile::EMERGENCY))
                       ? tier4_system_msgs::msg::InLaneStopTrigger::PROFILE_EMERGENCY
                       : tier4_system_msgs::msg::InLaneStopTrigger::PROFILE_MODERATE;
      pub_in_lane_stop_->publish(trig);
      last_trigger_ = snap.in_lane_stop_trigger;
      last_mrm_profile_ = snap.mrm_profile;
    }
#endif

#ifdef E2E_WITH_RELAY_MSGS
    // Issue actuation relay toggle on change OR once on startup (overrides default true!)
    if (!relay_initialized_ || snap.relay_on != last_relay_on_) {
      if (cli_relay_->service_is_ready()) {
        auto req = std::make_shared<tier4_system_msgs::srv::ChangeTopicRelayControl::Request>();
        req->relay_on = (snap.relay_on != 0u);
        cli_relay_->async_send_request(req);
        relay_initialized_ = true;
        last_relay_on_ = snap.relay_on;
      }
    }
#endif

#ifdef E2E_WITH_CONTROL_GATE_MSGS
    // Gate source & transition filter commands on change
    if (snap.gate_source_id != last_gate_source_ && snap.gate_source_id != kGateBuiltin) {
      if (cli_gate_source_->service_is_ready()) {
        auto req = std::make_shared<tier4_system_msgs::srv::ChangeCommandSource::Request>();
        req->source = snap.gate_source_id;
        cli_gate_source_->async_send_request(req);
        last_gate_source_ = snap.gate_source_id;
      }
    }
    if (snap.transition_filter != pre_snap.transition_filter) {
      if (cli_gate_filter_->service_is_ready()) {
        auto req = std::make_shared<tier4_system_msgs::srv::ChangeCommandFilter::Request>();
        req->filter = (snap.transition_filter != 0u);
        cli_gate_filter_->async_send_request(req);
      }
    }
#else
    (void)pre_snap;
#endif

    // Publish status at 10 Hz (every 10th 100 Hz tick).
    if ((++status_tick_ % 10u) == 0u) {
      publish_status(snap);
    }
  }

  SafetySupervisor supervisor_;
  rclcpp::Time start_time_;
  EgoState ego_{};
  GateStatusInput gate_in_{};
  uint64_t radar_frame_id_{0};
  uint64_t status_tick_{0};
#ifdef E2E_WITH_RELAY_MSGS
  bool relay_initialized_{false};
  uint8_t last_relay_on_{0};
#endif
#ifdef E2E_WITH_CONTROL_GATE_MSGS
  uint16_t last_gate_source_{kGateBuiltin};
#endif
#ifdef E2E_WITH_IN_LANE_STOP_MSGS
  uint8_t last_trigger_{0};
  uint8_t last_mrm_profile_{0};
#endif

  rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr pub_valid_traj_;
  rclcpp::Publisher<autoware_adapi_v1_msgs::msg::OperationModeState>::SharedPtr pub_op_mode_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
#ifdef E2E_WITH_IN_LANE_STOP_MSGS
  rclcpp::Publisher<tier4_system_msgs::msg::InLaneStopTrigger>::SharedPtr pub_in_lane_stop_;
#endif
  rclcpp::Publisher<autoware_control_msgs::msg::Control>::SharedPtr pub_stop_ctrl_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::GearCommand>::SharedPtr pub_stop_gear_,
    pub_main_gear_, pub_mrm_gear_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::TurnIndicatorsCommand>::SharedPtr pub_stop_turn_,
    pub_main_turn_, pub_mrm_turn_;
  rclcpp::Publisher<autoware_vehicle_msgs::msg::HazardLightsCommand>::SharedPtr pub_stop_hazard_,
    pub_main_hazard_, pub_mrm_hazard_;

#ifdef E2E_WITH_CONTROL_GATE_MSGS
  rclcpp::Client<tier4_system_msgs::srv::ChangeCommandSource>::SharedPtr cli_gate_source_;
  rclcpp::Client<tier4_system_msgs::srv::ChangeCommandFilter>::SharedPtr cli_gate_filter_;
#endif
#ifdef E2E_WITH_RELAY_MSGS
  rclcpp::Client<tier4_system_msgs::srv::ChangeTopicRelayControl>::SharedPtr cli_relay_;
#endif
#ifdef E2E_WITH_CONTROL_MODE_SRV
  rclcpp::Client<autoware_vehicle_msgs::srv::ControlModeCommand>::SharedPtr cli_control_mode_;
#endif

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_cmd_;
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr sub_raw_traj_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::SteeringReport>::SharedPtr sub_steer_;
  rclcpp::Subscription<autoware_vehicle_msgs::msg::ControlModeReport>::SharedPtr sub_ctrl_mode_;
#ifdef E2E_WITH_CONTROL_GATE_MSGS
  rclcpp::Subscription<tier4_system_msgs::msg::CommandSourceStatus>::SharedPtr sub_gate_src_;
#endif
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr sub_diag_;
  rclcpp::Subscription<radar_msgs::msg::RadarTracks>::SharedPtr sub_radar_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace e2e::safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<e2e::safety::SafetySupervisorRosNode>());
  rclcpp::shutdown();
  return 0;
}

#endif  // E2E_WITH_ROS2
