// Copyright 2026 E2E Middleware Project.
// Licensed under the Apache License, Version 2.0.

#ifdef E2E_WITH_ROS2

#include "e2e_runtime_bridge/runtime_bridge.hpp"

#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <cmath>
#include <memory>
#include <sstream>
#include <string>

namespace e2e::bridge
{

class RuntimeBridgeRosNode : public rclcpp::Node
{
public:
  explicit RuntimeBridgeRosNode(const rclcpp::NodeOptions & options)
  : Node("e2e_runtime_bridge", options)
  {
    const std::string host = declare_parameter<std::string>("agent_host", "127.0.0.1");
    const int port = declare_parameter<int>("agent_data_port", 8421);
    const std::string session_id = declare_parameter<std::string>("session_id", "local");

    pub_traj_ = create_publisher<autoware_planning_msgs::msg::Trajectory>(
      "/e2e/raw_trajectory", rclcpp::QoS(1).reliable());
    pub_metrics_ = create_publisher<std_msgs::msg::String>(
      "/e2e/bridge/metrics", rclcpp::QoS(10));
    pub_shadow_ = create_publisher<std_msgs::msg::String>(
      "/e2e/shadow/metrics", rclcpp::QoS(10));

    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::QoS(10).reliable(),
      std::bind(&RuntimeBridgeRosNode::on_odom, this, std::placeholders::_1));

    LanClientConfig cfg;
    cfg.host = host;
    cfg.data_port = static_cast<uint16_t>(port);
    cfg.session_id_hash = fnv1a_64(session_id);
    client_ = std::make_unique<LanInferenceClient>(cfg);
    client_->set_trajectory_callback(
      std::bind(&RuntimeBridgeRosNode::on_trajectory_response, this, std::placeholders::_1));
    client_->connect();

    shadow_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&RuntimeBridgeRosNode::on_shadow_timer, this));
  }

private:
  void on_odom(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    const auto & p = msg->pose.pose.position;
    const auto & q = msg->pose.pose.orientation;
    const float yaw = static_cast<float>(std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
    const Mat4f T = Mat4f::from_xy_yaw(
      static_cast<float>(p.x), static_cast<float>(p.y), yaw, static_cast<float>(p.z));
    core_.record_ego_pose(
      steady_now_ns(), T, static_cast<float>(msg->twist.twist.linear.x),
      static_cast<float>(msg->twist.twist.linear.y),
      static_cast<float>(msg->twist.twist.angular.z));
  }

  void on_trajectory_response(const TrajectoryResponsePacket & resp)
  {
    const uint64_t now_ns = steady_now_ns();
    auto transformed = core_.transform_response(resp, now_ns, true);
    if (!transformed.has_value()) {
      return;
    }

    autoware_planning_msgs::msg::Trajectory msg;
    msg.header.frame_id = "odom";
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(transformed->trajectory.capture_timestamp_ns));
    msg.points.reserve(transformed->trajectory.points.size());
    for (const auto & wp : transformed->trajectory.points) {
      autoware_planning_msgs::msg::TrajectoryPoint tp;
      tp.pose.position.x = wp.x;
      tp.pose.position.y = wp.y;
      tp.pose.orientation.z = std::sin(wp.yaw * 0.5f);
      tp.pose.orientation.w = std::cos(wp.yaw * 0.5f);
      tp.longitudinal_velocity_mps = wp.vx;
      tp.acceleration_mps2 = wp.ax;
      tp.time_from_start = rclcpp::Duration::from_seconds(wp.time_from_start_s);
      msg.points.push_back(tp);
    }
    pub_traj_->publish(msg);

    std_msgs::msg::String m;
    std::ostringstream oss;
    oss << "{\"frame_id\":" << transformed->metrics.frame_id
        << ",\"capture_timestamp_ns\":" << transformed->metrics.capture_timestamp_ns
        << ",\"infer_ms\":" << transformed->metrics.infer_ms
        << ",\"backbone_age_ms\":" << transformed->metrics.backbone_age_ms
        << ",\"e2e_age_ms\":" << transformed->metrics.e2e_age_ms << "}";
    m.data = oss.str();
    pub_metrics_->publish(m);
  }

  void on_shadow_timer()
  {
    const auto evals = core_.evaluate_shadow(steady_now_ns());
    for (const auto & e : evals) {
      std_msgs::msg::String msg;
      std::ostringstream oss;
      oss << "{\"frame_id\":" << e.frame_id << ",\"horizon_s\":" << static_cast<int>(e.horizon_s)
          << ",\"ade_m\":" << e.err.ade_m << ",\"fde_m\":" << e.err.fde_m
          << ",\"lon_err_m\":" << e.err.lon_err_m << ",\"lat_err_m\":" << e.err.lat_err_m
          << ",\"heading_err_deg\":" << e.err.heading_err_deg
          << ",\"triggered\":" << (e.divergence_triggered ? "true" : "false") << "}";
      msg.data = oss.str();
      pub_shadow_->publish(msg);
    }
  }

  RuntimeBridgeCore core_;
  std::unique_ptr<LanInferenceClient> client_;
  rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr pub_traj_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_metrics_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_shadow_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr shadow_timer_;
};

}  // namespace e2e::bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<e2e::bridge::RuntimeBridgeRosNode>(rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}

#endif  // E2E_WITH_ROS2
