#ifdef E2E_WITH_ROS2

#include "e2e_sensor_hub/local_odom_integrator.hpp"
#include "e2e_sensor_hub/sensor_hub.hpp"
#include "e2e_sensor_hub/shm_ring.hpp"

#include <geometry_msgs/msg/accel_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#ifdef E2E_WITH_AUTOWARE_VEHICLE_MSGS
#include <autoware_vehicle_msgs/msg/velocity_report.hpp>
#endif

#ifdef E2E_WITH_RADAR_MSGS
#include <radar_msgs/msg/radar_tracks.hpp>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace e2e::sensor_hub
{

namespace
{

struct CachedTransform
{
  double tx{0.0};
  double ty{0.0};
  double tz{0.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  double qw{1.0};
};

struct CameraCalibration
{
  bool valid{false};
  uint32_t width{0};
  uint32_t height{0};
  std::array<double, 9> k{};
  std::vector<double> d;
  std::string frame_id;
};

uint64_t steady_monotonic_ns()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

uint64_t ros_stamp_to_u64_ns(const builtin_interfaces::msg::Time & stamp)
{
  const int64_t ns = rclcpp::Time(stamp).nanoseconds();
  return (ns > 0) ? static_cast<uint64_t>(ns) : 0ULL;
}

AnchorMode parse_anchor_mode(const std::string & s)
{
  if (s == "LIDAR_MAIN") return AnchorMode::LIDAR_MAIN;
  if (s == "CAM_FRONT") return AnchorMode::CAM_FRONT;
  if (s == "FIXED_TIMER") return AnchorMode::FIXED_TIMER;
  return AnchorMode::AUTO;
}

ClockDomain parse_clock_domain(const std::string & s)
{
  if (s == "MONOTONIC_HOST") return ClockDomain::MONOTONIC_HOST;
  if (s == "SENSOR_HW_OFFSET") return ClockDomain::SENSOR_HW_OFFSET;
  return ClockDomain::UNIX_EPOCH;
}

}  // namespace

class SensorHubRosNode : public rclcpp::Node
{
public:
  explicit SensorHubRosNode(const rclcpp::NodeOptions & options)
  : Node("e2e_sensor_hub_node", options)
  {
    const std::string shm_name = declare_parameter<std::string>("shm_name", "/e2e_obs_ring");
    base_frame_id_ = declare_parameter<std::string>("base_frame_id", "base_link");
    odom_frame_id_ = declare_parameter<std::string>("odom_frame_id", "odom");

    const bool use_se3_odom = declare_parameter<bool>("use_se3_odom", false);
    const double wheel_timeout_s = declare_parameter<double>("wheel_timeout_s", 0.5);
    const std::string anchor_mode_str = declare_parameter<std::string>("anchor_mode", "AUTO");
    const std::string clock_domain_str = declare_parameter<std::string>("clock_domain", "UNIX_EPOCH");
    const int64_t max_skew_wait_ms = declare_parameter<int64_t>("max_skew_wait_ms", 15);
    const int64_t emit_timer_ms = std::max<int64_t>(1, declare_parameter<int64_t>("emit_timer_ms", 10));

    const int64_t default_mask = static_cast<int64_t>(
      e2e::ModalityMask::ALL_CAMS_6 | e2e::ModalityMask::LIDAR_MAIN |
      e2e::ModalityMask::RADAR_FRONT | e2e::ModalityMask::IMU_DATA |
      e2e::ModalityMask::EGO_ODOM);
    const uint32_t initial_enabled_mask = static_cast<uint32_t>(
      declare_parameter<int64_t>("initial_enabled_mask", default_mask));

    publish_odom_ = declare_parameter<bool>("publish_odom", true);
    publish_accel_ = declare_parameter<bool>("publish_accel", true);
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    publish_status_ = declare_parameter<bool>("publish_status", true);
    const double status_hz = std::max(0.5, declare_parameter<double>("status_hz", 5.0));

    const std::string imu_topic =
      declare_parameter<std::string>("imu_topic", "/sensing/imu/imu_data");
    const std::string velocity_report_topic =
      declare_parameter<std::string>("velocity_report_topic", "/vehicle/status/velocity_status");
    const std::string twist_topic = declare_parameter<std::string>(
      "twist_topic", "/sensing/vehicle_velocity_converter/twist_with_covariance");
    const std::string lidar_topic =
      declare_parameter<std::string>("lidar_topic", "/sensing/lidar/top/pointcloud_before_sync");
    const std::string radar_topic =
      declare_parameter<std::string>("radar_topic", "/sensing/radar/front_center/tracks");
    const std::string gnss_goal_topic =
      declare_parameter<std::string>("gnss_goal_topic", "/e2e/gnss_goal_odom");

    const std::vector<std::string> default_cam_topics{
      "/sensing/camera/CAM_FRONT/image_raw",
      "/sensing/camera/CAM_BACK/image_raw",
      "/sensing/camera/CAM_FRONT_LEFT/image_raw",
      "/sensing/camera/CAM_BACK_LEFT/image_raw",
      "/sensing/camera/CAM_FRONT_RIGHT/image_raw",
      "/sensing/camera/CAM_BACK_RIGHT/image_raw",
    };
    const std::vector<std::string> default_cam_info_topics{
      "/sensing/camera/CAM_FRONT/camera_info",
      "/sensing/camera/CAM_BACK/camera_info",
      "/sensing/camera/CAM_FRONT_LEFT/camera_info",
      "/sensing/camera/CAM_BACK_LEFT/camera_info",
      "/sensing/camera/CAM_FRONT_RIGHT/camera_info",
      "/sensing/camera/CAM_BACK_RIGHT/camera_info",
    };
    const auto cam_topics =
      declare_parameter<std::vector<std::string>>("camera_topics", default_cam_topics);
    const auto cam_info_topics =
      declare_parameter<std::vector<std::string>>("camera_info_topics", default_cam_info_topics);
    const bool camera_compressed = declare_parameter<bool>("camera_compressed", false);

    const std::string odom_topic =
      declare_parameter<std::string>("odom_topic", "/localization/kinematic_state");
    const std::string accel_topic =
      declare_parameter<std::string>("accel_topic", "/localization/acceleration");
    const std::string status_topic =
      declare_parameter<std::string>("status_topic", "/e2e/sensor_hub/status");
    const std::string stream_mask_topic =
      declare_parameter<std::string>("stream_mask_topic", "/e2e/sensor_hub/stream_enabled_mask");
    const std::string nav_command_topic =
      declare_parameter<std::string>("nav_command_topic", "/e2e/nav_command");

    clock_domain_ = parse_clock_domain(clock_domain_str);

    // Open shared-memory observation ring.
    ShmRingOptions shm_opts;
    shm_opts.shm_name = shm_name;
    shm_opts.create = true;
    shm_opts.unlink_on_close = false;
    std::string err;
    if (!shm_ring_.open(shm_opts, &err)) {
      RCLCPP_WARN(get_logger(), "ShmObservationRing disabled: %s", err.c_str());
    }

    // Core integrator + soft-sync hub.
    OdomIntegratorConfig odom_cfg;
    odom_cfg.use_se3 = use_se3_odom;
    odom_cfg.wheel_timeout_s = wheel_timeout_s;
    odom_ = std::make_unique<LocalOdomIntegrator>(odom_cfg);

    SensorHubConfig hub_cfg;
    hub_cfg.anchor_mode = parse_anchor_mode(anchor_mode_str);
    hub_cfg.initial_enabled_mask = initial_enabled_mask;
    hub_cfg.max_skew_wait_ns =
      static_cast<uint64_t>(std::max<int64_t>(0, max_skew_wait_ms)) * 1000000ULL;
    hub_ = std::make_unique<SensorHubCore>(
      hub_cfg, odom_.get(), shm_ring_.is_open() ? &shm_ring_ : nullptr);

    // TF2 listener + dynamic odom->base_link broadcaster.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    // Publishers.
    if (publish_odom_) {
      pub_odom_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic, rclcpp::QoS(1).reliable());
    }
    if (publish_accel_) {
      pub_accel_ = create_publisher<geometry_msgs::msg::AccelWithCovarianceStamped>(
        accel_topic, rclcpp::QoS(1).reliable());
    }
    if (publish_status_) {
      pub_status_ = create_publisher<std_msgs::msg::String>(status_topic, rclcpp::QoS(10));
    }

    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto tl_qos = rclcpp::QoS(1).reliable().transient_local();

    // IMU subscription (also drives local wheel-IMU odom publishing).
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, sensor_qos,
      [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg) { on_imu(msg); });

    // Wheel velocity subscriptions.
#ifdef E2E_WITH_AUTOWARE_VEHICLE_MSGS
    if (!velocity_report_topic.empty()) {
      sub_vel_report_ = create_subscription<autoware_vehicle_msgs::msg::VelocityReport>(
        velocity_report_topic, rclcpp::QoS(10).reliable(),
        [this](const autoware_vehicle_msgs::msg::VelocityReport::ConstSharedPtr msg) {
          const uint64_t arrival = steady_monotonic_ns();
          const uint64_t mono_ns = hub_->normalize_timestamp_ns(
            17u, ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);
          odom_->update_wheel_velocity(mono_ns, msg->longitudinal_velocity, msg->lateral_velocity);
        });
    }
#else
    (void)velocity_report_topic;
#endif

    if (!twist_topic.empty()) {
      sub_twist_ = create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
        twist_topic, rclcpp::QoS(10).reliable(),
        [this](const geometry_msgs::msg::TwistWithCovarianceStamped::ConstSharedPtr msg) {
          const uint64_t arrival = steady_monotonic_ns();
          const uint64_t mono_ns = hub_->normalize_timestamp_ns(
            17u, ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);
          odom_->update_wheel_velocity(
            mono_ns, msg->twist.twist.linear.x, msg->twist.twist.linear.y);
        });
    }

    // Camera subscriptions (up to 8).
    const std::size_t num_cams = std::min<std::size_t>(cam_topics.size(), 8u);
    for (std::size_t i = 0; i < num_cams; ++i) {
      if (cam_topics[i].empty()) continue;
      if (camera_compressed) {
        auto sub = create_subscription<sensor_msgs::msg::CompressedImage>(
          cam_topics[i], sensor_qos,
          [this, i](const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
            on_camera_compressed(static_cast<uint8_t>(i), msg);
          });
        sub_cams_compressed_.push_back(sub);
      } else {
        auto sub = create_subscription<sensor_msgs::msg::Image>(
          cam_topics[i], sensor_qos,
          [this, i](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
            on_camera_raw(static_cast<uint8_t>(i), msg);
          });
        sub_cams_raw_.push_back(sub);
      }
    }

    // CameraInfo subscriptions (up to 8).
    const std::size_t num_cam_infos = std::min<std::size_t>(cam_info_topics.size(), 8u);
    for (std::size_t i = 0; i < num_cam_infos; ++i) {
      if (cam_info_topics[i].empty()) continue;
      auto sub = create_subscription<sensor_msgs::msg::CameraInfo>(
        cam_info_topics[i], sensor_qos,
        [this, i](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          on_camera_info(i, msg);
        });
      sub_cam_infos_.push_back(sub);
    }

    // LiDAR subscription.
    if (!lidar_topic.empty()) {
      sub_lidar_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        lidar_topic, sensor_qos,
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_lidar(msg); });
    }

    // Radar subscription.
#ifdef E2E_WITH_RADAR_MSGS
    if (!radar_topic.empty()) {
      sub_radar_ = create_subscription<radar_msgs::msg::RadarTracks>(
        radar_topic, sensor_qos,
        [this](const radar_msgs::msg::RadarTracks::ConstSharedPtr msg) { on_radar(msg); });
    }
#else
    (void)radar_topic;
#endif

    // Optional GNSS goal subscription.
    if (!gnss_goal_topic.empty()) {
      sub_gnss_goal_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        gnss_goal_topic, rclcpp::QoS(1),
        [this](const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
          if ((hub_->stream_enabled_mask() & e2e::ModalityMask::GNSS_GOAL) == 0u) return;
          const uint64_t arrival = steady_monotonic_ns();
          const uint64_t mono_ns = hub_->normalize_timestamp_ns(
            18u, ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);
          GnssGoalInput g;
          g.stamp_ns = mono_ns;
          g.x_odom = static_cast<float>(msg->pose.position.x);
          g.y_odom = static_cast<float>(msg->pose.position.y);
          g.z_odom = static_cast<float>(msg->pose.position.z);
          hub_->push_gnss_goal(g, arrival);
        });
    }

    // Dynamic control subscriptions.
    sub_stream_mask_ = create_subscription<std_msgs::msg::UInt32>(
      stream_mask_topic, tl_qos,
      [this](const std_msgs::msg::UInt32::ConstSharedPtr msg) {
        hub_->set_stream_enabled_mask(msg->data);
      });

    sub_nav_cmd_ = create_subscription<std_msgs::msg::UInt8>(
      nav_command_topic, tl_qos,
      [this](const std_msgs::msg::UInt8::ConstSharedPtr msg) {
        const uint8_t v = std::min<uint8_t>(msg->data, static_cast<uint8_t>(e2e::NavCommand::CHANGE_RIGHT));
        hub_->set_nav_command(static_cast<e2e::NavCommand>(v));
      });

    // Timers.
    emit_timer_ = create_wall_timer(
      std::chrono::milliseconds(emit_timer_ms), [this]() {
        e2e::ObservationFrame frame;
        hub_->maybe_emit_timer_frame(steady_monotonic_ns(), frame, nullptr);
      });

    if (publish_status_) {
      const auto period_ms = std::max<int64_t>(50, static_cast<int64_t>(1000.0 / status_hz));
      status_timer_ = create_wall_timer(
        std::chrono::milliseconds(period_ms), [this]() {
          std_msgs::msg::String msg;
          msg.data = hub_->build_status_json(steady_monotonic_ns());
          pub_status_->publish(msg);
        });
    }

    RCLCPP_INFO(
      get_logger(),
      "e2e_sensor_hub_node ready (shm=%s, anchor=%s, clock=%s, cams=%zu, compressed=%s)",
      shm_name.c_str(), anchor_mode_str.c_str(), clock_domain_str.c_str(), num_cams,
      camera_compressed ? "true" : "false");
  }

private:
  CachedTransform lookup_to_base_link(const std::string & frame_id)
  {
    if (frame_id.empty() || frame_id == base_frame_id_) {
      return CachedTransform{};
    }
    {
      std::lock_guard<std::mutex> lock(tf_cache_mutex_);
      const auto it = tf_cache_.find(frame_id);
      if (it != tf_cache_.end()) {
        return it->second;
      }
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(base_frame_id_, frame_id, tf2::TimePointZero);
      CachedTransform out;
      out.tx = tf.transform.translation.x;
      out.ty = tf.transform.translation.y;
      out.tz = tf.transform.translation.z;
      out.qx = tf.transform.rotation.x;
      out.qy = tf.transform.rotation.y;
      out.qz = tf.transform.rotation.z;
      out.qw = tf.transform.rotation.w;
      std::lock_guard<std::mutex> lock(tf_cache_mutex_);
      tf_cache_[frame_id] = out;
      return out;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "TF lookup %s <- %s failed (using identity): %s",
        base_frame_id_.c_str(), frame_id.c_str(), ex.what());
      return CachedTransform{};
    }
  }

  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
  {
    const uint64_t arrival = steady_monotonic_ns();
    const uint64_t mono_ns = hub_->normalize_timestamp_ns(
      16u, ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);

    const CachedTransform tf = lookup_to_base_link(msg->header.frame_id);
    const auto g = SensorHubCore::rotate_vec_quat(
      tf.qx, tf.qy, tf.qz, tf.qw,
      msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    const auto a = SensorHubCore::rotate_vec_quat(
      tf.qx, tf.qy, tf.qz, tf.qw,
      msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);

    e2e::ObservationFrame::ImuSample sample;
    sample.stamp_ns = mono_ns;
    sample.gx = static_cast<float>(g[0]);
    sample.gy = static_cast<float>(g[1]);
    sample.gz = static_cast<float>(g[2]);
    sample.ax = static_cast<float>(a[0]);
    sample.ay = static_cast<float>(a[1]);
    sample.az = static_cast<float>(a[2]);
    hub_->push_imu(sample, arrival);

    if (odom_->update_imu(mono_ns, g[0], g[1], g[2], a[0], a[1], a[2])) {
      const OdomSample latest = odom_->latest_sample();
      const auto q = SensorHubCore::rpy_to_quat(latest.roll, latest.pitch, latest.yaw);
      const auto ros_now = msg->header.stamp;

      if (pub_odom_) {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = ros_now;
        odom_msg.header.frame_id = odom_frame_id_;
        odom_msg.child_frame_id = base_frame_id_;
        odom_msg.pose.pose.position.x = latest.x;
        odom_msg.pose.pose.position.y = latest.y;
        odom_msg.pose.pose.position.z = latest.z;
        odom_msg.pose.pose.orientation.x = q[0];
        odom_msg.pose.pose.orientation.y = q[1];
        odom_msg.pose.pose.orientation.z = q[2];
        odom_msg.pose.pose.orientation.w = q[3];
        odom_msg.twist.twist.linear.x = latest.ego_twist[0];
        odom_msg.twist.twist.linear.y = latest.ego_twist[1];
        odom_msg.twist.twist.linear.z = latest.ego_twist[2];
        odom_msg.twist.twist.angular.x = latest.ego_twist[3];
        odom_msg.twist.twist.angular.y = latest.ego_twist[4];
        odom_msg.twist.twist.angular.z = latest.ego_twist[5];
        pub_odom_->publish(odom_msg);
      }

      if (pub_accel_) {
        geometry_msgs::msg::AccelWithCovarianceStamped accel_msg;
        accel_msg.header.stamp = ros_now;
        accel_msg.header.frame_id = base_frame_id_;
        accel_msg.accel.accel.linear.x = latest.ego_accel[0];
        accel_msg.accel.accel.linear.y = latest.ego_accel[1];
        accel_msg.accel.accel.linear.z = latest.ego_accel[2];
        pub_accel_->publish(accel_msg);
      }

      if (tf_broadcaster_) {
        geometry_msgs::msg::TransformStamped tfs;
        tfs.header.stamp = ros_now;
        tfs.header.frame_id = odom_frame_id_;
        tfs.child_frame_id = base_frame_id_;
        tfs.transform.translation.x = latest.x;
        tfs.transform.translation.y = latest.y;
        tfs.transform.translation.z = latest.z;
        tfs.transform.rotation.x = q[0];
        tfs.transform.rotation.y = q[1];
        tfs.transform.rotation.z = q[2];
        tfs.transform.rotation.w = q[3];
        tf_broadcaster_->sendTransform(tfs);
      }
    }
  }

  void on_camera_raw(uint8_t idx, const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if ((hub_->stream_enabled_mask() & (1u << idx)) == 0u) return;
    const uint64_t arrival = steady_monotonic_ns();
    const uint64_t mono_ns = hub_->normalize_timestamp_ns(
      static_cast<uint32_t>(idx), ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);

    CameraInput cam;
    cam.cam_idx = idx;
    cam.stamp_ns = mono_ns;
    cam.width = static_cast<uint16_t>(std::min<uint32_t>(msg->width, 65535u));
    cam.height = static_cast<uint16_t>(std::min<uint32_t>(msg->height, 65535u));
    cam.enc = 0u;  // RAW
    cam.bytes = msg->data;
    hub_->push_camera(cam, arrival);
  }

  void on_camera_compressed(
    uint8_t idx, const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg)
  {
    if ((hub_->stream_enabled_mask() & (1u << idx)) == 0u) return;
    const uint64_t arrival = steady_monotonic_ns();
    const uint64_t mono_ns = hub_->normalize_timestamp_ns(
      static_cast<uint32_t>(idx), ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);

    CameraInput cam;
    cam.cam_idx = idx;
    cam.stamp_ns = mono_ns;
    cam.enc = 1u;  // JPEG/Compressed
    cam.bytes = msg->data;
    hub_->push_camera(cam, arrival);
  }

  void on_camera_info(std::size_t idx, const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
  {
    if (idx >= cam_calibs_.size()) return;
    bool changed = false;
    {
      std::lock_guard<std::mutex> lock(calib_mutex_);
      auto & c = cam_calibs_[idx];
      if (!c.valid || c.width != msg->width || c.height != msg->height || c.k != msg->k ||
          c.d != msg->d || c.frame_id != msg->header.frame_id) {
        c.valid = true;
        c.width = msg->width;
        c.height = msg->height;
        c.k = msg->k;
        c.d = msg->d;
        c.frame_id = msg->header.frame_id;
        changed = true;
      }
    }
    if (!changed) return;

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6) << "{\"cameras\":[";
    bool first = true;
    {
      std::lock_guard<std::mutex> lock(calib_mutex_);
      for (std::size_t i = 0; i < cam_calibs_.size(); ++i) {
        const auto & c = cam_calibs_[i];
        if (!c.valid) continue;
        if (!first) oss << ",";
        first = false;
        oss << "{\"idx\":" << i << ",\"frame_id\":\"" << c.frame_id
            << "\",\"width\":" << c.width << ",\"height\":" << c.height << ",\"k\":[";
        for (std::size_t j = 0; j < c.k.size(); ++j) {
          if (j > 0) oss << ",";
          oss << c.k[j];
        }
        oss << "],\"d\":[";
        const std::size_t dn = std::min<std::size_t>(c.d.size(), 5u);
        for (std::size_t j = 0; j < dn; ++j) {
          if (j > 0) oss << ",";
          oss << c.d[j];
        }
        oss << "]}";
      }
    }
    oss << "]}";
    const std::string json = oss.str();
    std::vector<uint8_t> bytes(json.begin(), json.end());
    hub_->set_calib_table(++calib_epoch_, std::move(bytes));
  }

  void on_lidar(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
  {
    if ((hub_->stream_enabled_mask() & e2e::ModalityMask::LIDAR_MAIN) == 0u) return;
    const uint64_t arrival = steady_monotonic_ns();
    const uint64_t mono_ns = hub_->normalize_timestamp_ns(
      8u, ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);

    std::vector<PointFieldSpec> fields;
    fields.reserve(msg->fields.size());
    for (const auto & f : msg->fields) {
      fields.push_back({f.name, f.offset, f.datatype});
    }

    LidarInput lid;
    lid.lidar_idx = 0u;
    lid.stamp_ns = mono_ns;
    lid.point_format = PointFormat::XYZIRC_16B;
    lid.raw_points = SensorHubCore::convert_pointcloud2_to_xyzirc(
      msg->data.data(), msg->data.size(), msg->point_step, fields);
    hub_->push_lidar(lid, arrival);
  }

#ifdef E2E_WITH_RADAR_MSGS
  void on_radar(const radar_msgs::msg::RadarTracks::ConstSharedPtr msg)
  {
    if ((hub_->stream_enabled_mask() & e2e::ModalityMask::RADAR_FRONT) == 0u) return;
    const uint64_t arrival = steady_monotonic_ns();
    const uint64_t mono_ns = hub_->normalize_timestamp_ns(
      12u, ros_stamp_to_u64_ns(msg->header.stamp), arrival, clock_domain_);

    const CachedTransform tf = lookup_to_base_link(msg->header.frame_id);

    RadarInput rad;
    rad.radar_idx = 0u;
    rad.stamp_ns = mono_ns;
    const std::size_t n = std::min<std::size_t>(msg->tracks.size(), 512u);
    rad.returns.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      const auto & tr = msg->tracks[i];
      const auto p = SensorHubCore::transform_point_quat(
        tf.tx, tf.ty, tf.tz, tf.qx, tf.qy, tf.qz, tf.qw,
        tr.position.x, tr.position.y, tr.position.z);
      const auto v = SensorHubCore::rotate_vec_quat(
        tf.qx, tf.qy, tf.qz, tf.qw,
        tr.velocity.x, tr.velocity.y, tr.velocity.z);
      const double dist = std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
      const double v_doppler =
        (dist > 1e-3) ? ((p[0] * v[0] + p[1] * v[1] + p[2] * v[2]) / dist) : 0.0;

      e2e::ObservationFrame::RadarPoint pt{};
      pt.x = static_cast<float>(p[0]);
      pt.y = static_cast<float>(p[1]);
      pt.z = static_cast<float>(p[2]);
      pt.v_doppler = static_cast<float>(v_doppler);
      pt.rcs = 0.0f;
      pt.flags = 1u;
      rad.returns.push_back(pt);
    }
    hub_->push_radar(rad, arrival);
  }
#endif

  std::string base_frame_id_;
  std::string odom_frame_id_;
  ClockDomain clock_domain_{ClockDomain::UNIX_EPOCH};
  bool publish_odom_{true};
  bool publish_accel_{true};
  bool publish_tf_{true};
  bool publish_status_{true};

  ShmObservationRing shm_ring_;
  std::unique_ptr<LocalOdomIntegrator> odom_;
  std::unique_ptr<SensorHubCore> hub_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::mutex tf_cache_mutex_;
  std::unordered_map<std::string, CachedTransform> tf_cache_;

  std::mutex calib_mutex_;
  std::array<CameraCalibration, 8> cam_calibs_{};
  uint32_t calib_epoch_{0};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr pub_accel_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
#ifdef E2E_WITH_AUTOWARE_VEHICLE_MSGS
  rclcpp::Subscription<autoware_vehicle_msgs::msg::VelocityReport>::SharedPtr sub_vel_report_;
#endif
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr sub_twist_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> sub_cams_raw_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr> sub_cams_compressed_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> sub_cam_infos_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_;
#ifdef E2E_WITH_RADAR_MSGS
  rclcpp::Subscription<radar_msgs::msg::RadarTracks>::SharedPtr sub_radar_;
#endif
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_gnss_goal_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_stream_mask_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr sub_nav_cmd_;

  rclcpp::TimerBase::SharedPtr emit_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace e2e::sensor_hub

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<e2e::sensor_hub::SensorHubRosNode>(rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}

#endif  // E2E_WITH_ROS2
