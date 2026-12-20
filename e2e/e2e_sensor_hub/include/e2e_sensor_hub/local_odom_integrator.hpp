#ifndef E2E_SENSOR_HUB__LOCAL_ODOM_INTEGRATOR_HPP_
#define E2E_SENSOR_HUB__LOCAL_ODOM_INTEGRATOR_HPP_

#include <e2e_proto/e2e_proto.hpp>

#include <array>
#include <cstdint>
#include <deque>
#include <mutex>

namespace e2e::sensor_hub
{

struct OdomIntegratorConfig
{
  bool use_se3{false};                       // false: bounded SE(2) (no roll/pitch drift); true: SE(3) gyro attitude
  double standstill_vel_mps{0.01};           // |vx| threshold for standstill gyro bias update
  double standstill_duration_s{2.0};         // continuous duration required before updating bias
  double bias_ema_alpha{0.05};               // EMA weight during standstill window
  double max_gyro_bias_rad_s{0.10};          // clamp against corrupted IMU spikes
  double max_dt_s{0.2};                      // clamp/skip step if gap exceeds max_dt_s
  double max_roll_pitch_rad{0.35};           // bounded roll/pitch clamp in SE(3) mode (~20 deg)
  double accel_lpf_alpha{0.25};              // longitudinal accel low-pass filter weight
  double wheel_timeout_s{0.5};               // zero velocity if wheel reports stop arriving
  std::size_t ring_capacity{1024};           // 1024 @ 200 Hz = 5.12 s pose history
};

struct OdomSample
{
  uint64_t stamp_ns{0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
  float ego_twist[6]{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};  // vx,vy,vz,wx,wy,wz in base_link
  float ego_accel[3]{0.0f, 0.0f, 0.0f};                    // ax,ay,az in base_link
  e2e::Mat4f T_odom_baselink{e2e::Mat4f::identity()};
};

/// Continuous wheel-velocity + IMU gyro dead-reckoning integrator.
/// Eliminates HD-map NDT and gyro_bias_estimator's pose_ndt dependency via
/// automatic standstill (|v| < 0.01 m/s for >= 2.0 s) online gyro bias tracking.
class LocalOdomIntegrator
{
public:
  explicit LocalOdomIntegrator(OdomIntegratorConfig config = {});

  void reset(double x = 0.0, double y = 0.0, double z = 0.0, double yaw = 0.0, uint64_t stamp_ns = 0);

  /// Sets calibrated static gyro bias seed [rad/s] in base_link frame.
  void set_initial_gyro_bias(double bx, double by, double bz);

  /// Updates wheel longitudinal velocity [m/s] (from VelocityReport / TwistWithCovariance).
  bool update_wheel_velocity(uint64_t stamp_ns, double vx_mps, double vy_mps = 0.0);

  /// Updates corrected IMU sample rotated into base_link frame and advances integration.
  /// Returns true if a new odom pose was integrated and pushed to the 200 Hz ring buffer.
  bool update_imu(
    uint64_t stamp_ns, double gx_rad_s, double gy_rad_s, double gz_rad_s,
    double ax_mps2 = 0.0, double ay_mps2 = 0.0, double az_mps2 = 0.0);

  /// Looks up interpolated T_odom_baselink pose at stamp_ns (within ring buffer span).
  /// Returns false if ring is empty or stamp_ns exceeds tolerance outside buffered bounds.
  bool lookup_pose(
    uint64_t stamp_ns, OdomSample & out, uint64_t max_extrapolation_ns = 25000000ULL) const;

  bool has_sample() const;
  OdomSample latest_sample() const;
  std::array<double, 3> gyro_bias() const;
  bool is_standstill() const;
  uint64_t bias_update_count() const;
  std::size_t ring_size() const;

private:
  static e2e::Mat4f compose_transform(
    double x, double y, double z, double roll, double pitch, double yaw);

  OdomIntegratorConfig config_;
  mutable std::mutex mutex_;

  bool initialized_{false};
  uint64_t last_imu_stamp_ns_{0};
  uint64_t last_wheel_stamp_ns_{0};

  double x_{0.0}, y_{0.0}, z_{0.0};
  double roll_{0.0}, pitch_{0.0}, yaw_{0.0};
  double vx_{0.0}, vy_{0.0};
  double prev_vx_{0.0};
  double filt_ax_{0.0}, filt_ay_{0.0}, filt_az_{0.0};
  double last_gx_{0.0}, last_gy_{0.0}, last_gz_{0.0};

  // Online standstill gyro bias estimator (no pose_ndt required).
  std::array<double, 3> gyro_bias_{0.0, 0.0, 0.0};
  bool in_standstill_candidate_{false};
  uint64_t standstill_start_ns_{0};
  bool standstill_active_{false};
  uint64_t bias_update_count_{0};

  std::deque<OdomSample> pose_ring_;
};

}  // namespace e2e::sensor_hub

#endif  // E2E_SENSOR_HUB__LOCAL_ODOM_INTEGRATOR_HPP_
