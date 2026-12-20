#include "e2e_sensor_hub/local_odom_integrator.hpp"

#include <algorithm>
#include <cmath>

namespace e2e::sensor_hub
{

namespace
{
bool is_finite3(double a, double b, double c) noexcept
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

double wrap_pi(double a) noexcept
{
  return e2e::wrap_angle_d(a);
}

}  // namespace

LocalOdomIntegrator::LocalOdomIntegrator(OdomIntegratorConfig config)
: config_(std::move(config))
{
}

void LocalOdomIntegrator::reset(double x, double y, double z, double yaw, uint64_t stamp_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  initialized_ = (stamp_ns != 0);
  last_imu_stamp_ns_ = stamp_ns;
  last_wheel_stamp_ns_ = stamp_ns;
  x_ = x;
  y_ = y;
  z_ = z;
  roll_ = 0.0;
  pitch_ = 0.0;
  yaw_ = wrap_pi(yaw);
  vx_ = 0.0;
  vy_ = 0.0;
  prev_vx_ = 0.0;
  filt_ax_ = 0.0;
  filt_ay_ = 0.0;
  filt_az_ = 0.0;
  last_gx_ = 0.0;
  last_gy_ = 0.0;
  last_gz_ = 0.0;
  in_standstill_candidate_ = false;
  standstill_start_ns_ = 0;
  standstill_active_ = false;
  pose_ring_.clear();

  if (initialized_) {
    OdomSample s;
    s.stamp_ns = stamp_ns;
    s.x = x_;
    s.y = y_;
    s.z = z_;
    s.yaw = yaw_;
    s.T_odom_baselink = compose_transform(x_, y_, z_, roll_, pitch_, yaw_);
    pose_ring_.push_back(s);
  }
}

void LocalOdomIntegrator::set_initial_gyro_bias(double bx, double by, double bz)
{
  if (!is_finite3(bx, by, bz)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  gyro_bias_[0] = std::clamp(bx, -config_.max_gyro_bias_rad_s, config_.max_gyro_bias_rad_s);
  gyro_bias_[1] = std::clamp(by, -config_.max_gyro_bias_rad_s, config_.max_gyro_bias_rad_s);
  gyro_bias_[2] = std::clamp(bz, -config_.max_gyro_bias_rad_s, config_.max_gyro_bias_rad_s);
}

bool LocalOdomIntegrator::update_wheel_velocity(uint64_t stamp_ns, double vx_mps, double vy_mps)
{
  if (!std::isfinite(vx_mps) || !std::isfinite(vy_mps)) return false;
  std::lock_guard<std::mutex> lock(mutex_);

  if (last_wheel_stamp_ns_ != 0 && stamp_ns > last_wheel_stamp_ns_) {
    const double dt = static_cast<double>(stamp_ns - last_wheel_stamp_ns_) * 1e-9;
    if (dt > 1e-5 && dt <= config_.max_dt_s) {
      const double raw_ax = (vx_mps - prev_vx_) / dt;
      filt_ax_ = (1.0 - config_.accel_lpf_alpha) * filt_ax_ + config_.accel_lpf_alpha * raw_ax;
    }
  }
  prev_vx_ = vx_mps;
  vx_ = vx_mps;
  vy_ = vy_mps;
  last_wheel_stamp_ns_ = stamp_ns;

  // Standstill tracking for NDT-free online gyro bias estimation.
  if (std::abs(vx_) < config_.standstill_vel_mps && std::abs(vy_) < config_.standstill_vel_mps) {
    if (!in_standstill_candidate_) {
      in_standstill_candidate_ = true;
      standstill_start_ns_ = stamp_ns;
    } else {
      const double dur_s =
        (stamp_ns >= standstill_start_ns_) ? static_cast<double>(stamp_ns - standstill_start_ns_) * 1e-9 : 0.0;
      if (dur_s >= config_.standstill_duration_s) {
        standstill_active_ = true;
      }
    }
  } else {
    in_standstill_candidate_ = false;
    standstill_active_ = false;
    standstill_start_ns_ = 0;
  }
  return true;
}

e2e::Mat4f LocalOdomIntegrator::compose_transform(
  double x, double y, double z, double roll, double pitch, double yaw)
{
  const double cr = std::cos(roll), sr = std::sin(roll);
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double cy = std::cos(yaw), sy = std::sin(yaw);

  e2e::Mat4f T;
  T(0, 0) = static_cast<float>(cy * cp);
  T(0, 1) = static_cast<float>(cy * sp * sr - sy * cr);
  T(0, 2) = static_cast<float>(cy * sp * cr + sy * sr);
  T(0, 3) = static_cast<float>(x);

  T(1, 0) = static_cast<float>(sy * cp);
  T(1, 1) = static_cast<float>(sy * sp * sr + cy * cr);
  T(1, 2) = static_cast<float>(sy * sp * cr - cy * sr);
  T(1, 3) = static_cast<float>(y);

  T(2, 0) = static_cast<float>(-sp);
  T(2, 1) = static_cast<float>(cp * sr);
  T(2, 2) = static_cast<float>(cp * cr);
  T(2, 3) = static_cast<float>(z);

  T(3, 0) = 0.0f;
  T(3, 1) = 0.0f;
  T(3, 2) = 0.0f;
  T(3, 3) = 1.0f;
  return T;
}

bool LocalOdomIntegrator::update_imu(
  uint64_t stamp_ns, double gx_rad_s, double gy_rad_s, double gz_rad_s,
  double ax_mps2, double ay_mps2, double az_mps2)
{
  if (!is_finite3(gx_rad_s, gy_rad_s, gz_rad_s) || !is_finite3(ax_mps2, ay_mps2, az_mps2)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);

  if (!initialized_) {
    initialized_ = true;
    last_imu_stamp_ns_ = stamp_ns;
    last_gx_ = gx_rad_s - gyro_bias_[0];
    last_gy_ = gy_rad_s - gyro_bias_[1];
    last_gz_ = gz_rad_s - gyro_bias_[2];
    OdomSample s;
    s.stamp_ns = stamp_ns;
    s.x = x_;
    s.y = y_;
    s.z = z_;
    s.yaw = yaw_;
    s.T_odom_baselink = compose_transform(x_, y_, z_, roll_, pitch_, yaw_);
    pose_ring_.push_back(s);
    return true;
  }

  // Handle backward timestamp jump by resetting anchor without corrupting pose.
  if (stamp_ns <= last_imu_stamp_ns_) {
    return false;
  }
  const double dt = static_cast<double>(stamp_ns - last_imu_stamp_ns_) * 1e-9;
  last_imu_stamp_ns_ = stamp_ns;

  // Wheel velocity dropout safeguard: prevent runaway dead-reckoning without falsely
  // entering standstill (so online gyro bias is not corrupted while still moving).
  if (last_wheel_stamp_ns_ != 0 && stamp_ns > last_wheel_stamp_ns_) {
    const double wheel_age_s = static_cast<double>(stamp_ns - last_wheel_stamp_ns_) * 1e-9;
    if (wheel_age_s > config_.wheel_timeout_s) {
      vx_ = 0.0;
      vy_ = 0.0;
      filt_ax_ = 0.0;
      in_standstill_candidate_ = false;
      standstill_active_ = false;
      standstill_start_ns_ = 0;
    }
  }

  // Update standstill online gyro bias tracker (eliminates pose_ndt dependency!).
  if (standstill_active_) {
    const double a = config_.bias_ema_alpha;
    gyro_bias_[0] = std::clamp(
      (1.0 - a) * gyro_bias_[0] + a * gx_rad_s, -config_.max_gyro_bias_rad_s,
      config_.max_gyro_bias_rad_s);
    gyro_bias_[1] = std::clamp(
      (1.0 - a) * gyro_bias_[1] + a * gy_rad_s, -config_.max_gyro_bias_rad_s,
      config_.max_gyro_bias_rad_s);
    gyro_bias_[2] = std::clamp(
      (1.0 - a) * gyro_bias_[2] + a * gz_rad_s, -config_.max_gyro_bias_rad_s,
      config_.max_gyro_bias_rad_s);
    ++bias_update_count_;
  }

  const double gx = gx_rad_s - gyro_bias_[0];
  const double gy = gy_rad_s - gyro_bias_[1];
  const double gz = gz_rad_s - gyro_bias_[2];

  if (dt <= config_.max_dt_s) {
    // Hold pose rigid while wheel velocity is in standstill deadband (prevents red-light yaw drift
    // during the 2.0 s bias-confirmation window); gyro_bias_ itself only updates after 2.0 s.
    if (!in_standstill_candidate_) {
      if (config_.use_se3) {
        const double r_mid = roll_ + 0.5 * (last_gx_ + gx) * dt;
        const double p_mid = pitch_ + 0.5 * (last_gy_ + gy) * dt;
        const double y_mid = wrap_pi(yaw_ + 0.5 * (last_gz_ + gz) * dt);
        roll_ = std::clamp(r_mid + 0.5 * (gx - last_gx_) * dt, -config_.max_roll_pitch_rad, config_.max_roll_pitch_rad);
        pitch_ = std::clamp(p_mid + 0.5 * (gy - last_gy_) * dt, -config_.max_roll_pitch_rad, config_.max_roll_pitch_rad);
        yaw_ = wrap_pi(yaw_ + 0.5 * (last_gz_ + gz) * dt);

        const e2e::Mat4f T_mid = compose_transform(0.0, 0.0, 0.0, roll_, pitch_, y_mid);
        const auto d_odom = e2e::Mat4f::transform_point(
          T_mid, static_cast<float>(vx_ * dt), static_cast<float>(vy_ * dt), 0.0f);
        x_ += static_cast<double>(d_odom[0]);
        y_ += static_cast<double>(d_odom[1]);
        z_ += static_cast<double>(d_odom[2]);
      } else {
        const double dyaw = 0.5 * (last_gz_ + gz) * dt;
        const double yaw_mid = wrap_pi(yaw_ + 0.5 * dyaw);
        const double c = std::cos(yaw_mid);
        const double s = std::sin(yaw_mid);
        x_ += (vx_ * c - vy_ * s) * dt;
        y_ += (vx_ * s + vy_ * c) * dt;
        yaw_ = wrap_pi(yaw_ + dyaw);
        roll_ = 0.0;
        pitch_ = 0.0;
      }
    }
  }

  last_gx_ = gx;
  last_gy_ = gy;
  last_gz_ = gz;
  filt_ay_ = (1.0 - config_.accel_lpf_alpha) * filt_ay_ + config_.accel_lpf_alpha * ay_mps2;
  filt_az_ = (1.0 - config_.accel_lpf_alpha) * filt_az_ + config_.accel_lpf_alpha * az_mps2;

  OdomSample sample;
  sample.stamp_ns = stamp_ns;
  sample.x = x_;
  sample.y = y_;
  sample.z = z_;
  sample.roll = roll_;
  sample.pitch = pitch_;
  sample.yaw = yaw_;
  sample.ego_twist[0] = static_cast<float>(vx_);
  sample.ego_twist[1] = static_cast<float>(vy_);
  sample.ego_twist[2] = 0.0f;
  sample.ego_twist[3] = static_cast<float>(standstill_active_ ? 0.0 : gx);
  sample.ego_twist[4] = static_cast<float>(standstill_active_ ? 0.0 : gy);
  sample.ego_twist[5] = static_cast<float>(standstill_active_ ? 0.0 : gz);
  sample.ego_accel[0] = static_cast<float>(standstill_active_ ? 0.0 : filt_ax_);
  sample.ego_accel[1] = static_cast<float>(standstill_active_ ? 0.0 : filt_ay_);
  sample.ego_accel[2] = static_cast<float>(filt_az_);
  sample.T_odom_baselink = compose_transform(x_, y_, z_, roll_, pitch_, yaw_);

  pose_ring_.push_back(sample);
  while (pose_ring_.size() > config_.ring_capacity) {
    pose_ring_.pop_front();
  }
  return true;
}

bool LocalOdomIntegrator::lookup_pose(
  uint64_t stamp_ns, OdomSample & out, uint64_t max_extrapolation_ns) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (pose_ring_.empty()) return false;

  if (stamp_ns <= pose_ring_.front().stamp_ns) {
    if (pose_ring_.front().stamp_ns - stamp_ns > max_extrapolation_ns) return false;
    out = pose_ring_.front();
    return true;
  }
  if (stamp_ns >= pose_ring_.back().stamp_ns) {
    if (stamp_ns - pose_ring_.back().stamp_ns > max_extrapolation_ns) return false;
    out = pose_ring_.back();
    return true;
  }

  auto it = std::lower_bound(
    pose_ring_.begin(), pose_ring_.end(), stamp_ns,
    [](const OdomSample & s, uint64_t t) { return s.stamp_ns < t; });
  if (it == pose_ring_.begin() || it == pose_ring_.end()) {
    out = pose_ring_.back();
    return true;
  }
  if (it->stamp_ns == stamp_ns) {
    out = *it;
    return true;
  }

  const auto & a = *(it - 1);
  const auto & b = *it;
  const double span = static_cast<double>(b.stamp_ns - a.stamp_ns);
  const double alpha = (span > 0.0) ? static_cast<double>(stamp_ns - a.stamp_ns) / span : 0.0;
  const float af = static_cast<float>(alpha);

  out.stamp_ns = stamp_ns;
  out.x = a.x + (b.x - a.x) * alpha;
  out.y = a.y + (b.y - a.y) * alpha;
  out.z = a.z + (b.z - a.z) * alpha;
  out.roll = wrap_pi(a.roll + wrap_pi(b.roll - a.roll) * alpha);
  out.pitch = wrap_pi(a.pitch + wrap_pi(b.pitch - a.pitch) * alpha);
  out.yaw = wrap_pi(a.yaw + wrap_pi(b.yaw - a.yaw) * alpha);
  for (int i = 0; i < 6; ++i) {
    out.ego_twist[i] = a.ego_twist[i] + (b.ego_twist[i] - a.ego_twist[i]) * af;
  }
  for (int i = 0; i < 3; ++i) {
    out.ego_accel[i] = a.ego_accel[i] + (b.ego_accel[i] - a.ego_accel[i]) * af;
  }
  if (config_.use_se3) {
    out.T_odom_baselink = compose_transform(out.x, out.y, out.z, out.roll, out.pitch, out.yaw);
  } else {
    out.T_odom_baselink = e2e::Mat4f::interpolate_se2(a.T_odom_baselink, b.T_odom_baselink, af);
  }
  return true;
}

bool LocalOdomIntegrator::has_sample() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !pose_ring_.empty();
}

OdomSample LocalOdomIntegrator::latest_sample() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pose_ring_.empty() ? OdomSample{} : pose_ring_.back();
}

std::array<double, 3> LocalOdomIntegrator::gyro_bias() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return gyro_bias_;
}

bool LocalOdomIntegrator::is_standstill() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return standstill_active_;
}

uint64_t LocalOdomIntegrator::bias_update_count() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return bias_update_count_;
}

std::size_t LocalOdomIntegrator::ring_size() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pose_ring_.size();
}

}  // namespace e2e::sensor_hub
