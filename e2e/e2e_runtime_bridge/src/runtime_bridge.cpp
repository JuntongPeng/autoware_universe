// Copyright 2026 E2E Middleware Project.
// Licensed under the Apache License, Version 2.0.

#include "e2e_runtime_bridge/runtime_bridge.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <utility>

namespace e2e::bridge
{

// ---------------------------------------------------------------------------
// RuntimeBridgeCore
// ---------------------------------------------------------------------------

RuntimeBridgeCore::RuntimeBridgeCore(const BridgeConfig & cfg) : cfg_(cfg) {}

void RuntimeBridgeCore::record_ego_pose(
  uint64_t stamp_ns, const Mat4f & T_odom_baselink, float vx, float vy, float yaw_rate)
{
  std::lock_guard<std::mutex> lock(mutex_);

  if (!poses_.empty()) {
    const auto & back = poses_.back();
    const float dx = T_odom_baselink(0, 3) - back.T_odom_baselink(0, 3);
    const float dy = T_odom_baselink(1, 3) - back.T_odom_baselink(1, 3);
    const float dist = std::hypot(dx, dy);
    if (stamp_ns < back.stamp_ns || dist > cfg_.pose_jump_threshold_m) {
      ++odom_epoch_;
      if (stamp_ns < back.stamp_ns) {
        poses_.clear();
      }
    }
  }

  poses_.push_back(EgoPoseSample{stamp_ns, T_odom_baselink, vx, vy, yaw_rate, odom_epoch_});

  while (poses_.size() > cfg_.max_pose_samples) {
    poses_.pop_front();
  }
  while (
    poses_.size() > 2 && stamp_ns > poses_.front().stamp_ns &&
    (stamp_ns - poses_.front().stamp_ns) > cfg_.pose_history_ns) {
    poses_.pop_front();
  }
}

bool RuntimeBridgeCore::interpolate_pose(uint64_t stamp_ns, EgoPoseSample & out) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (poses_.empty()) {
    return false;
  }
  if (stamp_ns < poses_.front().stamp_ns || stamp_ns > poses_.back().stamp_ns) {
    return false;
  }
  if (poses_.size() == 1 || stamp_ns == poses_.front().stamp_ns) {
    out = poses_.front();
    return true;
  }
  if (stamp_ns == poses_.back().stamp_ns) {
    out = poses_.back();
    return true;
  }

  // Binary search first sample with stamp_ns >= target.
  auto it = std::lower_bound(
    poses_.begin(), poses_.end(), stamp_ns,
    [](const EgoPoseSample & s, uint64_t t) { return s.stamp_ns < t; });
  if (it == poses_.end()) {
    return false;
  }
  if (it->stamp_ns == stamp_ns || it == poses_.begin()) {
    out = *it;
    return true;
  }

  const auto & b = *it;
  const auto & a = *std::prev(it);
  if (a.odom_epoch != b.odom_epoch || b.stamp_ns <= a.stamp_ns) {
    out = b;
    return true;
  }

  const float alpha = static_cast<float>(
    static_cast<double>(stamp_ns - a.stamp_ns) / static_cast<double>(b.stamp_ns - a.stamp_ns));
  out.stamp_ns = stamp_ns;
  out.T_odom_baselink = Mat4f::interpolate_se2(a.T_odom_baselink, b.T_odom_baselink, alpha);
  out.vx = a.vx + (b.vx - a.vx) * alpha;
  out.vy = a.vy + (b.vy - a.vy) * alpha;
  out.yaw_rate = a.yaw_rate + (b.yaw_rate - a.yaw_rate) * alpha;
  out.odom_epoch = b.odom_epoch;
  return true;
}

std::optional<TransformedTrajectory> RuntimeBridgeCore::transform_response(
  const TrajectoryResponsePacket & resp, uint64_t host_now_ns, bool enqueue_shadow)
{
  if (resp.points.empty()) {
    return std::nullopt;
  }

  EgoPoseSample capture_pose;
  if (!interpolate_pose(resp.capture_timestamp_ns, capture_pose)) {
    return std::nullopt;
  }

  const bool has_yaw = (resp.flags & TrajFlags::HAS_YAW) != 0u;
  const bool has_vx = (resp.flags & TrajFlags::HAS_VX) != 0u;
  const bool has_ax = (resp.flags & TrajFlags::HAS_AX) != 0u;

  const float v0 = cfg_.allow_reverse ? capture_pose.vx : std::max(0.0f, capture_pose.vx);

  // Build local base_link(t_capture) list ensuring t=0 exists.
  std::vector<Waypoint2D> local_pts;
  const bool first_is_t0 =
    (resp.points.front().time_from_start_s <= 1e-3f) &&
    (std::hypot(resp.points.front().x, resp.points.front().y) < 0.05f);

  local_pts.reserve(resp.points.size() + (first_is_t0 ? 0u : 1u));
  if (!first_is_t0) {
    Waypoint2D p0;
    p0.x = 0.0f;
    p0.y = 0.0f;
    p0.yaw = 0.0f;
    p0.vx = v0;
    p0.ax = 0.0f;
    p0.time_from_start_s = 0.0f;
    local_pts.push_back(p0);
  }

  for (size_t i = 0; i < resp.points.size(); ++i) {
    Waypoint2D p = resp.points[i];
    if (p.time_from_start_s <= 0.0f && !(first_is_t0 && i == 0)) {
      const size_t idx = first_is_t0 ? i : (i + 1u);
      p.time_from_start_s = static_cast<float>(idx) * cfg_.default_dt_s;
    }
    local_pts.push_back(p);
  }

  // Fix VAD's hardcoded t=0 2.5 m/s velocity bug unconditionally from actual ego_twist[0].
  local_pts.front().vx = v0;

  // Derive omitted yaw with <0.05m standstill heading hold.
  if (!has_yaw) {
    float prev_yaw = 0.0f;
    local_pts.front().yaw = 0.0f;
    for (size_t i = 0; i < local_pts.size(); ++i) {
      if (i + 1 < local_pts.size()) {
        const float dx = local_pts[i + 1].x - local_pts[i].x;
        const float dy = local_pts[i + 1].y - local_pts[i].y;
        const float step = std::hypot(dx, dy);
        if (step >= cfg_.standstill_yaw_step_m) {
          prev_yaw = std::atan2(dy, dx);
        }
      }
      local_pts[i].yaw = prev_yaw;
    }
  }

  // Derive omitted vx via neighbor-smoothed finite difference ds/dt, zeroed below threshold.
  if (!has_vx && local_pts.size() >= 2) {
    std::vector<float> raw_v(local_pts.size(), v0);
    for (size_t i = 1; i < local_pts.size(); ++i) {
      const float dt = local_pts[i].time_from_start_s - local_pts[i - 1].time_from_start_s;
      const float ds =
        std::hypot(local_pts[i].x - local_pts[i - 1].x, local_pts[i].y - local_pts[i - 1].y);
      raw_v[i] = (dt > 1e-4f) ? (ds / dt) : raw_v[i - 1];
    }
    for (size_t i = 1; i < local_pts.size(); ++i) {
      float sum = raw_v[i];
      float cnt = 1.0f;
      if (i > 0) {
        sum += raw_v[i - 1];
        cnt += 1.0f;
      }
      if (i + 1 < local_pts.size()) {
        sum += raw_v[i + 1];
        cnt += 1.0f;
      }
      float v = sum / cnt;
      if (std::fabs(v) < cfg_.standstill_vx_threshold_mps) {
        v = 0.0f;
      }
      local_pts[i].vx = v;
    }
  }

  // Derive omitted ax via finite difference dv/dt.
  if (!has_ax && local_pts.size() >= 2) {
    for (size_t i = 0; i + 1 < local_pts.size(); ++i) {
      const float dt = local_pts[i + 1].time_from_start_s - local_pts[i].time_from_start_s;
      local_pts[i].ax = (dt > 1e-4f) ? ((local_pts[i + 1].vx - local_pts[i].vx) / dt) : 0.0f;
    }
    local_pts.back().ax = (local_pts.size() >= 2) ? local_pts[local_pts.size() - 2].ax : 0.0f;
  }

  // Transform all points into odom frame using T_odom_baselink(t_capture) — keeps all points
  // so downstream MPC projection compensates 80-300 ms latency cleanly.
  TransformedTrajectory out;
  out.trajectory.capture_timestamp_ns = resp.capture_timestamp_ns;
  out.trajectory.frame_id = resp.frame_id;
  std::snprintf(out.trajectory.frame_id_str, sizeof(out.trajectory.frame_id_str), "odom");
  out.trajectory.points.reserve(local_pts.size());
  out.v_ego_capture_mps = v0;

  for (const auto & lp : local_pts) {
    const auto wp = Mat4f::transform_point(capture_pose.T_odom_baselink, lp.x, lp.y, 0.0f);
    Waypoint2D op;
    op.x = wp[0];
    op.y = wp[1];
    op.yaw = Mat4f::transform_yaw(capture_pose.T_odom_baselink, lp.yaw);
    op.vx = lp.vx;
    op.ax = lp.ax;
    op.time_from_start_s = lp.time_from_start_s;
    out.trajectory.points.push_back(op);
  }

  const float e2e_age_ms =
    (host_now_ns >= resp.capture_timestamp_ns)
      ? static_cast<float>(static_cast<double>(host_now_ns - resp.capture_timestamp_ns) * 1e-6)
      : 0.0f;
  out.metrics = BridgeMetrics{
    resp.frame_id,      resp.capture_timestamp_ns, resp.session_id_hash,
    resp.infer_ms,      resp.backbone_age_ms,      e2e_age_ms,
    local_pts.size()};

  if (enqueue_shadow) {
    std::lock_guard<std::mutex> lock(mutex_);
    PendingPrediction pred;
    pred.capture_timestamp_ns = resp.capture_timestamp_ns;
    pred.frame_id = resp.frame_id;
    pred.odom_epoch = capture_pose.odom_epoch;
    pred.points_odom = out.trajectory.points;
    pending_.push_back(std::move(pred));
    while (pending_.size() > cfg_.max_pending_predictions) {
      pending_.pop_front();
    }
  }

  return out;
}

bool RuntimeBridgeCore::interpolate_traj_point(
  const std::vector<Waypoint2D> & pts, float tau_s, float & x, float & y, float & yaw)
{
  if (pts.empty()) {
    return false;
  }
  if (tau_s < pts.front().time_from_start_s - 1e-4f ||
      tau_s > pts.back().time_from_start_s + 1e-4f) {
    return false;
  }
  if (pts.size() == 1 || tau_s <= pts.front().time_from_start_s) {
    x = pts.front().x;
    y = pts.front().y;
    yaw = pts.front().yaw;
    return true;
  }
  for (size_t i = 1; i < pts.size(); ++i) {
    if (tau_s <= pts[i].time_from_start_s + 1e-4f) {
      const auto & a = pts[i - 1];
      const auto & b = pts[i];
      const float dt = b.time_from_start_s - a.time_from_start_s;
      const float alpha = (dt > 1e-5f) ? std::clamp((tau_s - a.time_from_start_s) / dt, 0.0f, 1.0f)
                                       : 1.0f;
      x = a.x + (b.x - a.x) * alpha;
      y = a.y + (b.y - a.y) * alpha;
      yaw = wrap_angle(a.yaw + wrap_angle(b.yaw - a.yaw) * alpha);
      return true;
    }
  }
  return false;
}

std::vector<ShadowEvalResult> RuntimeBridgeCore::evaluate_shadow(uint64_t host_now_ns)
{
  std::vector<ShadowEvalResult> results;
  constexpr uint64_t kHorizonsNs[3] = {
    1'000'000'000ULL, 2'000'000'000ULL, 3'000'000'000ULL};
  constexpr float kHorizonsS[3] = {1.0f, 2.0f, 3.0f};

  // Helper calling interpolate_pose without re-locking mutex_.
  auto lookup_locked = [this](uint64_t t_ns, EgoPoseSample & out) -> bool {
    if (poses_.empty() || t_ns < poses_.front().stamp_ns || t_ns > poses_.back().stamp_ns) {
      return false;
    }
    auto it = std::lower_bound(
      poses_.begin(), poses_.end(), t_ns,
      [](const EgoPoseSample & s, uint64_t t) { return s.stamp_ns < t; });
    if (it == poses_.end()) return false;
    if (it->stamp_ns == t_ns || it == poses_.begin()) {
      out = *it;
      return true;
    }
    const auto & b = *it;
    const auto & a = *std::prev(it);
    if (a.odom_epoch != b.odom_epoch || b.stamp_ns <= a.stamp_ns) {
      out = b;
      return true;
    }
    const float alpha = static_cast<float>(
      static_cast<double>(t_ns - a.stamp_ns) / static_cast<double>(b.stamp_ns - a.stamp_ns));
    out.stamp_ns = t_ns;
    out.T_odom_baselink = Mat4f::interpolate_se2(a.T_odom_baselink, b.T_odom_baselink, alpha);
    out.vx = a.vx + (b.vx - a.vx) * alpha;
    out.vy = a.vy + (b.vy - a.vy) * alpha;
    out.yaw_rate = a.yaw_rate + (b.yaw_rate - a.yaw_rate) * alpha;
    out.odom_epoch = b.odom_epoch;
    return true;
  };

  std::lock_guard<std::mutex> lock(mutex_);
  auto pit = pending_.begin();
  while (pit != pending_.end()) {
    auto & pred = *pit;
    if (pred.odom_epoch != odom_epoch_ ||
        (host_now_ns > pred.capture_timestamp_ns &&
         (host_now_ns - pred.capture_timestamp_ns) > 6'000'000'000ULL)) {
      pit = pending_.erase(pit);
      continue;
    }

    for (size_t hi = 0; hi < 3; ++hi) {
      if (pred.eval_done[hi]) {
        continue;
      }
      const uint64_t target_ns = pred.capture_timestamp_ns + kHorizonsNs[hi];
      if (host_now_ns < target_ns) {
        continue;
      }

      const float h_s = kHorizonsS[hi];
      if (pred.points_odom.empty() || pred.points_odom.back().time_from_start_s + 1e-4f < h_s) {
        pred.eval_done[hi] = true;
        continue;
      }

      const int steps = std::max(1, static_cast<int>(std::lround(h_s / cfg_.eval_grid_dt_s)));
      double sum_err = 0.0;
      int valid_steps = 0;
      bool all_samples_ok = true;
      bool standstill = true;

      float fde_m = 0.0f;
      float lon_err_m = 0.0f;
      float lat_err_m = 0.0f;
      float heading_err_deg = 0.0f;

      for (int s = 1; s <= steps; ++s) {
        const float tau = std::min(h_s, static_cast<float>(s) * cfg_.eval_grid_dt_s);
        const uint64_t t_sample_ns =
          pred.capture_timestamp_ns + static_cast<uint64_t>(std::llround(tau * 1e9));

        float px = 0.0f, py = 0.0f, pyaw = 0.0f;
        EgoPoseSample gt;
        if (!interpolate_traj_point(pred.points_odom, tau, px, py, pyaw) ||
            !lookup_locked(t_sample_ns, gt) || gt.odom_epoch != pred.odom_epoch) {
          all_samples_ok = false;
          break;
        }
        if (std::fabs(gt.vx) >= cfg_.shadow_standstill_mps) {
          standstill = false;
        }
        const float gx = gt.T_odom_baselink(0, 3);
        const float gy = gt.T_odom_baselink(1, 3);
        const float dx = px - gx;
        const float dy = py - gy;
        const float err = std::hypot(dx, dy);
        sum_err += static_cast<double>(err);
        ++valid_steps;

        if (s == steps) {
          const float gyaw = Mat4f::extract_yaw(gt.T_odom_baselink);
          const float c = std::cos(gyaw);
          const float sn = std::sin(gyaw);
          lon_err_m = c * dx + sn * dy;
          lat_err_m = -sn * dx + c * dy;
          fde_m = err;
          heading_err_deg = std::fabs(wrap_angle(pyaw - gyaw)) * (180.0f / kPiF);
        }
      }

      if (!all_samples_ok || valid_steps == 0) {
        continue;
      }

      pred.eval_done[hi] = true;
      ShadowEvalResult res;
      res.capture_timestamp_ns = pred.capture_timestamp_ns;
      res.frame_id = pred.frame_id;
      res.horizon_s = static_cast<uint8_t>(hi + 1u);
      res.is_standstill = standstill;
      res.err.valid = true;
      res.err.ade_m = static_cast<float>(sum_err / static_cast<double>(valid_steps));
      res.err.fde_m = fde_m;
      res.err.lon_err_m = lon_err_m;
      res.err.lat_err_m = lat_err_m;
      res.err.heading_err_deg = heading_err_deg;

      if (!standstill) {
        stats_window_.push_back(TimedStat{host_now_ns, res.horizon_s, res.err.fde_m, res.err.ade_m});

        bool breach = false;
        if (res.horizon_s == 2 && res.err.fde_m > cfg_.fde2_trigger_m) {
          breach = true;
          res.trigger_reason = "FDE@2s>" + std::to_string(cfg_.fde2_trigger_m) + "m";
        } else if (res.horizon_s == 3 && res.err.ade_m > cfg_.ade3_trigger_m) {
          breach = true;
          res.trigger_reason = "ADE@3s>" + std::to_string(cfg_.ade3_trigger_m) + "m";
        } else if (res.horizon_s == 1 && std::fabs(res.err.lat_err_m) > cfg_.lat_err_1s_trigger_m) {
          breach = true;
          res.trigger_reason = "|lat_err@1s|>" + std::to_string(cfg_.lat_err_1s_trigger_m) + "m";
        }

        if (
          breach &&
          (last_trigger_ns_ == 0 || (host_now_ns - last_trigger_ns_) >= cfg_.trigger_cooldown_ns)) {
          res.divergence_triggered = true;
          last_trigger_ns_ = host_now_ns;
        }
      }

      results.push_back(std::move(res));
    }

    if (pred.eval_done[0] && pred.eval_done[1] && pred.eval_done[2]) {
      pit = pending_.erase(pit);
    } else {
      ++pit;
    }
  }

  while (
    !stats_window_.empty() && host_now_ns > stats_window_.front().eval_timestamp_ns &&
    (host_now_ns - stats_window_.front().eval_timestamp_ns) > cfg_.rolling_window_ns) {
    stats_window_.pop_front();
  }

  return results;
}

float RuntimeBridgeCore::percentile(std::vector<float> & vals, float p)
{
  if (vals.empty()) {
    return 0.0f;
  }
  std::sort(vals.begin(), vals.end());
  const float pos = std::clamp(p, 0.0f, 1.0f) * static_cast<float>(vals.size() - 1u);
  const size_t lo = static_cast<size_t>(std::floor(pos));
  const size_t hi = std::min(vals.size() - 1u, lo + 1u);
  const float frac = pos - static_cast<float>(lo);
  return vals[lo] + (vals[hi] - vals[lo]) * frac;
}

ShadowRollingStats RuntimeBridgeCore::get_rolling_stats(uint64_t host_now_ns) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<float> fde1, fde2, fde3, ade3;
  for (const auto & s : stats_window_) {
    if (
      host_now_ns > s.eval_timestamp_ns &&
      (host_now_ns - s.eval_timestamp_ns) > cfg_.rolling_window_ns) {
      continue;
    }
    if (s.horizon_s == 1) fde1.push_back(s.fde_m);
    if (s.horizon_s == 2) fde2.push_back(s.fde_m);
    if (s.horizon_s == 3) {
      fde3.push_back(s.fde_m);
      ade3.push_back(s.ade_m);
    }
  }
  ShadowRollingStats out;
  out.sample_count = std::max({fde1.size(), fde2.size(), fde3.size()});
  out.fde_1s_median_m = percentile(fde1, 0.5f);
  out.fde_1s_p90_m = percentile(fde1, 0.9f);
  out.fde_2s_median_m = percentile(fde2, 0.5f);
  out.fde_2s_p90_m = percentile(fde2, 0.9f);
  out.fde_3s_median_m = percentile(fde3, 0.5f);
  out.fde_3s_p90_m = percentile(fde3, 0.9f);
  out.ade_3s_median_m = percentile(ade3, 0.5f);
  out.ade_3s_p90_m = percentile(ade3, 0.9f);
  return out;
}

size_t RuntimeBridgeCore::pending_prediction_count() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_.size();
}

size_t RuntimeBridgeCore::pose_sample_count() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return poses_.size();
}

uint64_t RuntimeBridgeCore::odom_epoch() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return odom_epoch_;
}

// ---------------------------------------------------------------------------
// LanInferenceClient (POSIX TCP_NODELAY + 100ms Lease Heartbeat)
// ---------------------------------------------------------------------------

LanInferenceClient::LanInferenceClient(LanClientConfig cfg) : cfg_(std::move(cfg)) {}

LanInferenceClient::~LanInferenceClient()
{
  disconnect();
}

bool LanInferenceClient::connect()
{
  disconnect();

  struct addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  struct addrinfo * res = nullptr;
  const std::string port_str = std::to_string(cfg_.data_port);
  if (::getaddrinfo(cfg_.host.c_str(), port_str.c_str(), &hints, &res) != 0) {
    return false;
  }

  int sock = -1;
  for (auto * p = res; p != nullptr; p = p->ai_next) {
    sock = ::socket(p->ai_family, p->ai_socktype, p->ai_protocol);
    if (sock < 0) continue;

    // Non-blocking connect with timeout.
    const int flags = ::fcntl(sock, F_GETFL, 0);
    ::fcntl(sock, F_SETFL, flags | O_NONBLOCK);
    const int rc = ::connect(sock, p->ai_addr, p->ai_addrlen);
    bool ok = (rc == 0);
    if (!ok && errno == EINPROGRESS) {
      struct pollfd pfd{};
      pfd.fd = sock;
      pfd.events = POLLOUT;
      if (::poll(&pfd, 1, cfg_.connect_timeout_ms) > 0) {
        int err = 0;
        socklen_t elen = sizeof(err);
        if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &err, &elen) == 0 && err == 0) {
          ok = true;
        }
      }
    }
    if (ok) {
      ::fcntl(sock, F_SETFL, flags);
      int nodelay = 1;
      ::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
      struct timeval tv{};
      tv.tv_sec = 0;
      tv.tv_usec = 100'000;  // 100 ms recv timeout for responsive shutdown
      ::setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
      break;
    }
    ::close(sock);
    sock = -1;
  }
  ::freeaddrinfo(res);

  if (sock < 0) {
    return false;
  }

  fd_ = sock;
  connect_ns_ = steady_now_ns();
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    stats_ = LanClientStats{};
    stats_.connected = true;
    stats_.last_lease_ack_ns = connect_ns_;
  }
  connected_.store(true);
  running_.store(true);
  rx_thread_ = std::thread(&LanInferenceClient::rx_loop, this);
  lease_thread_ = std::thread(&LanInferenceClient::lease_loop, this);
  return true;
}

void LanInferenceClient::disconnect()
{
  running_.store(false);
  connected_.store(false);
  if (fd_ >= 0) {
    ::shutdown(fd_, SHUT_RDWR);
  }
  if (lease_thread_.joinable()) {
    lease_thread_.join();
  }
  if (rx_thread_.joinable()) {
    rx_thread_.join();
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  std::lock_guard<std::mutex> lock(stats_mutex_);
  stats_.connected = false;
}

bool LanInferenceClient::send_all(const uint8_t * data, size_t len)
{
  if (fd_ < 0) return false;
  size_t sent = 0;
  while (sent < len) {
    const ssize_t n = ::send(fd_, data + sent, len - sent, MSG_NOSIGNAL);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) continue;
      return false;
    }
    sent += static_cast<size_t>(n);
  }
  return true;
}

bool LanInferenceClient::recv_exact(uint8_t * data, size_t len)
{
  size_t got = 0;
  while (got < len && running_.load()) {
    const ssize_t n = ::recv(fd_, data + got, len - got, 0);
    if (n > 0) {
      got += static_cast<size_t>(n);
    } else if (n == 0) {
      return false;  // peer closed
    } else {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
        continue;
      }
      return false;
    }
  }
  return got == len;
}

bool LanInferenceClient::send_frame(const LanFramePacket & pkt)
{
  auto bytes = pkt.encode();
  std::lock_guard<std::mutex> lock(send_mutex_);
  if (!send_all(bytes.data(), bytes.size())) {
    connected_.store(false);
    return false;
  }
  std::lock_guard<std::mutex> sl(stats_mutex_);
  ++stats_.frames_sent;
  return true;
}

bool LanInferenceClient::send_lease_ping(uint32_t seq, uint64_t host_monotonic_ns)
{
  LeasePacket ping;
  ping.is_ack = 0;
  ping.seq = seq;
  ping.host_monotonic_ns = host_monotonic_ns;
  ping.lease_ttl_ms = cfg_.lease_ttl_ms;
  ping.session_id_hash = cfg_.session_id_hash;
  auto bytes = ping.encode();
  std::lock_guard<std::mutex> lock(send_mutex_);
  if (!send_all(bytes.data(), bytes.size())) {
    connected_.store(false);
    return false;
  }
  std::lock_guard<std::mutex> sl(stats_mutex_);
  ++stats_.lease_pings_sent;
  last_ping_sent_ns_ = host_monotonic_ns;
  last_ping_seq_ = seq;
  return true;
}

void LanInferenceClient::set_trajectory_callback(TrajectoryCallback cb)
{
  std::lock_guard<std::mutex> lock(cb_mutex_);
  traj_cb_ = std::move(cb);
}

bool LanInferenceClient::agent_lease_lost(uint64_t now_ns) const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  if (!stats_.connected && stats_.lease_pings_sent == 0) {
    return false;
  }
  const uint64_t ttl_ns = static_cast<uint64_t>(cfg_.lease_ttl_ms) * 1'000'000ULL;
  if (now_ns <= stats_.last_lease_ack_ns) {
    return false;
  }
  return (now_ns - stats_.last_lease_ack_ns) > ttl_ns;
}

LanClientStats LanInferenceClient::stats() const
{
  std::lock_guard<std::mutex> lock(stats_mutex_);
  return stats_;
}

void LanInferenceClient::rx_loop()
{
  uint8_t magic_buf[4];
  while (running_.load()) {
    if (!recv_exact(magic_buf, 4)) {
      break;
    }
    const uint32_t magic = wire::read_u32(magic_buf);
    if (magic == kMagicLease) {
      std::vector<uint8_t> buf(kLeasePacketBytes);
      std::memcpy(buf.data(), magic_buf, 4);
      if (!recv_exact(buf.data() + 4, kLeasePacketBytes - 4)) {
        break;
      }
      auto ack = LeasePacket::decode(buf.data(), buf.size());
      if (ack.has_value() && ack->is_ack != 0) {
        const uint64_t now = steady_now_ns();
        std::lock_guard<std::mutex> lock(stats_mutex_);
        stats_.last_lease_ack_ns = now;
        ++stats_.lease_acks_received;
        if (ack->seq == last_ping_seq_ && now >= ack->host_monotonic_ns) {
          stats_.last_lease_rtt_ms =
            static_cast<float>(static_cast<double>(now - ack->host_monotonic_ns) * 1e-6);
        }
      }
    } else if (magic == kMagicTraj) {
      std::vector<uint8_t> hdr(kTrajHeaderBytes);
      std::memcpy(hdr.data(), magic_buf, 4);
      if (!recv_exact(hdr.data() + 4, kTrajHeaderBytes - 4)) {
        break;
      }
      const uint16_t count = wire::read_u16(hdr.data() + 6);
      const size_t rest = static_cast<size_t>(count) * kWaypointWireBytes + kCrcBytes;
      if (kTrajHeaderBytes + rest > kMaxPacketBytes) {
        break;
      }
      std::vector<uint8_t> pkt_buf(kTrajHeaderBytes + rest);
      std::memcpy(pkt_buf.data(), hdr.data(), kTrajHeaderBytes);
      if (!recv_exact(pkt_buf.data() + kTrajHeaderBytes, rest)) {
        break;
      }
      auto resp = TrajectoryResponsePacket::decode(pkt_buf.data(), pkt_buf.size());
      if (resp.has_value()) {
        {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          ++stats_.frames_received;
          stats_.last_infer_ms = resp->infer_ms;
        }
        TrajectoryCallback cb;
        {
          std::lock_guard<std::mutex> lock(cb_mutex_);
          cb = traj_cb_;
        }
        if (cb) {
          cb(*resp);
        }
      }
    } else {
      // Unknown framing magic; close connection so reconnect resets stream cleanly.
      break;
    }
  }
  connected_.store(false);
}

void LanInferenceClient::lease_loop()
{
  const auto period = std::chrono::milliseconds(std::max<uint32_t>(10u, cfg_.lease_period_ms));
  while (running_.load() && connected_.load()) {
    const uint32_t seq = ++lease_seq_;
    if (!send_lease_ping(seq, steady_now_ns())) {
      break;
    }
    // Sleep in small increments so disconnect() joins quickly.
    auto remaining = period;
    while (running_.load() && remaining.count() > 0) {
      const auto step = std::min(remaining, std::chrono::milliseconds(10));
      std::this_thread::sleep_for(step);
      remaining -= step;
    }
  }
}

}  // namespace e2e::bridge
