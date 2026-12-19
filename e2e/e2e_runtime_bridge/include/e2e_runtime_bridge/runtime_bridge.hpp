// Copyright 2026 E2E Middleware Project.
// Licensed under the Apache License, Version 2.0.

#ifndef E2E_RUNTIME_BRIDGE__RUNTIME_BRIDGE_HPP_
#define E2E_RUNTIME_BRIDGE__RUNTIME_BRIDGE_HPP_

#include "e2e_proto/e2e_proto.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace e2e::bridge
{

inline uint64_t steady_now_ns() noexcept
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(now).count());
}

struct EgoPoseSample
{
  uint64_t stamp_ns{0};
  Mat4f T_odom_baselink{};
  float vx{0.0f};
  float vy{0.0f};
  float yaw_rate{0.0f};
  uint64_t odom_epoch{0};
};

struct BridgeConfig
{
  // Pose buffer retention (5 s @ 200 Hz = 1000 samples, allow headroom).
  uint64_t pose_history_ns{12'000'000'000ULL};  // 12 s (covers 5 s lookup + 3 s shadow horizon)
  size_t max_pose_samples{2400};
  float pose_jump_threshold_m{5.0f};

  // Trajectory transformation settings.
  bool allow_reverse{false};
  float standstill_yaw_step_m{0.05f};
  float standstill_vx_threshold_mps{0.1f};
  float default_dt_s{0.5f};

  // Shadow mode evaluation settings.
  size_t max_pending_predictions{120};
  float eval_grid_dt_s{0.1f};
  float shadow_standstill_mps{0.3f};
  float fde2_trigger_m{1.5f};
  float ade3_trigger_m{1.0f};
  float lat_err_1s_trigger_m{0.5f};
  uint64_t trigger_cooldown_ns{5'000'000'000ULL};
  uint64_t rolling_window_ns{10'000'000'000ULL};
};

struct BridgeMetrics
{
  uint64_t frame_id{0};
  uint64_t capture_timestamp_ns{0};
  uint64_t session_id_hash{0};
  float infer_ms{0.0f};
  float backbone_age_ms{0.0f};
  float e2e_age_ms{0.0f};
  size_t num_points{0};
};

struct TransformedTrajectory
{
  TrajectoryMsg trajectory;
  BridgeMetrics metrics;
  float v_ego_capture_mps{0.0f};
};

struct HorizonError
{
  bool valid{false};
  float ade_m{0.0f};
  float fde_m{0.0f};
  float lon_err_m{0.0f};
  float lat_err_m{0.0f};
  float heading_err_deg{0.0f};
};

struct ShadowEvalResult
{
  uint64_t capture_timestamp_ns{0};
  uint64_t frame_id{0};
  uint8_t horizon_s{0};  // 1, 2, or 3
  bool is_standstill{false};
  bool divergence_triggered{false};
  std::string trigger_reason;
  HorizonError err;
};

struct ShadowRollingStats
{
  size_t sample_count{0};
  float fde_1s_median_m{0.0f};
  float fde_1s_p90_m{0.0f};
  float fde_2s_median_m{0.0f};
  float fde_2s_p90_m{0.0f};
  float fde_3s_median_m{0.0f};
  float fde_3s_p90_m{0.0f};
  float ade_3s_median_m{0.0f};
  float ade_3s_p90_m{0.0f};
};

class RuntimeBridgeCore
{
public:
  explicit RuntimeBridgeCore(const BridgeConfig & cfg = BridgeConfig{});

  // Record an ego odometry pose in odom frame (stamped in Host CLOCK_MONOTONIC ns).
  void record_ego_pose(
    uint64_t stamp_ns, const Mat4f & T_odom_baselink, float vx, float vy = 0.0f,
    float yaw_rate = 0.0f);

  // Linear/SE(2) SLERP interpolation from the pose ring buffer.
  bool interpolate_pose(uint64_t stamp_ns, EgoPoseSample & out) const;

  // Clock-skew-immune transformation of base_link(t_capture) waypoints -> odom TrajectoryMsg.
  // Fixes VAD's hardcoded t=0 2.5 m/s velocity bug and derives omitted yaw/vx/ax.
  std::optional<TransformedTrajectory> transform_response(
    const TrajectoryResponsePacket & resp, uint64_t host_now_ns, bool enqueue_shadow = true);

  // Evaluate pending Shadow Mode predictions whose horizons (1s/2s/3s) have elapsed.
  std::vector<ShadowEvalResult> evaluate_shadow(uint64_t host_now_ns);

  // Rolling 10s median/p90 divergence statistics.
  ShadowRollingStats get_rolling_stats(uint64_t host_now_ns) const;

  size_t pending_prediction_count() const;
  size_t pose_sample_count() const;
  uint64_t odom_epoch() const;

private:
  struct PendingPrediction
  {
    uint64_t capture_timestamp_ns{0};
    uint64_t frame_id{0};
    uint64_t odom_epoch{0};
    std::vector<Waypoint2D> points_odom;
    bool eval_done[3]{false, false, false};  // 1s, 2s, 3s
    bool max_standstill{false};
  };

  struct TimedStat
  {
    uint64_t eval_timestamp_ns{0};
    uint8_t horizon_s{0};
    float fde_m{0.0f};
    float ade_m{0.0f};
  };

  static bool interpolate_traj_point(
    const std::vector<Waypoint2D> & pts, float tau_s, float & x, float & y, float & yaw);
  static float percentile(std::vector<float> & vals, float p);

  BridgeConfig cfg_;
  mutable std::mutex mutex_;
  std::deque<EgoPoseSample> poses_;
  uint64_t odom_epoch_{1};
  std::deque<PendingPrediction> pending_;
  std::deque<TimedStat> stats_window_;
  uint64_t last_trigger_ns_{0};
};

// ---------------------------------------------------------------------------
// POSIX TCP_NODELAY Binary Client ("E2EF" / "E2ET" / "E2EL") + 100ms Lease
// ---------------------------------------------------------------------------

struct LanClientConfig
{
  std::string host{"127.0.0.1"};
  uint16_t data_port{8421};
  uint64_t session_id_hash{0};
  uint32_t lease_period_ms{100};
  uint32_t lease_ttl_ms{300};
  int connect_timeout_ms{1500};
};

struct LanClientStats
{
  uint64_t frames_sent{0};
  uint64_t frames_received{0};
  uint64_t lease_pings_sent{0};
  uint64_t lease_acks_received{0};
  uint64_t last_lease_ack_ns{0};
  float last_lease_rtt_ms{0.0f};
  float last_infer_ms{0.0f};
  bool connected{false};
};

class LanInferenceClient
{
public:
  using TrajectoryCallback = std::function<void(const TrajectoryResponsePacket &)>;

  explicit LanInferenceClient(LanClientConfig cfg);
  ~LanInferenceClient();

  LanInferenceClient(const LanInferenceClient &) = delete;
  LanInferenceClient & operator=(const LanInferenceClient &) = delete;

  bool connect();
  void disconnect();

  bool send_frame(const LanFramePacket & pkt);
  bool send_lease_ping(uint32_t seq, uint64_t host_monotonic_ns);

  void set_trajectory_callback(TrajectoryCallback cb);

  // True when a connected session has not received a lease ACK within lease_ttl_ms.
  bool agent_lease_lost(uint64_t now_ns) const;
  bool is_connected() const { return connected_.load(); }
  LanClientStats stats() const;

private:
  bool send_all(const uint8_t * data, size_t len);
  bool recv_exact(uint8_t * data, size_t len);
  void rx_loop();
  void lease_loop();

  LanClientConfig cfg_;
  int fd_{-1};
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::mutex send_mutex_;
  std::mutex cb_mutex_;
  mutable std::mutex stats_mutex_;
  TrajectoryCallback traj_cb_;
  std::thread rx_thread_;
  std::thread lease_thread_;
  LanClientStats stats_;
  uint64_t connect_ns_{0};
  uint32_t lease_seq_{0};
  uint64_t last_ping_sent_ns_{0};
  uint32_t last_ping_seq_{0};
};

}  // namespace e2e::bridge

#endif  // E2E_RUNTIME_BRIDGE__RUNTIME_BRIDGE_HPP_
