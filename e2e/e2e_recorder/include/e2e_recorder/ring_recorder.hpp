#ifndef E2E_RECORDER__RING_RECORDER_HPP_
#define E2E_RECORDER__RING_RECORDER_HPP_

#include "e2e_recorder/mcap_lite_writer.hpp"

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace e2e::recorder
{

enum class RecorderMode : uint8_t
{
  IDLE = 0,
  MANUAL = 1,
  SHADOW_CONTINUOUS = 2,
  SHADOW_RING = 3,
};

enum class RecorderProfile : uint8_t
{
  MINIMAL_SHADOW = 0,
  TRAINING_FULL = 1,
  DEBUG_RAW = 2,
};

enum class DiskHealth : uint8_t
{
  OK = 0,
  WARN_LOW = 1,       // < 50 GB free
  DOWNGRADE_ONLY = 2, // < 20 GB free (downgrade debug_raw -> event-only minimal_shadow)
  HARD_STOP = 3,      // < 15 GB free (stop writing to protect rootfs)
};

struct ShadowSessionMetadata
{
  std::string session_id{"default_session"};
  std::string vehicle_id{"test_car_01"};
  std::string sensor_config_hash{"0"};
  std::string urdf_tf_hash{"0"};
  std::string dbw_stage{"DISCONNECTED"};
  std::string model_id{"none"};
  std::string model_version{"0.0.0"};
  std::string checkpoint_sha256{""};
  std::string runtime_backend{"none"};
  std::string compute_host{"local"};
  std::string transport_profile{"LOCAL_SHM_IPC"};
  uint32_t stream_enabled_mask{0};
  std::string git_commit{""};
  std::string start_utc_iso{""};

  std::map<std::string, std::string> to_map() const;
};

struct RecordedClipInfo
{
  uint64_t seq{0};
  std::string reason;
  std::vector<std::string> tags;
  std::string mcap_path;
  std::string sidecar_json_path;
  uint64_t t_event_ns{0};
  uint64_t t_start_ns{0};
  uint64_t t_end_ns{0};
  uint64_t message_count{0};
  uint64_t byte_size{0};
};

struct RecorderConfig
{
  std::string bag_dir{"/tmp/e2e_bags"};
  double ring_duration_s{30.0};
  double segment_duration_s{1.0};
  double pre_roll_s{15.0};
  double post_roll_s{10.0};
  double max_clip_s{60.0};

  // Disk-space watermarks matching unified Round-2 reconciliation (50 / 20 / 15 GB).
  uint64_t warn_free_bytes{50ULL * 1024ULL * 1024ULL * 1024ULL};
  uint64_t downgrade_free_bytes{20ULL * 1024ULL * 1024ULL * 1024ULL};
  uint64_t hard_stop_free_bytes{15ULL * 1024ULL * 1024ULL * 1024ULL};

  // Shadow divergence auto-trigger thresholds.
  double trigger_fde_2s_m{1.5};
  double trigger_ade_3s_m{1.0};
  double trigger_lat_err_1s_m{0.5};
  double trigger_sustain_s{0.5};
  double trigger_cooldown_s{5.0};

  // Additional topics explicitly allowed beyond the selected profile list.
  std::vector<std::string> extra_topics;

  // Optional override for deterministic unit testing of statvfs guard.
  std::function<uint64_t(const std::string &)> free_bytes_provider;
};

struct RecorderStatus
{
  RecorderMode mode{RecorderMode::IDLE};
  RecorderProfile profile{RecorderProfile::MINIMAL_SHADOW};
  DiskHealth disk_health{DiskHealth::OK};
  uint64_t disk_free_bytes{0};
  std::size_t ring_segment_count{0};
  double ring_duration_s{0.0};
  uint64_t ring_bytes{0};
  std::size_t pending_clips{0};
  uint64_t total_messages_written{0};
  uint64_t total_bytes_written{0};
  double write_rate_mb_s{0.0};
  std::string active_continuous_path;
  std::vector<RecordedClipInfo> flushed_clips;
};

/// Returns canonical topic allowlist for each recording profile.
std::vector<std::string> profile_topics(RecorderProfile profile);
const char * to_string(RecorderMode mode);
const char * to_string(RecorderProfile profile);
const char * to_string(DiskHealth health);

/// 30s rolling-ring MCAP v0 recorder supporting MANUAL, SHADOW_CONTINUOUS, and SHADOW_RING modes.
class RingRecorder
{
public:
  explicit RingRecorder(RecorderConfig config = {});
  ~RingRecorder();

  RingRecorder(const RingRecorder &) = delete;
  RingRecorder & operator=(const RingRecorder &) = delete;

  bool start(
    RecorderMode mode, RecorderProfile profile, const ShadowSessionMetadata & session_meta,
    uint64_t now_ns, std::string * error = nullptr);
  bool stop(std::string * error = nullptr);

  uint16_t register_schema(
    const std::string & name, const std::string & encoding, const std::vector<uint8_t> & data);
  uint16_t register_channel(
    uint16_t schema_id, const std::string & topic, const std::string & message_encoding,
    const std::map<std::string, std::string> & metadata = {});

  /// Updates session metadata (e.g. model change or DBW stage change).
  void update_session_metadata(const ShadowSessionMetadata & session_meta);

  /// Records a raw message payload (e.g., CDR bytes from GenericSubscription, NVJPEG, JSON).
  /// Respects profile topic filtering (except explicitly forced bookmark/metrics topics).
  bool push_message(
    const std::string & topic, uint64_t log_time_ns, uint64_t publish_time_ns,
    const uint8_t * data, std::size_t size, bool keyframe = false, bool bypass_profile = false);

  /// Feeds real-time Shadow divergence metrics to evaluate sustained auto-trigger rules.
  bool check_shadow_divergence(
    double ade_3s_m, double fde_2s_m, double lat_err_1s_m, double ego_vx_mps, uint64_t now_ns);

  /// Triggers an event-based clip flush covering [t_event - 15s, t_event + 10s],
  /// coalescing overlapping triggers up to max_clip_s (60s).
  bool trigger_event(
    const std::string & reason, uint64_t t_event_ns,
    const std::vector<std::string> & tags = {});

  /// Advances segment rotation, disk guard checks, and flushes completed post-roll clips.
  std::vector<RecordedClipInfo> tick(uint64_t now_ns);

  /// Evaluates disk health via statvfs (or injected provider).
  DiskHealth check_disk_health(uint64_t * out_free_bytes = nullptr);

  /// Dynamically updates pre/post-roll and shadow-divergence trigger thresholds.
  void update_triggers(
    double pre_roll_s, double post_roll_s, double ade_3s_m, double fde_2s_m, double lat_err_1s_m);

  /// Sets an explicit custom topic allowlist (non-empty overrides profile allowlist).
  void set_custom_topics(const std::vector<std::string> & topics);
  std::vector<std::string> custom_topics() const;

  RecorderStatus status() const;
  std::string status_json(const std::vector<std::string> & subscribed_topics = {}) const;
  std::vector<RecordedClipInfo> flushed_clips() const;

private:
  struct BufferedMessage
  {
    uint16_t channel_id{0};
    uint32_t sequence{0};
    uint64_t log_time_ns{0};
    uint64_t publish_time_ns{0};
    bool keyframe{false};
    std::vector<uint8_t> payload;
  };

  struct Segment
  {
    uint64_t id{0};
    uint64_t start_ns{0};
    uint64_t end_ns{0};
    uint64_t byte_size{0};
    std::vector<BufferedMessage> messages;
  };

  struct PendingClip
  {
    uint64_t seq{0};
    std::string reason;
    std::vector<std::string> tags;
    uint64_t t_event_ns{0};
    uint64_t t_start_ns{0};
    uint64_t t_end_ns{0};
    uint64_t t_hard_cap_ns{0};
  };

  bool is_topic_allowed_locked(const std::string & topic) const;
  bool ensure_dirs_locked(std::string * error) const;
  void rotate_segment_if_needed_locked(uint64_t msg_time_ns);
  void evict_old_segments_locked(uint64_t now_ns);
  bool flush_clip_locked(const PendingClip & clip, RecordedClipInfo & out_info);
  uint64_t query_free_bytes_locked() const;
  DiskHealth classify_free_bytes(uint64_t free_bytes) const;
  bool open_continuous_writer_locked(uint64_t now_ns, std::string * error);
  void close_continuous_writer_locked();
  static std::string sanitize_reason(const std::string & reason);
  static std::string format_utc_stamp(uint64_t fallback_seq);
  static std::string json_escape(const std::string & s);

  RecorderConfig config_;
  mutable std::mutex mutex_;

  RecorderMode mode_{RecorderMode::IDLE};
  RecorderProfile profile_{RecorderProfile::MINIMAL_SHADOW};
  DiskHealth disk_health_{DiskHealth::OK};
  uint64_t last_free_bytes_{0};
  ShadowSessionMetadata session_meta_;

  std::vector<McapSchemaRecord> schemas_;
  std::vector<McapChannelRecord> channels_;
  std::unordered_map<std::string, uint16_t> topic_to_channel_;
  std::unordered_map<uint16_t, uint32_t> channel_seq_;
  uint16_t next_schema_id_{1};
  uint16_t next_channel_id_{1};

  std::deque<Segment> ring_;
  uint64_t next_segment_id_{1};
  uint64_t segment_duration_ns_{1000000000ULL};
  uint64_t ring_duration_ns_{30000000000ULL};
  uint64_t pre_roll_ns_{15000000000ULL};
  uint64_t post_roll_ns_{10000000000ULL};
  uint64_t max_clip_ns_{60000000000ULL};

  std::vector<PendingClip> pending_clips_;
  std::vector<RecordedClipInfo> flushed_clips_;
  uint64_t next_clip_seq_{1};

  // Continuous writer (MANUAL / SHADOW_CONTINUOUS).
  McapLiteWriter continuous_writer_;
  bool continuous_open_{false};
  std::string active_continuous_path_;
  std::string last_continuous_path_;
  uint64_t continuous_open_time_ns_{0};
  std::vector<std::string> custom_topics_;

  // Shadow divergence state.
  bool divergence_active_{false};
  uint64_t divergence_start_ns_{0};
  uint64_t last_divergence_trigger_ns_{0};

  // Stats.
  uint64_t total_messages_written_{0};
  uint64_t total_bytes_written_{0};
  uint64_t rate_window_start_ns_{0};
  uint64_t rate_window_bytes_{0};
  double write_rate_mb_s_{0.0};
};

}  // namespace e2e::recorder

#endif  // E2E_RECORDER__RING_RECORDER_HPP_
