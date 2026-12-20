#include "e2e_recorder/ring_recorder.hpp"

#include <sys/statvfs.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace e2e::recorder
{

namespace
{
constexpr uint64_t kNsPerSec = 1000000000ULL;
constexpr const char * kShadowMetaName = "e2e.shadow_session.v1";

uint64_t sec_to_ns(double s)
{
  return s <= 0.0 ? 0ULL : static_cast<uint64_t>(s * 1e9);
}

bool is_always_allowed_topic(const std::string & topic)
{
  return topic == "/e2e/bookmarks" || topic == "/e2e/shadow/metrics" ||
         topic == "/e2e/bridge/metrics" || topic == "/e2e/safety/state";
}

}  // namespace

std::map<std::string, std::string> ShadowSessionMetadata::to_map() const
{
  return {
    {"session_id", session_id},
    {"vehicle_id", vehicle_id},
    {"sensor_config_hash", sensor_config_hash},
    {"urdf_tf_hash", urdf_tf_hash},
    {"dbw_stage", dbw_stage},
    {"model_id", model_id},
    {"model_version", model_version},
    {"checkpoint_sha256", checkpoint_sha256},
    {"runtime_backend", runtime_backend},
    {"compute_host", compute_host},
    {"transport_profile", transport_profile},
    {"stream_enabled_mask", std::to_string(stream_enabled_mask)},
    {"git_commit", git_commit},
    {"start_utc_iso", start_utc_iso},
  };
}

const char * to_string(RecorderMode mode)
{
  switch (mode) {
    case RecorderMode::IDLE: return "IDLE";
    case RecorderMode::MANUAL: return "MANUAL";
    case RecorderMode::SHADOW_CONTINUOUS: return "SHADOW_CONTINUOUS";
    case RecorderMode::SHADOW_RING: return "SHADOW_RING";
  }
  return "IDLE";
}

const char * to_string(RecorderProfile profile)
{
  switch (profile) {
    case RecorderProfile::MINIMAL_SHADOW: return "minimal_shadow";
    case RecorderProfile::TRAINING_FULL: return "training_full";
    case RecorderProfile::DEBUG_RAW: return "debug_raw";
  }
  return "minimal_shadow";
}

const char * to_string(DiskHealth health)
{
  switch (health) {
    case DiskHealth::OK: return "OK";
    case DiskHealth::WARN_LOW: return "WARN_LOW";
    case DiskHealth::DOWNGRADE_ONLY: return "DOWNGRADE_ONLY";
    case DiskHealth::HARD_STOP: return "HARD_STOP";
  }
  return "OK";
}

std::vector<std::string> profile_topics(RecorderProfile profile)
{
  // Reconciled Round-2 topic allowlists covering both /e2e/raw_trajectory & /e2e/validated_trajectory.
  std::vector<std::string> topics = {
    "/sensing/camera/cam_front/nvjpeg",
    "/sensing/camera/cam_back/nvjpeg",
    "/sensing/camera/cam_fl/nvjpeg",
    "/sensing/camera/cam_bl/nvjpeg",
    "/sensing/camera/cam_fr/nvjpeg",
    "/sensing/camera/cam_br/nvjpeg",
    "/localization/kinematic_state",
    "/localization/acceleration",
    "/vehicle/status/velocity_status",
    "/vehicle/status/steering_status",
    "/vehicle/status/gear_status",
    "/vehicle/status/control_mode",
    "/vehicle/status/actuation_status",
    "/pacmod/steering_rpt",
    "/pacmod/brake_rpt",
    "/pacmod/accel_rpt",
    "/pacmod/shift_rpt",
    "/pacmod/turn_rpt",
    "/pacmod/vehicle_speed_rpt",
    "/pacmod/wheel_speed_rpt",
    "/pacmod/global_rpt",
    "/pacmod/steering_aux_rpt",
    "/pacmod/brake_aux_rpt",
    "/pacmod/accel_aux_rpt",
    "/pacmod/shift_aux_rpt",
    "/radar_1/radar_tracks",
    "/radar_1/objects",
    "/radar_1/esr_track",
    "/radar_1/esr_status_1",
    "/tf",
    "/tf_static",
    "/sensing/radar/front/scan",
    "/e2e/raw_trajectory",
    "/e2e/validated_trajectory",
    "/e2e/bridge/metrics",
    "/e2e/shadow/metrics",
    "/control/command/control_cmd",
    "/e2e/safety/state",
    "/e2e/sensor_hub/status",
    "/e2e/safety_supervisor/status",
    "/diagnostics",
    "/e2e/bookmarks",
  };
  if (profile == RecorderProfile::TRAINING_FULL || profile == RecorderProfile::DEBUG_RAW) {
    topics.push_back("/sensing/lidar/top/pointcloud_roi");
    topics.push_back("/sensing/lidar/top/pointcloud_before_sync");
    topics.push_back("/velodyne_points");
    topics.push_back("/sensing/radar/front_center/tracks");
    topics.push_back("/sensing/imu/imu_raw");
    topics.push_back("/sensing/imu/imu_data");
    topics.push_back("/novatel/oem7/imu/data");
    topics.push_back("/novatel/oem7/imu/data_raw");
    topics.push_back("/novatel/oem7/fix");
    topics.push_back("/novatel/oem7/inspva");
    topics.push_back("/sensing/gnss/pose_with_covariance");
    topics.push_back("/sensing/camera/camera_info");
    topics.push_back("/camera0/image_raw/compressed");
    topics.push_back("/camera0/camera_info");
    topics.push_back("/camera1/image_raw/compressed");
    topics.push_back("/camera1/camera_info");
    topics.push_back("/e2e/sensor_hub/masks");
    const char * cam_names[6] = {
      "CAM_FRONT", "CAM_BACK", "CAM_FRONT_LEFT", "CAM_BACK_LEFT", "CAM_FRONT_RIGHT", "CAM_BACK_RIGHT"};
    for (const char * c : cam_names) {
      topics.push_back(std::string("/sensing/camera/") + c + "/image_raw/compressed");
      topics.push_back(std::string("/sensing/camera/") + c + "/camera_info");
    }
  }
  if (profile == RecorderProfile::DEBUG_RAW) {
    topics.push_back("/camera0/image_raw");
    topics.push_back("/camera1/image_raw");
    topics.push_back("/pacmod/from_can_bus");
    topics.push_back("/radar_1/from_can_bus");
    topics.push_back("/sensing/camera/cam_front/image_raw");
    topics.push_back("/sensing/lidar/top/pointcloud_raw_ex");
    topics.push_back("/e2e/lan/transport_stats");
    const char * cam_names[6] = {
      "CAM_FRONT", "CAM_BACK", "CAM_FRONT_LEFT", "CAM_BACK_LEFT", "CAM_FRONT_RIGHT", "CAM_BACK_RIGHT"};
    for (const char * c : cam_names) {
      topics.push_back(std::string("/sensing/camera/") + c + "/image_raw");
    }
  }
  return topics;
}

RingRecorder::RingRecorder(RecorderConfig config)
: config_(std::move(config)),
  segment_duration_ns_(std::max<uint64_t>(100000000ULL, sec_to_ns(config_.segment_duration_s))),
  ring_duration_ns_(std::max<uint64_t>(segment_duration_ns_, sec_to_ns(config_.ring_duration_s))),
  pre_roll_ns_(sec_to_ns(config_.pre_roll_s)),
  post_roll_ns_(sec_to_ns(config_.post_roll_s)),
  max_clip_ns_(std::max<uint64_t>(pre_roll_ns_ + post_roll_ns_, sec_to_ns(config_.max_clip_s)))
{
}

RingRecorder::~RingRecorder()
{
  stop(nullptr);
}

bool RingRecorder::ensure_dirs_locked(std::string * error) const
{
  std::error_code ec;
  std::filesystem::create_directories(std::filesystem::path(config_.bag_dir) / "events", ec);
  if (ec) {
    if (error) *error = "Failed to create events dir: " + ec.message();
    return false;
  }
  std::filesystem::create_directories(std::filesystem::path(config_.bag_dir) / "sessions", ec);
  if (ec) {
    if (error) *error = "Failed to create sessions dir: " + ec.message();
    return false;
  }
  return true;
}

uint64_t RingRecorder::query_free_bytes_locked() const
{
  if (config_.free_bytes_provider) {
    return config_.free_bytes_provider(config_.bag_dir);
  }
  struct statvfs st{};
  if (::statvfs(config_.bag_dir.c_str(), &st) != 0) {
    // Fallback to parent directory if bag_dir does not exist yet.
    const auto parent = std::filesystem::path(config_.bag_dir).parent_path();
    const std::string probe = parent.empty() ? "/" : parent.string();
    if (::statvfs(probe.c_str(), &st) != 0) return 0;
  }
  return static_cast<uint64_t>(st.f_bavail) * static_cast<uint64_t>(st.f_frsize);
}

DiskHealth RingRecorder::classify_free_bytes(uint64_t free_bytes) const
{
  if (free_bytes < config_.hard_stop_free_bytes) return DiskHealth::HARD_STOP;
  if (free_bytes < config_.downgrade_free_bytes) return DiskHealth::DOWNGRADE_ONLY;
  if (free_bytes < config_.warn_free_bytes) return DiskHealth::WARN_LOW;
  return DiskHealth::OK;
}

DiskHealth RingRecorder::check_disk_health(uint64_t * out_free_bytes)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_free_bytes_ = query_free_bytes_locked();
  disk_health_ = classify_free_bytes(last_free_bytes_);
  if (out_free_bytes) *out_free_bytes = last_free_bytes_;
  return disk_health_;
}

bool RingRecorder::start(
  RecorderMode mode, RecorderProfile profile, const ShadowSessionMetadata & session_meta,
  uint64_t now_ns, std::string * error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (mode == RecorderMode::IDLE) {
    close_continuous_writer_locked();
    mode_ = RecorderMode::IDLE;
    return true;
  }
  if (!ensure_dirs_locked(error)) return false;

  last_free_bytes_ = query_free_bytes_locked();
  disk_health_ = classify_free_bytes(last_free_bytes_);
  if (disk_health_ == DiskHealth::HARD_STOP) {
    if (error) *error = "Disk space below hard-stop threshold (15 GB)";
    mode_ = RecorderMode::IDLE;
    return false;
  }
  if (disk_health_ == DiskHealth::DOWNGRADE_ONLY) {
    profile = RecorderProfile::MINIMAL_SHADOW;
    if (mode != RecorderMode::SHADOW_RING) {
      mode = RecorderMode::SHADOW_RING;
    }
  }

  close_continuous_writer_locked();
  mode_ = mode;
  profile_ = profile;
  session_meta_ = session_meta;
  ring_.clear();
  pending_clips_.clear();
  divergence_active_ = false;
  divergence_start_ns_ = 0;
  rate_window_start_ns_ = now_ns;
  rate_window_bytes_ = 0;

  if (mode_ == RecorderMode::MANUAL || mode_ == RecorderMode::SHADOW_CONTINUOUS) {
    return open_continuous_writer_locked(now_ns, error);
  }
  return true;
}

bool RingRecorder::open_continuous_writer_locked(uint64_t now_ns, std::string * error)
{
  const std::string filename =
    format_utc_stamp(next_clip_seq_) + "_" + sanitize_reason(to_string(mode_)) + "_" +
    sanitize_reason(session_meta_.session_id) + ".mcap";
  active_continuous_path_ = (std::filesystem::path(config_.bag_dir) / "sessions" / filename).string();
  if (!continuous_writer_.open(active_continuous_path_, "ros2", "e2e_mcap_lite/1.0", error)) {
    return false;
  }
  last_continuous_path_ = active_continuous_path_;
  continuous_open_ = true;
  continuous_open_time_ns_ = now_ns;
  for (const auto & s : schemas_) {
    continuous_writer_.register_schema(s.name, s.encoding, s.data, s.id);
  }
  for (const auto & c : channels_) {
    continuous_writer_.register_channel(c.schema_id, c.topic, c.message_encoding, c.metadata, c.id);
  }
  continuous_writer_.write_metadata(kShadowMetaName, session_meta_.to_map());
  return true;
}

void RingRecorder::close_continuous_writer_locked()
{
  if (continuous_open_) {
    continuous_writer_.close(true, nullptr);
    continuous_open_ = false;
  }
}

bool RingRecorder::stop(std::string * error)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (continuous_open_) {
    if (!continuous_writer_.close(true, error)) {
      continuous_open_ = false;
      mode_ = RecorderMode::IDLE;
      return false;
    }
    continuous_open_ = false;
  }
  // Flush any pending clips with whatever post-roll has accumulated before stopping.
  for (const auto & clip : pending_clips_) {
    RecordedClipInfo info;
    if (flush_clip_locked(clip, info)) {
      flushed_clips_.push_back(std::move(info));
    }
  }
  pending_clips_.clear();
  mode_ = RecorderMode::IDLE;
  return true;
}

uint16_t RingRecorder::register_schema(
  const std::string & name, const std::string & encoding, const std::vector<uint8_t> & data)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & s : schemas_) {
    if (s.name == name && s.encoding == encoding) return s.id;
  }
  const uint16_t id = next_schema_id_++;
  schemas_.push_back({id, name, encoding, data});
  if (continuous_open_) {
    continuous_writer_.register_schema(name, encoding, data, id);
  }
  return id;
}

uint16_t RingRecorder::register_channel(
  uint16_t schema_id, const std::string & topic, const std::string & message_encoding,
  const std::map<std::string, std::string> & metadata)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = topic_to_channel_.find(topic);
  if (it != topic_to_channel_.end()) return it->second;
  const uint16_t id = next_channel_id_++;
  channels_.push_back({id, schema_id, topic, message_encoding, metadata});
  topic_to_channel_[topic] = id;
  channel_seq_[id] = 0;
  if (continuous_open_) {
    continuous_writer_.register_channel(schema_id, topic, message_encoding, metadata, id);
  }
  return id;
}

void RingRecorder::update_session_metadata(const ShadowSessionMetadata & session_meta)
{
  std::lock_guard<std::mutex> lock(mutex_);
  session_meta_ = session_meta;
  if (continuous_open_) {
    continuous_writer_.write_metadata(kShadowMetaName, session_meta_.to_map());
  }
}

void RingRecorder::set_custom_topics(const std::vector<std::string> & topics)
{
  std::lock_guard<std::mutex> lock(mutex_);
  custom_topics_.clear();
  for (const auto & t : topics) {
    if (t.empty()) continue;
    if (std::find(custom_topics_.begin(), custom_topics_.end(), t) == custom_topics_.end()) {
      custom_topics_.push_back(t);
    }
  }
}

std::vector<std::string> RingRecorder::custom_topics() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return custom_topics_;
}

bool RingRecorder::is_topic_allowed_locked(const std::string & topic) const
{
  if (is_always_allowed_topic(topic)) return true;
  if (!custom_topics_.empty()) {
    return std::find(custom_topics_.begin(), custom_topics_.end(), topic) != custom_topics_.end();
  }
  if (std::find(config_.extra_topics.begin(), config_.extra_topics.end(), topic) !=
      config_.extra_topics.end()) {
    return true;
  }
  const auto allowed = profile_topics(profile_);
  return std::find(allowed.begin(), allowed.end(), topic) != allowed.end();
}

void RingRecorder::rotate_segment_if_needed_locked(uint64_t msg_time_ns)
{
  if (ring_.empty()) {
    const uint64_t bucket_start = (msg_time_ns / segment_duration_ns_) * segment_duration_ns_;
    ring_.push_back({next_segment_id_++, bucket_start, msg_time_ns, 0, {}});
    return;
  }
  auto & cur = ring_.back();
  if (msg_time_ns >= cur.start_ns + segment_duration_ns_) {
    const uint64_t bucket_start = (msg_time_ns / segment_duration_ns_) * segment_duration_ns_;
    ring_.push_back({next_segment_id_++, bucket_start, msg_time_ns, 0, {}});
  } else if (msg_time_ns > cur.end_ns) {
    cur.end_ns = msg_time_ns;
  }
}

void RingRecorder::evict_old_segments_locked(uint64_t now_ns)
{
  if (ring_.empty()) return;
  const uint64_t keep_after = (now_ns > ring_duration_ns_) ? (now_ns - ring_duration_ns_) : 0ULL;
  // Never evict segments pinned by an active pending clip's pre-roll.
  uint64_t min_pinned_start = UINT64_MAX;
  for (const auto & clip : pending_clips_) {
    min_pinned_start = std::min(min_pinned_start, clip.t_start_ns);
  }
  while (!ring_.empty()) {
    const auto & front = ring_.front();
    const bool older_than_ring = front.end_ns < keep_after;
    const bool needed_by_clip = front.end_ns >= min_pinned_start;
    if (older_than_ring && !needed_by_clip) {
      ring_.pop_front();
    } else {
      break;
    }
  }
}

bool RingRecorder::push_message(
  const std::string & topic, uint64_t log_time_ns, uint64_t publish_time_ns,
  const uint8_t * data, std::size_t size, bool keyframe, bool bypass_profile)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (mode_ == RecorderMode::IDLE || disk_health_ == DiskHealth::HARD_STOP) return false;
  if (!bypass_profile && !is_topic_allowed_locked(topic)) return false;

  // Auto-register raw bytes schema/channel on first use if caller did not pre-register.
  uint16_t ch_id = 0;
  auto it = topic_to_channel_.find(topic);
  if (it == topic_to_channel_.end()) {
    uint16_t sch_id = 0;
    for (const auto & s : schemas_) {
      if (s.name == "e2e/raw_payload") {
        sch_id = s.id;
        break;
      }
    }
    if (sch_id == 0) {
      sch_id = next_schema_id_++;
      schemas_.push_back({sch_id, "e2e/raw_payload", "raw", {}});
      if (continuous_open_) continuous_writer_.register_schema("e2e/raw_payload", "raw", {}, sch_id);
    }
    ch_id = next_channel_id_++;
    channels_.push_back({ch_id, sch_id, topic, "cdr", {}});
    topic_to_channel_[topic] = ch_id;
    channel_seq_[ch_id] = 0;
    if (continuous_open_) continuous_writer_.register_channel(sch_id, topic, "cdr", {}, ch_id);
  } else {
    ch_id = it->second;
  }

  const uint32_t seq = channel_seq_[ch_id]++;
  if (mode_ == RecorderMode::MANUAL || mode_ == RecorderMode::SHADOW_CONTINUOUS) {
    if (!continuous_open_) return false;
    if (!continuous_writer_.write_message(ch_id, seq, log_time_ns, publish_time_ns, data, size)) {
      return false;
    }
    ++total_messages_written_;
    total_bytes_written_ += size;
    rate_window_bytes_ += size;
    return true;
  }

  // SHADOW_RING mode: append into 1-second rolling ring segments.
  rotate_segment_if_needed_locked(log_time_ns);
  BufferedMessage msg;
  msg.channel_id = ch_id;
  msg.sequence = seq;
  msg.log_time_ns = log_time_ns;
  msg.publish_time_ns = publish_time_ns;
  msg.keyframe = keyframe;
  if (size > 0 && data != nullptr) {
    msg.payload.assign(data, data + size);
  }
  ring_.back().byte_size += size;
  ring_.back().messages.push_back(std::move(msg));
  rate_window_bytes_ += size;
  evict_old_segments_locked(log_time_ns);
  return true;
}

bool RingRecorder::check_shadow_divergence(
  double ade_3s_m, double fde_2s_m, double lat_err_1s_m, double ego_vx_mps, uint64_t now_ns)
{
  // Standstill skip (matches RuntimeBridgeCore rule: v < 0.3 m/s).
  if (std::abs(ego_vx_mps) < 0.3) {
    std::lock_guard<std::mutex> lock(mutex_);
    divergence_active_ = false;
    return false;
  }
  const bool breached = (fde_2s_m > config_.trigger_fde_2s_m) ||
                        (ade_3s_m > config_.trigger_ade_3s_m) ||
                        (std::abs(lat_err_1s_m) > config_.trigger_lat_err_1s_m);
  bool should_trigger = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!breached) {
      divergence_active_ = false;
      return false;
    }
    if (!divergence_active_) {
      divergence_active_ = true;
      divergence_start_ns_ = now_ns;
    }
    const uint64_t sustain_ns = sec_to_ns(config_.trigger_sustain_s);
    const uint64_t cooldown_ns = sec_to_ns(config_.trigger_cooldown_s);
    const bool cooldown_ok =
      (last_divergence_trigger_ns_ == 0) || (now_ns >= last_divergence_trigger_ns_ + cooldown_ns);
    if ((now_ns >= divergence_start_ns_ + sustain_ns) && cooldown_ok) {
      last_divergence_trigger_ns_ = now_ns;
      should_trigger = true;
    }
  }
  if (should_trigger) {
    return trigger_event("shadow_divergence", now_ns, {"auto", "divergence"});
  }
  return false;
}

bool RingRecorder::trigger_event(
  const std::string & reason, uint64_t t_event_ns, const std::vector<std::string> & tags)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (mode_ == RecorderMode::IDLE || disk_health_ == DiskHealth::HARD_STOP) return false;
  const uint64_t t_start = (t_event_ns > pre_roll_ns_) ? (t_event_ns - pre_roll_ns_) : 0ULL;
  const uint64_t t_end = t_event_ns + post_roll_ns_;

  // Coalesce overlapping triggers within active clip window (capped at max_clip_s = 60s).
  for (auto & clip : pending_clips_) {
    if (t_start <= clip.t_end_ns) {
      const uint64_t new_end = std::min(std::max(clip.t_end_ns, t_end), clip.t_hard_cap_ns);
      clip.t_end_ns = new_end;
      for (const auto & tag : tags) {
        if (std::find(clip.tags.begin(), clip.tags.end(), tag) == clip.tags.end()) {
          clip.tags.push_back(tag);
        }
      }
      if (clip.reason.find(reason) == std::string::npos) {
        clip.reason += "_" + sanitize_reason(reason);
      }
      return true;
    }
  }

  PendingClip clip;
  clip.seq = next_clip_seq_++;
  clip.reason = sanitize_reason(reason);
  clip.tags = tags;
  clip.t_event_ns = t_event_ns;
  clip.t_start_ns = t_start;
  clip.t_end_ns = t_end;
  clip.t_hard_cap_ns = t_start + max_clip_ns_;
  pending_clips_.push_back(std::move(clip));
  return true;
}

std::vector<RecordedClipInfo> RingRecorder::tick(uint64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<RecordedClipInfo> newly_flushed;

  // Periodic disk-space guard check (50 / 20 / 15 GB).
  last_free_bytes_ = query_free_bytes_locked();
  disk_health_ = classify_free_bytes(last_free_bytes_);
  if (disk_health_ == DiskHealth::HARD_STOP && mode_ != RecorderMode::IDLE) {
    close_continuous_writer_locked();
    pending_clips_.clear();
    mode_ = RecorderMode::IDLE;
    return newly_flushed;
  }
  if (disk_health_ == DiskHealth::DOWNGRADE_ONLY && mode_ != RecorderMode::IDLE) {
    if (profile_ == RecorderProfile::DEBUG_RAW || profile_ == RecorderProfile::TRAINING_FULL) {
      profile_ = RecorderProfile::MINIMAL_SHADOW;
    }
    if (mode_ != RecorderMode::SHADOW_RING) {
      close_continuous_writer_locked();
      mode_ = RecorderMode::SHADOW_RING;
    }
  }

  // Update write rate estimate over 1s windows.
  if (rate_window_start_ns_ == 0) {
    rate_window_start_ns_ = now_ns;
  } else if (now_ns >= rate_window_start_ns_ + kNsPerSec) {
    const double dt_s = static_cast<double>(now_ns - rate_window_start_ns_) * 1e-9;
    write_rate_mb_s_ = (static_cast<double>(rate_window_bytes_) / (1024.0 * 1024.0)) / dt_s;
    rate_window_start_ns_ = now_ns;
    rate_window_bytes_ = 0;
  }

  // Flush any clip whose post-roll deadline has elapsed.
  std::vector<PendingClip> remaining;
  for (const auto & clip : pending_clips_) {
    if (now_ns >= clip.t_end_ns) {
      RecordedClipInfo info;
      if (flush_clip_locked(clip, info)) {
        flushed_clips_.push_back(info);
        newly_flushed.push_back(std::move(info));
      }
    } else {
      remaining.push_back(clip);
    }
  }
  pending_clips_ = std::move(remaining);

  evict_old_segments_locked(now_ns);
  return newly_flushed;
}

bool RingRecorder::flush_clip_locked(const PendingClip & clip, RecordedClipInfo & out_info)
{
  std::string err;
  if (!ensure_dirs_locked(&err)) return false;

  const std::string stem = format_utc_stamp(clip.seq) + "_" + clip.reason + "_" + std::to_string(clip.seq);
  const auto events_dir = std::filesystem::path(config_.bag_dir) / "events";
  const std::string final_mcap = (events_dir / (stem + ".mcap")).string();
  const std::string tmp_mcap = final_mcap + ".tmp";
  const std::string sidecar_json = (events_dir / (stem + ".json")).string();

  McapLiteWriter writer;
  if (!writer.open(tmp_mcap, "ros2", "e2e_mcap_lite/1.0", &err)) return false;

  for (const auto & s : schemas_) {
    writer.register_schema(s.name, s.encoding, s.data, s.id);
  }
  for (const auto & c : channels_) {
    writer.register_channel(c.schema_id, c.topic, c.message_encoding, c.metadata, c.id);
  }
  auto meta = session_meta_.to_map();
  meta["clip_reason"] = clip.reason;
  meta["clip_seq"] = std::to_string(clip.seq);
  meta["t_event_ns"] = std::to_string(clip.t_event_ns);
  meta["t_start_ns"] = std::to_string(clip.t_start_ns);
  meta["t_end_ns"] = std::to_string(clip.t_end_ns);
  writer.write_metadata(kShadowMetaName, meta);

  uint64_t written_msgs = 0;
  uint64_t payload_bytes = 0;
  uint64_t actual_start = UINT64_MAX;
  uint64_t actual_end = 0;

  for (const auto & seg : ring_) {
    if (seg.end_ns < clip.t_start_ns || seg.start_ns > clip.t_end_ns) continue;
    for (const auto & m : seg.messages) {
      if (m.log_time_ns < clip.t_start_ns || m.log_time_ns > clip.t_end_ns) continue;
      if (writer.write_message(
            m.channel_id, m.sequence, m.log_time_ns, m.publish_time_ns,
            m.payload.data(), m.payload.size())) {
        ++written_msgs;
        payload_bytes += m.payload.size();
        actual_start = std::min(actual_start, m.log_time_ns);
        actual_end = std::max(actual_end, m.log_time_ns);
      }
    }
  }

  if (!writer.close(true, &err)) {
    std::error_code ec;
    std::filesystem::remove(tmp_mcap, ec);
    return false;
  }

  std::error_code ec;
  std::filesystem::rename(tmp_mcap, final_mcap, ec);
  if (ec) {
    std::filesystem::remove(tmp_mcap, ec);
    return false;
  }

  const uint64_t file_bytes = writer.bytes_written();
  total_messages_written_ += written_msgs;
  total_bytes_written_ += file_bytes;
  rate_window_bytes_ += file_bytes;

  out_info.seq = clip.seq;
  out_info.reason = clip.reason;
  out_info.tags = clip.tags;
  out_info.mcap_path = final_mcap;
  out_info.sidecar_json_path = sidecar_json;
  out_info.t_event_ns = clip.t_event_ns;
  out_info.t_start_ns = (written_msgs > 0) ? actual_start : clip.t_start_ns;
  out_info.t_end_ns = (written_msgs > 0) ? actual_end : clip.t_end_ns;
  out_info.message_count = written_msgs;
  out_info.byte_size = file_bytes;

  // Write JSON summary sidecar for instant UI indexing.
  std::ofstream jfs(sidecar_json, std::ios::trunc);
  if (jfs.is_open()) {
    jfs << "{\n"
        << "  \"seq\": " << out_info.seq << ",\n"
        << "  \"reason\": \"" << json_escape(out_info.reason) << "\",\n"
        << "  \"mcap_path\": \"" << json_escape(out_info.mcap_path) << "\",\n"
        << "  \"session_id\": \"" << json_escape(session_meta_.session_id) << "\",\n"
        << "  \"model_id\": \"" << json_escape(session_meta_.model_id) << "\",\n"
        << "  \"dbw_stage\": \"" << json_escape(session_meta_.dbw_stage) << "\",\n"
        << "  \"profile\": \"" << to_string(profile_) << "\",\n"
        << "  \"t_event_ns\": " << out_info.t_event_ns << ",\n"
        << "  \"t_start_ns\": " << out_info.t_start_ns << ",\n"
        << "  \"t_end_ns\": " << out_info.t_end_ns << ",\n"
        << "  \"message_count\": " << out_info.message_count << ",\n"
        << "  \"payload_bytes\": " << payload_bytes << ",\n"
        << "  \"byte_size\": " << out_info.byte_size << ",\n"
        << "  \"tags\": [";
    for (std::size_t i = 0; i < out_info.tags.size(); ++i) {
      if (i > 0) jfs << ", ";
      jfs << "\"" << json_escape(out_info.tags[i]) << "\"";
    }
    jfs << "]\n}\n";
    jfs.flush();
    jfs.close();
  }
  return true;
}

void RingRecorder::update_triggers(
  double pre_roll_s, double post_roll_s, double ade_3s_m, double fde_2s_m, double lat_err_1s_m)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (pre_roll_s > 0.0) {
    config_.pre_roll_s = std::clamp(pre_roll_s, 1.0, 60.0);
    pre_roll_ns_ = sec_to_ns(config_.pre_roll_s);
  }
  if (post_roll_s > 0.0) {
    config_.post_roll_s = std::clamp(post_roll_s, 1.0, 60.0);
    post_roll_ns_ = sec_to_ns(config_.post_roll_s);
  }
  if (ade_3s_m > 0.0) config_.trigger_ade_3s_m = ade_3s_m;
  if (fde_2s_m > 0.0) config_.trigger_fde_2s_m = fde_2s_m;
  if (lat_err_1s_m > 0.0) config_.trigger_lat_err_1s_m = lat_err_1s_m;
  max_clip_ns_ = std::max<uint64_t>(pre_roll_ns_ + post_roll_ns_, sec_to_ns(config_.max_clip_s));
}

RecorderStatus RingRecorder::status() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  RecorderStatus st;
  st.mode = mode_;
  st.profile = profile_;
  st.disk_health = disk_health_;
  st.disk_free_bytes = last_free_bytes_;
  st.ring_segment_count = ring_.size();
  if (!ring_.empty()) {
    const uint64_t span = ring_.back().end_ns >= ring_.front().start_ns
                            ? (ring_.back().end_ns - ring_.front().start_ns)
                            : 0ULL;
    st.ring_duration_s = static_cast<double>(span) * 1e-9;
    for (const auto & seg : ring_) st.ring_bytes += seg.byte_size;
  }
  st.pending_clips = pending_clips_.size();
  st.total_messages_written = total_messages_written_;
  st.total_bytes_written = total_bytes_written_;
  st.write_rate_mb_s = write_rate_mb_s_;
  st.active_continuous_path = continuous_open_ ? active_continuous_path_ : "";
  st.flushed_clips = flushed_clips_;
  return st;
}

std::string RingRecorder::status_json(const std::vector<std::string> & subscribed_topics) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  double ring_dur_s = 0.0;
  uint64_t ring_bytes = 0;
  if (!ring_.empty()) {
    const uint64_t span = ring_.back().end_ns >= ring_.front().start_ns
                            ? (ring_.back().end_ns - ring_.front().start_ns)
                            : 0ULL;
    ring_dur_s = static_cast<double>(span) * 1e-9;
    for (const auto & seg : ring_) ring_bytes += seg.byte_size;
  }
  const double ring_fill_pct =
    (config_.ring_duration_s > 0.0)
      ? std::clamp((ring_dur_s / config_.ring_duration_s) * 100.0, 0.0, 100.0)
      : 0.0;
  const double free_gb = static_cast<double>(last_free_bytes_) / (1024.0 * 1024.0 * 1024.0);

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);
  oss << "{\"mode\":\"" << to_string(mode_) << "\""
      << ",\"profile\":\"" << to_string(profile_) << "\""
      << ",\"recording\":" << ((mode_ != RecorderMode::IDLE) ? "true" : "false")
      << ",\"disk_health\":\"" << to_string(disk_health_) << "\""
      << ",\"disk_free_gb\":" << free_gb
      << ",\"write_rate_mb_s\":" << write_rate_mb_s_
      << ",\"ring_duration_s\":" << ring_dur_s
      << ",\"ring_fill_pct\":" << ring_fill_pct
      << ",\"ring_bytes\":" << ring_bytes
      << ",\"pending_clips\":" << pending_clips_.size()
      << ",\"total_messages_written\":" << total_messages_written_
      << ",\"total_bytes_written\":" << total_bytes_written_
      << ",\"active_continuous_path\":\"" << json_escape(continuous_open_ ? active_continuous_path_ : "") << "\""
      << ",\"last_continuous_path\":\"" << json_escape(last_continuous_path_) << "\""
      << ",\"triggers\":{"
      << "\"pre_s\":" << config_.pre_roll_s
      << ",\"post_s\":" << config_.post_roll_s
      << ",\"ade_thresh_m\":" << config_.trigger_ade_3s_m
      << ",\"fde_2s_thresh_m\":" << config_.trigger_fde_2s_m
      << ",\"lat_err_1s_thresh_m\":" << config_.trigger_lat_err_1s_m
      << "},\"custom_topics\":[";
  for (std::size_t i = 0; i < custom_topics_.size(); ++i) {
    if (i > 0) oss << ",";
    oss << "\"" << json_escape(custom_topics_[i]) << "\"";
  }
  oss << "],\"subscribed_topics\":[";
  for (std::size_t i = 0; i < subscribed_topics.size(); ++i) {
    if (i > 0) oss << ",";
    oss << "\"" << json_escape(subscribed_topics[i]) << "\"";
  }
  oss << "],\"clips\":[";
  const std::size_t start = (flushed_clips_.size() > 30u) ? (flushed_clips_.size() - 30u) : 0u;
  for (std::size_t i = start; i < flushed_clips_.size(); ++i) {
    if (i > start) oss << ",";
    const auto & c = flushed_clips_[i];
    oss << "{\"seq\":" << c.seq
        << ",\"reason\":\"" << json_escape(c.reason) << "\""
        << ",\"path\":\"" << json_escape(c.mcap_path) << "\""
        << ",\"sidecar_path\":\"" << json_escape(c.sidecar_json_path) << "\""
        << ",\"message_count\":" << c.message_count
        << ",\"byte_size\":" << c.byte_size
        << ",\"t_event_ns\":" << c.t_event_ns
        << ",\"tags\":[";
    for (std::size_t j = 0; j < c.tags.size(); ++j) {
      if (j > 0) oss << ",";
      oss << "\"" << json_escape(c.tags[j]) << "\"";
    }
    oss << "]}";
  }
  oss << "]}";
  return oss.str();
}

std::vector<RecordedClipInfo> RingRecorder::flushed_clips() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return flushed_clips_;
}

std::string RingRecorder::sanitize_reason(const std::string & reason)
{
  std::string out;
  out.reserve(reason.size());
  for (char c : reason) {
    if (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-') {
      out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    } else if (c == ' ' || c == '/') {
      out.push_back('_');
    }
  }
  if (out.empty()) out = "event";
  if (out.size() > 48) out.resize(48);
  return out;
}

std::string RingRecorder::format_utc_stamp(uint64_t fallback_seq)
{
  std::time_t t = std::time(nullptr);
  std::tm utc{};
  if (::gmtime_r(&t, &utc) == nullptr) {
    return "00000000_000000_" + std::to_string(fallback_seq);
  }
  char buf[32];
  std::snprintf(
    buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
    utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec);
  return std::string(buf);
}

std::string RingRecorder::json_escape(const std::string & s)
{
  std::ostringstream oss;
  for (char c : s) {
    switch (c) {
      case '\\': oss << "\\\\"; break;
      case '"': oss << "\\\""; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      case '\t': oss << "\\t"; break;
      default: oss << c; break;
    }
  }
  return oss.str();
}

}  // namespace e2e::recorder
