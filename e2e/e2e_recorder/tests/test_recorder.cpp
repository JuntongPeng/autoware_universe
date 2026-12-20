#include "e2e_recorder/mcap_lite_writer.hpp"
#include "e2e_recorder/ring_recorder.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#define E2E_CHECK(cond)                                                                          \
  do {                                                                                           \
    if (!(cond)) {                                                                               \
      std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << ": " #cond "\n";                  \
      std::exit(1);                                                                              \
    }                                                                                            \
  } while (0)

namespace
{

constexpr uint64_t kNs = 1000000000ULL;
constexpr uint64_t kGiB = 1024ULL * 1024ULL * 1024ULL;

void test_mcap_lite_writer_roundtrip()
{
  const std::string path = "/tmp/test_e2e_mcap_roundtrip.mcap";
  std::filesystem::remove(path);

  e2e::recorder::McapLiteWriter writer;
  std::string err;
  E2E_CHECK(writer.open(path, "ros2", "e2e_mcap_lite/test", &err));

  const std::vector<uint8_t> schema_bytes = {'m', 's', 'g', 'd', 'e', 'f'};
  const uint16_t s1 = writer.register_schema("e2e/Trajectory", "ros2msg", schema_bytes);
  const uint16_t c1 = writer.register_channel(s1, "/e2e/validated_trajectory", "cdr");
  const uint16_t c2 = writer.register_channel(s1, "/e2e/shadow/metrics", "json");
  E2E_CHECK(s1 == 1 && c1 == 1 && c2 == 2);

  e2e::recorder::ShadowSessionMetadata meta;
  meta.session_id = "sess_001";
  meta.model_id = "vad_carla_tiny_v1";
  meta.dbw_stage = "STANDBY";
  E2E_CHECK(writer.write_metadata("e2e.shadow_session.v1", meta.to_map()));

  const std::vector<uint8_t> payload = {1, 2, 3, 4, 5, 6, 7, 8};
  for (uint32_t i = 0; i < 5; ++i) {
    E2E_CHECK(writer.write_message(c1, i, (10 + i) * kNs, (10 + i) * kNs, payload.data(), payload.size()));
    E2E_CHECK(writer.write_message(c2, i, (10 + i) * kNs, (10 + i) * kNs, payload.data(), payload.size()));
  }
  E2E_CHECK(writer.close(true, &err));

  const auto summary = e2e::recorder::McapLiteWriter::validate_file(path);
  E2E_CHECK(summary.valid);
  E2E_CHECK(summary.profile == "ros2");
  E2E_CHECK(summary.library == "e2e_mcap_lite/test");
  E2E_CHECK(summary.message_count == 10);
  E2E_CHECK(summary.schema_count == 1);
  E2E_CHECK(summary.channel_count == 2);
  E2E_CHECK(summary.metadata_count == 1);
  E2E_CHECK(summary.has_shadow_session_metadata);
  E2E_CHECK(summary.shadow_session_metadata.at("session_id") == "sess_001");
  E2E_CHECK(summary.shadow_session_metadata.at("model_id") == "vad_carla_tiny_v1");
  E2E_CHECK(summary.data_section_crc == summary.computed_data_crc);
  E2E_CHECK(summary.summary_crc == summary.computed_summary_crc);
  E2E_CHECK(summary.message_start_time == 10 * kNs);
  E2E_CHECK(summary.message_end_time == 14 * kNs);

  std::filesystem::remove(path);
  std::cout << "[PASS] test_mcap_lite_writer_roundtrip\n";
}

void test_ring_buffer_pre_post_roll_and_eviction()
{
  const std::string bag_dir = "/tmp/test_e2e_ring_bags";
  std::filesystem::remove_all(bag_dir);

  e2e::recorder::RecorderConfig cfg;
  cfg.bag_dir = bag_dir;
  cfg.ring_duration_s = 30.0;
  cfg.segment_duration_s = 1.0;
  cfg.pre_roll_s = 15.0;
  cfg.post_roll_s = 10.0;
  cfg.max_clip_s = 60.0;
  cfg.free_bytes_provider = [](const std::string &) { return 100ULL * kGiB; };

  e2e::recorder::RingRecorder rec(cfg);
  e2e::recorder::ShadowSessionMetadata meta;
  meta.session_id = "ring_test";
  meta.model_id = "vad_carla_tiny_v1";
  meta.dbw_stage = "STANDBY";

  std::string err;
  E2E_CHECK(rec.start(
    e2e::recorder::RecorderMode::SHADOW_RING,
    e2e::recorder::RecorderProfile::MINIMAL_SHADOW, meta, 100 * kNs, &err));

  const std::vector<uint8_t> data = {0xAA, 0xBB, 0xCC, 0xDD};
  // Push 50 seconds (t = 100..149s) at 1 Hz; ring should evict < 120s (keep ~30s).
  for (uint64_t t = 100; t < 150; ++t) {
    E2E_CHECK(rec.push_message("/e2e/validated_trajectory", t * kNs, t * kNs, data.data(), data.size()));
    // Profile filter must block debug_raw-only topic in minimal_shadow.
    E2E_CHECK(!rec.push_message("/sensing/lidar/top/pointcloud_raw_ex", t * kNs, t * kNs, data.data(), data.size()));
  }
  const auto st_before = rec.status();
  E2E_CHECK(st_before.ring_segment_count <= 32);

  // Trigger at t_event = 149s -> expects [134s, 159s].
  E2E_CHECK(rec.trigger_event("bookmark", 149 * kNs, {"ui", "corner"}));
  E2E_CHECK(rec.status().pending_clips == 1);

  // Feed post-roll up to 165s; clip must flush after t >= 159s and contain [134s, 159s] = 26 msgs.
  for (uint64_t t = 150; t <= 165; ++t) {
    E2E_CHECK(rec.push_message("/e2e/validated_trajectory", t * kNs, t * kNs, data.data(), data.size()));
    auto flushed = rec.tick(t * kNs);
    if (t < 159) {
      E2E_CHECK(flushed.empty());
    } else if (t == 159) {
      E2E_CHECK(flushed.size() == 1);
      const auto & clip = flushed[0];
      E2E_CHECK(clip.t_start_ns == 134 * kNs);
      E2E_CHECK(clip.t_end_ns == 159 * kNs);
      E2E_CHECK(clip.message_count == 26);

      const auto val = e2e::recorder::McapLiteWriter::validate_file(clip.mcap_path);
      E2E_CHECK(val.valid);
      E2E_CHECK(val.has_shadow_session_metadata);
      E2E_CHECK(val.shadow_session_metadata.at("clip_reason") == "bookmark");
      E2E_CHECK(std::filesystem::exists(clip.sidecar_json_path));
    }
  }

  E2E_CHECK(rec.stop(&err));
  std::filesystem::remove_all(bag_dir);
  std::cout << "[PASS] test_ring_buffer_pre_post_roll_and_eviction\n";
}

void test_overlapping_trigger_coalescing_cap()
{
  const std::string bag_dir = "/tmp/test_e2e_coalesce_bags";
  std::filesystem::remove_all(bag_dir);

  e2e::recorder::RecorderConfig cfg;
  cfg.bag_dir = bag_dir;
  cfg.free_bytes_provider = [](const std::string &) { return 100ULL * kGiB; };

  e2e::recorder::RingRecorder rec(cfg);
  e2e::recorder::ShadowSessionMetadata meta;
  meta.session_id = "coalesce";
  E2E_CHECK(rec.start(
    e2e::recorder::RecorderMode::SHADOW_RING,
    e2e::recorder::RecorderProfile::TRAINING_FULL, meta, 200 * kNs));

  const std::vector<uint8_t> data = {1, 2, 3};
  // Push frames from 200s to 270s, triggering overlapping windows -> coalesces into single clip capped at 60s.
  E2E_CHECK(rec.push_message("/sensing/imu/imu_data", 200 * kNs, 200 * kNs, data.data(), data.size()));
  E2E_CHECK(rec.trigger_event("first", 215 * kNs, {"t1"}));   // [200, 225], hard_cap = 260
  E2E_CHECK(rec.trigger_event("second", 223 * kNs, {"t2"}));  // t_start=208 <= 225 -> extends to 233
  E2E_CHECK(rec.trigger_event("third", 245 * kNs, {"t3"}));   // t_start=230 <= 233 -> extends to 255
  E2E_CHECK(rec.trigger_event("fourth", 265 * kNs, {"t4"}));  // t_start=250 <= 255 -> clamped to 260!
  // Check status has only 1 pending clip (coalesced).
  E2E_CHECK(rec.status().pending_clips == 1);

  for (uint64_t t = 201; t <= 261; ++t) {
    rec.push_message("/sensing/imu/imu_data", t * kNs, t * kNs, data.data(), data.size());
  }
  auto flushed = rec.tick(260 * kNs);
  E2E_CHECK(flushed.size() == 1);
  E2E_CHECK(flushed[0].t_end_ns - flushed[0].t_start_ns <= 60 * kNs);
  E2E_CHECK(flushed[0].tags.size() == 4);

  std::filesystem::remove_all(bag_dir);
  std::cout << "[PASS] test_overlapping_trigger_coalescing_cap\n";
}

void test_shadow_divergence_trigger_and_disk_guard()
{
  const std::string bag_dir = "/tmp/test_e2e_guard_bags";
  std::filesystem::remove_all(bag_dir);

  uint64_t free_bytes = 60ULL * kGiB;
  e2e::recorder::RecorderConfig cfg;
  cfg.bag_dir = bag_dir;
  cfg.free_bytes_provider = [&free_bytes](const std::string &) { return free_bytes; };

  e2e::recorder::RingRecorder rec(cfg);
  e2e::recorder::ShadowSessionMetadata meta;
  meta.session_id = "guard_test";
  E2E_CHECK(rec.start(
    e2e::recorder::RecorderMode::SHADOW_CONTINUOUS,
    e2e::recorder::RecorderProfile::DEBUG_RAW, meta, 50 * kNs));

  E2E_CHECK(rec.check_disk_health() == e2e::recorder::DiskHealth::OK);

  // Standstill must skip divergence trigger.
  E2E_CHECK(!rec.check_shadow_divergence(5.0, 5.0, 2.0, 0.1, 51 * kNs));
  // Moving + breach needs sustained 0.5s.
  E2E_CHECK(!rec.check_shadow_divergence(0.5, 2.0, 0.1, 5.0, 52 * kNs));
  E2E_CHECK(rec.check_shadow_divergence(0.5, 2.0, 0.1, 5.0, 52 * kNs + 600000000ULL));
  // Cooldown suppresses immediate re-trigger.
  E2E_CHECK(!rec.check_shadow_divergence(0.5, 2.0, 0.1, 5.0, 53 * kNs));

  // Disk guard: < 50 GB -> WARN_LOW
  free_bytes = 45ULL * kGiB;
  E2E_CHECK(rec.check_disk_health() == e2e::recorder::DiskHealth::WARN_LOW);

  // Disk guard: < 20 GB -> DOWNGRADE_ONLY (switches continuous DEBUG_RAW -> SHADOW_RING MINIMAL_SHADOW)
  free_bytes = 18ULL * kGiB;
  rec.tick(54 * kNs);
  E2E_CHECK(rec.status().disk_health == e2e::recorder::DiskHealth::DOWNGRADE_ONLY);
  E2E_CHECK(rec.status().mode == e2e::recorder::RecorderMode::SHADOW_RING);
  E2E_CHECK(rec.status().profile == e2e::recorder::RecorderProfile::MINIMAL_SHADOW);

  // Disk guard: < 15 GB -> HARD_STOP (switches to IDLE)
  free_bytes = 14ULL * kGiB;
  rec.tick(55 * kNs);
  E2E_CHECK(rec.status().disk_health == e2e::recorder::DiskHealth::HARD_STOP);
  E2E_CHECK(rec.status().mode == e2e::recorder::RecorderMode::IDLE);

  // Verify start() rejects when below hard_stop.
  std::string err;
  E2E_CHECK(!rec.start(
    e2e::recorder::RecorderMode::MANUAL,
    e2e::recorder::RecorderProfile::MINIMAL_SHADOW, meta, 56 * kNs, &err));

  // Verify MANUAL mode writes a valid continuous MCAP when disk recovers.
  free_bytes = 80ULL * kGiB;
  E2E_CHECK(rec.start(
    e2e::recorder::RecorderMode::MANUAL,
    e2e::recorder::RecorderProfile::MINIMAL_SHADOW, meta, 60 * kNs, &err));
  const std::vector<uint8_t> payload = {9, 8, 7};
  E2E_CHECK(rec.push_message("/control/command/control_cmd", 61 * kNs, 61 * kNs, payload.data(), payload.size()));
  const std::string manual_path = rec.status().active_continuous_path;
  E2E_CHECK(!manual_path.empty());
  E2E_CHECK(rec.stop(&err));
  const auto val = e2e::recorder::McapLiteWriter::validate_file(manual_path);
  E2E_CHECK(val.valid && val.message_count == 1);

  std::filesystem::remove_all(bag_dir);
  std::cout << "[PASS] test_shadow_divergence_trigger_and_disk_guard\n";
}

void test_extra_topics_triggers_and_status_json()
{
  const std::string bag_dir = "/tmp/test_e2e_extra_bags";
  std::filesystem::remove_all(bag_dir);

  e2e::recorder::RecorderConfig cfg;
  cfg.bag_dir = bag_dir;
  cfg.extra_topics = {"/custom/debug_topic"};
  cfg.free_bytes_provider = [](const std::string &) { return 80ULL * kGiB; };

  e2e::recorder::RingRecorder rec(cfg);
  e2e::recorder::ShadowSessionMetadata meta;
  meta.session_id = "extra_test";
  std::string err;
  E2E_CHECK(rec.start(
    e2e::recorder::RecorderMode::SHADOW_RING,
    e2e::recorder::RecorderProfile::TRAINING_FULL, meta, 10 * kNs, &err));

  const std::vector<uint8_t> data = {1, 2, 3};
  // Custom extra topic allowed
  E2E_CHECK(rec.push_message("/custom/debug_topic", 10 * kNs, 10 * kNs, data.data(), data.size()));
  // Real sensor hub / Autoware topics allowed in TRAINING_FULL
  E2E_CHECK(rec.push_message("/sensing/lidar/top/pointcloud_before_sync", 10 * kNs, 10 * kNs, data.data(), data.size()));
  E2E_CHECK(rec.push_message("/sensing/radar/front_center/tracks", 10 * kNs, 10 * kNs, data.data(), data.size()));
  E2E_CHECK(rec.push_message("/sensing/camera/CAM_FRONT/image_raw/compressed", 10 * kNs, 10 * kNs, data.data(), data.size()));
  // debug_raw-only topic still rejected in TRAINING_FULL
  E2E_CHECK(!rec.push_message("/sensing/lidar/top/pointcloud_raw_ex", 10 * kNs, 10 * kNs, data.data(), data.size()));

  rec.update_triggers(8.0, 5.0, 1.2, 2.0, 0.7);
  const std::string js = rec.status_json({"/custom/debug_topic"});
  E2E_CHECK(js.find("\"mode\":\"SHADOW_RING\"") != std::string::npos);
  E2E_CHECK(js.find("\"profile\":\"training_full\"") != std::string::npos);
  E2E_CHECK(js.find("\"recording\":true") != std::string::npos);
  E2E_CHECK(js.find("\"pre_s\":8.00") != std::string::npos);
  E2E_CHECK(js.find("\"/custom/debug_topic\"") != std::string::npos);

  // Custom topic allowlist overrides profile topics when non-empty.
  rec.set_custom_topics({"/camera0/image_raw", "/pacmod/steering_rpt"});
  E2E_CHECK(rec.push_message("/camera0/image_raw", 11 * kNs, 11 * kNs, data.data(), data.size()));
  E2E_CHECK(rec.push_message("/pacmod/steering_rpt", 11 * kNs, 11 * kNs, data.data(), data.size()));
  E2E_CHECK(rec.push_message("/e2e/bookmarks", 11 * kNs, 11 * kNs, data.data(), data.size()));
  E2E_CHECK(!rec.push_message("/velodyne_points", 11 * kNs, 11 * kNs, data.data(), data.size()));
  const std::string js_custom = rec.status_json({"/camera0/image_raw", "/pacmod/steering_rpt"});
  E2E_CHECK(js_custom.find("\"custom_topics\":[\"/camera0/image_raw\",\"/pacmod/steering_rpt\"]") != std::string::npos);

  // Clearing custom topics restores profile filtering.
  rec.set_custom_topics({});
  E2E_CHECK(rec.push_message("/velodyne_points", 12 * kNs, 12 * kNs, data.data(), data.size()));

  E2E_CHECK(rec.stop(&err));
  std::filesystem::remove_all(bag_dir);
  std::cout << "[PASS] test_extra_topics_triggers_and_status_json\n";
}

}  // namespace

int main()
{
  test_mcap_lite_writer_roundtrip();
  test_ring_buffer_pre_post_roll_and_eviction();
  test_overlapping_trigger_coalescing_cap();
  test_shadow_divergence_trigger_and_disk_guard();
  test_extra_topics_triggers_and_status_json();
  std::cout << "ALL e2e_recorder tests passed!\n";
  return 0;
}
