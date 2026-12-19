#include "e2e_sensor_hub/local_odom_integrator.hpp"
#include "e2e_sensor_hub/sensor_hub.hpp"
#include "e2e_sensor_hub/shm_ring.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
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
constexpr uint64_t kMs = 1000000ULL;
constexpr uint64_t kSec = 1000000000ULL;

bool near(double a, double b, double eps)
{
  return std::abs(a - b) <= eps;
}

void test_local_odom_standstill_bias_and_dead_reckoning()
{
  e2e::sensor_hub::OdomIntegratorConfig cfg;
  cfg.use_se3 = false;
  cfg.standstill_vel_mps = 0.01;
  cfg.standstill_duration_s = 2.0;
  cfg.bias_ema_alpha = 0.1;

  e2e::sensor_hub::LocalOdomIntegrator odom(cfg);
  odom.reset(0.0, 0.0, 0.0, 0.0, 10 * kSec);

  // Feed 3.0s @ 100 Hz standstill with constant gyro bias +0.02 rad/s (no pose_ndt!).
  const double true_bias_z = 0.02;
  for (int i = 1; i <= 300; ++i) {
    const uint64_t t = 10 * kSec + static_cast<uint64_t>(i) * 10 * kMs;
    E2E_CHECK(odom.update_wheel_velocity(t, 0.0));
    E2E_CHECK(odom.update_imu(t, 0.0, 0.0, true_bias_z, 0.0, 0.0, 9.81));
  }
  E2E_CHECK(odom.is_standstill());
  E2E_CHECK(odom.bias_update_count() >= 90);
  E2E_CHECK(near(odom.gyro_bias()[2], true_bias_z, 0.002));
  // Standstill must hold pose rigid at origin.
  const auto st0 = odom.latest_sample();
  E2E_CHECK(near(st0.x, 0.0, 1e-6) && near(st0.y, 0.0, 1e-6) && near(st0.yaw, 0.0, 1e-6));

  // Drive straight forward at 10 m/s for 1.0s with biased gyro -> estimated yaw ~ 0, x ~ 10 m.
  for (int i = 1; i <= 200; ++i) {
    const uint64_t t = 13 * kSec + static_cast<uint64_t>(i) * 5 * kMs;  // 200 Hz
    E2E_CHECK(odom.update_wheel_velocity(t, 10.0));
    E2E_CHECK(odom.update_imu(t, 0.0, 0.0, true_bias_z, 0.0, 0.0, 9.81));
  }
  E2E_CHECK(!odom.is_standstill());
  const auto st1 = odom.latest_sample();
  E2E_CHECK(near(st1.x, 10.0, 0.15));
  E2E_CHECK(near(st1.y, 0.0, 0.15));
  E2E_CHECK(near(st1.yaw, 0.0, 0.01));

  // Verify 200 Hz interpolation at midpoint t = 13.5025 s (x ~ 5.025 m).
  e2e::sensor_hub::OdomSample mid;
  E2E_CHECK(odom.lookup_pose(13 * kSec + 502500000ULL, mid));
  E2E_CHECK(near(mid.x, 5.025, 0.1));

  // Verify out-of-bounds lookup returns false.
  E2E_CHECK(!odom.lookup_pose(1 * kSec, mid));
  std::cout << "[PASS] test_local_odom_standstill_bias_and_dead_reckoning\n";
}

void test_sensor_hub_anchor_fallback_and_validity_mask()
{
  e2e::sensor_hub::LocalOdomIntegrator odom;
  odom.reset(1.0, 2.0, 0.0, 0.0, 100 * kSec);
  odom.update_wheel_velocity(100 * kSec + 10 * kMs, 8.0);
  odom.update_imu(100 * kSec + 10 * kMs, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81);

  e2e::sensor_hub::SensorHubConfig cfg;
  cfg.anchor_mode = e2e::sensor_hub::AnchorMode::AUTO;
  cfg.initial_enabled_mask =
    e2e::ModalityMask::CAM_FRONT | e2e::ModalityMask::CAM_BACK |
    e2e::ModalityMask::LIDAR_MAIN | e2e::ModalityMask::RADAR_FRONT |
    e2e::ModalityMask::IMU_DATA | e2e::ModalityMask::EGO_ODOM |
    e2e::ModalityMask::GNSS_GOAL;

  e2e::sensor_hub::SensorHubCore hub(cfg, &odom, nullptr);
  E2E_CHECK(hub.active_anchor_bit() == e2e::ModalityMask::LIDAR_MAIN);

  // Disable LIDAR_MAIN -> anchor automatically falls back to CAM_FRONT.
  hub.set_stream_enabled(e2e::ModalityMask::LIDAR_MAIN, false);
  E2E_CHECK(hub.active_anchor_bit() == e2e::ModalityMask::CAM_FRONT);

  // Disable CAM_FRONT -> anchor automatically falls back to FIXED_TIMER (0).
  hub.set_stream_enabled(e2e::ModalityMask::CAM_FRONT, false);
  E2E_CHECK(hub.active_anchor_bit() == 0u);

  // Re-enable all and test soft sync + explicit missing/stale masking (NO black fake frames).
  hub.set_stream_enabled_mask(cfg.initial_enabled_mask);
  const uint64_t t_anchor = 100 * kSec + 10 * kMs;

  e2e::sensor_hub::CameraInput cam_f;
  cam_f.cam_idx = 0;
  cam_f.stamp_ns = t_anchor - 5 * kMs;
  cam_f.width = 1600;
  cam_f.height = 900;
  cam_f.enc = 1;
  cam_f.bytes = {0xFF, 0xD8, 0xFF, 0xD9};  // JPEG stub marker
  hub.push_camera(cam_f, t_anchor);

  // CAM_BACK deliberately stale (200 ms old > 50 ms tol).
  e2e::sensor_hub::CameraInput cam_b;
  cam_b.cam_idx = 1;
  cam_b.stamp_ns = t_anchor - 200 * kMs;
  cam_b.width = 1600;
  cam_b.height = 900;
  cam_b.enc = 1;
  cam_b.bytes = {1, 2, 3};
  hub.push_camera(cam_b, t_anchor);

  // Push IMU sample within [t_anchor - 100 ms, t_anchor].
  e2e::ObservationFrame::ImuSample imu;
  imu.stamp_ns = t_anchor - 2 * kMs;
  imu.gz = 0.05f;
  imu.az = 9.81f;
  hub.push_imu(imu, t_anchor);

  // Push Radar within ±40 ms.
  e2e::sensor_hub::RadarInput rad;
  rad.radar_idx = 0;
  rad.stamp_ns = t_anchor + 20 * kMs;
  rad.returns.push_back({15.0f, 0.2f, 0.0f, -3.5f, 12.0f, 1u});
  hub.push_radar(rad, t_anchor);

  // Push LiDAR PointXYZIRCAEDT (32B): 2 points inside ROI, 1 outside ROI.
  std::vector<e2e::sensor_hub::PointXYZIRCAEDT> pts(3);
  pts[0] = {10.0f, 2.0f, 0.5f, 80, 1, 12, 0.0f, 0.0f, 10.2f, 100};
  pts[1] = {45.0f, -5.0f, 1.0f, 120, 1, 30, 0.0f, 0.0f, 45.3f, 200};
  pts[2] = {120.0f, 0.0f, 0.5f, 50, 1, 5, 0.0f, 0.0f, 120.0f, 300};  // outside max_x=80
  e2e::sensor_hub::LidarInput lid;
  lid.lidar_idx = 0;
  lid.stamp_ns = t_anchor;
  lid.point_format = e2e::sensor_hub::PointFormat::XYZIRCAEDT_32B;
  lid.raw_points.resize(pts.size() * sizeof(e2e::sensor_hub::PointXYZIRCAEDT));
  std::memcpy(lid.raw_points.data(), pts.data(), lid.raw_points.size());
  hub.push_lidar(lid, t_anchor);

  hub.set_calib_table(7u, {0xCA, 0xFE, 0xBA, 0xBE});
  hub.set_nav_command(e2e::NavCommand::STRAIGHT);

  e2e::ObservationFrame frame;
  e2e::LanFramePacket lan_pkt;
  E2E_CHECK(hub.build_frame(t_anchor, t_anchor + 3 * kMs, frame, &lan_pkt));

  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::CAM_FRONT) != 0u);
  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::CAM_BACK) == 0u);
  E2E_CHECK(frame.cams[1].age_ms == std::numeric_limits<uint16_t>::max());
  E2E_CHECK(frame.cams[1].byte_len == 0u);
  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::LIDAR_MAIN) != 0u);
  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::RADAR_FRONT) != 0u);
  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::IMU_DATA) != 0u);
  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::EGO_ODOM) != 0u);
  E2E_CHECK((frame.modality_valid_mask & e2e::ModalityMask::GNSS_GOAL) == 0u);
  E2E_CHECK(frame.imu_count == 1);
  E2E_CHECK(frame.cams[0].age_ms == 5u);
  E2E_CHECK(frame.radars[0].age_ms == 20u);

  // Verify LanFramePacket encode -> decode + CRC32 + LiDAR ROI zlib roundtrip.
  const auto wire_bytes = lan_pkt.encode();
  const auto decoded = e2e::LanFramePacket::decode(wire_bytes.data(), wire_bytes.size());
  E2E_CHECK(decoded.has_value());
  E2E_CHECK(decoded->capture_timestamp_ns == t_anchor);
  E2E_CHECK(decoded->calib_epoch == 7u);
  E2E_CHECK(decoded->find_tlv(e2e::kTlvEgoState) != nullptr);
  E2E_CHECK(decoded->find_tlv(e2e::kTlvCalibTable) != nullptr);
  E2E_CHECK(decoded->find_tlv(e2e::kTlvCamBase + 0) != nullptr);
  E2E_CHECK(decoded->find_tlv(e2e::kTlvCamBase + 1) == nullptr);  // stale cam omitted
  E2E_CHECK(decoded->find_tlv(e2e::kTlvRadarBase + 0) != nullptr);

  const auto * lid_tlv = decoded->find_tlv(e2e::kTlvLidarBase + 0);
  E2E_CHECK(lid_tlv != nullptr);
  e2e::sensor_hub::CompressedLidarPayload c_lid;
  E2E_CHECK(e2e::sensor_hub::CompressedLidarPayload::decode_tlv(
    lid_tlv->data.data(), lid_tlv->data.size(), c_lid));
  std::vector<e2e::sensor_hub::PointXYZIRC> out_pts;
  E2E_CHECK(e2e::sensor_hub::SensorHubCore::decompress_lidar_roi(c_lid, out_pts));
  E2E_CHECK(out_pts.size() == 2u);
  E2E_CHECK(near(out_pts[0].x, 10.0, 1e-4) && out_pts[0].intensity == 80);
  E2E_CHECK(near(out_pts[1].x, 45.0, 1e-4) && out_pts[1].channel == 30);

  // Verify clock normalization aligns UNIX_EPOCH sensor stamp to Host CLOCK_MONOTONIC.
  const uint64_t unix_t = 1766170000ULL * kSec;
  const uint64_t host_t = 500ULL * kSec;
  const uint64_t norm0 = hub.normalize_timestamp_ns(
    0u, unix_t, host_t, e2e::sensor_hub::ClockDomain::UNIX_EPOCH);
  E2E_CHECK(norm0 == host_t);
  const uint64_t norm1 = hub.normalize_timestamp_ns(
    0u, unix_t + 100 * kMs, host_t + 102 * kMs, e2e::sensor_hub::ClockDomain::UNIX_EPOCH);
  E2E_CHECK(near(static_cast<double>(norm1), static_cast<double>(host_t + 100 * kMs), 2.0 * kMs));

  std::cout << "[PASS] test_sensor_hub_anchor_fallback_and_validity_mask\n";
}

void test_shm_ring_spmc_and_lease_expiration()
{
  const std::string name = "/e2e_test_obs_ring_" + std::to_string(::getpid());
  e2e::sensor_hub::ShmObservationRing::unlink_segment(name);

  e2e::sensor_hub::ShmObservationRing writer;
  e2e::sensor_hub::ShmRingOptions wopts;
  wopts.shm_name = name;
  wopts.create = true;
  wopts.unlink_on_close = true;
  wopts.default_lease_ttl_ns = 100 * kMs;
  std::string err;
  E2E_CHECK(writer.open(wopts, &err));

  e2e::sensor_hub::ShmObservationRing reader;
  e2e::sensor_hub::ShmRingOptions ropts;
  ropts.shm_name = name;
  ropts.create = false;
  ropts.unlink_on_close = false;
  E2E_CHECK(reader.open(ropts, &err));

  e2e::ObservationFrame f;
  f.frame_id = 42;
  f.capture_timestamp_ns = 1000 * kMs;
  uint64_t seq = 0;
  E2E_CHECK(writer.publish(f, 1000 * kMs, &seq));
  E2E_CHECK(seq == 1);

  // Hold 8 unexpired leases across all 8 slots -> 9th publish must fail cleanly (not overwrite!).
  std::vector<e2e::sensor_hub::ShmReadGuard> guards;
  guards.push_back(reader.acquire_seq(1, 1000 * kMs, 100 * kMs));
  E2E_CHECK(static_cast<bool>(guards.back()));
  for (uint64_t i = 2; i <= 8; ++i) {
    f.frame_id = i;
    E2E_CHECK(writer.publish(f, 1000 * kMs, &seq));
    guards.push_back(reader.acquire_seq(seq, 1000 * kMs, 100 * kMs));
    E2E_CHECK(static_cast<bool>(guards.back()));
  }
  f.frame_id = 999;
  E2E_CHECK(!writer.publish(f, 1050 * kMs, &seq));  // all 8 leases unexpired!
  E2E_CHECK(writer.dropped_write_count() == 1);

  // Once leases expire (now = 1200 ms > 1100 ms), writer reclaims slot and succeeds.
  E2E_CHECK(writer.publish(f, 1200 * kMs, &seq));
  E2E_CHECK(seq == 9);
  for (auto & g : guards) g.release();

  auto latest = reader.acquire_latest(1200 * kMs);
  E2E_CHECK(static_cast<bool>(latest));
  E2E_CHECK(latest->frame_id == 999);
  latest.release();

  // Quick concurrent writer/reader sanity test (check zero torn reads).
  std::atomic<bool> stop{false};
  std::thread pub_th([&]() {
    for (uint64_t k = 1001; k <= 1500; ++k) {
      e2e::ObservationFrame fr;
      fr.frame_id = k;
      fr.capture_timestamp_ns = k * 1000ULL;
      writer.publish(fr, 2000 * kMs + k * 1000ULL);
    }
    stop.store(true, std::memory_order_release);
  });
  uint64_t reads = 0;
  uint64_t saw_concurrent = 0;
  while (!stop.load(std::memory_order_acquire) || saw_concurrent == 0) {
    auto g = reader.acquire_latest(2000 * kMs, 10 * kMs);
    if (g) {
      if (g->frame_id >= 1001) {
        E2E_CHECK(g->frame_id <= 1500);
        E2E_CHECK(g->capture_timestamp_ns == g->frame_id * 1000ULL);
        ++saw_concurrent;
      } else {
        E2E_CHECK(g->frame_id == 999 || (g->frame_id >= 1 && g->frame_id <= 8));
      }
      ++reads;
    }
  }
  pub_th.join();
  E2E_CHECK(reads > 0 && saw_concurrent > 0);

  reader.close();
  writer.close();
  std::cout << "[PASS] test_shm_ring_spmc_and_lease_expiration\n";
}

}  // namespace

int main()
{
  test_local_odom_standstill_bias_and_dead_reckoning();
  test_sensor_hub_anchor_fallback_and_validity_mask();
  test_shm_ring_spmc_and_lease_expiration();
  std::cout << "ALL e2e_sensor_hub tests passed!\n";
  return 0;
}
