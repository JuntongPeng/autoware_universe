// Copyright 2026 E2E Middleware Project.
// Licensed under the Apache License, Version 2.0.

#include "e2e_proto/e2e_proto.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#define E2E_CHECK(cond)                                                              \
  do {                                                                               \
    if (!(cond)) {                                                                   \
      std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #cond); \
      std::abort();                                                                  \
    }                                                                                \
  } while (0)

namespace
{
bool near(float a, float b, float eps = 1e-4f)
{
  return std::fabs(a - b) <= eps;
}

void test_enums_and_masks()
{
  static_assert(static_cast<uint8_t>(e2e::TransportProfile::LOCAL_SHM_IPC) == 0);
  static_assert(static_cast<uint8_t>(e2e::TransportProfile::LAN_RAW_RESIZED) == 5);
  static_assert(static_cast<uint8_t>(e2e::NavCommand::STRAIGHT) == 3);
  static_assert(static_cast<uint8_t>(e2e::DbwStage::ENGAGED) == 2);
  static_assert(static_cast<uint8_t>(e2e::SupervisorState::MRM_STOP) == 4);
  static_assert(static_cast<uint8_t>(e2e::MrmProfile::EMERGENCY) == 2);
  static_assert(e2e::ModalityMask::ALL_CAMS_6 == 0x3Fu);
  static_assert(e2e::ModalityMask::LIDAR_MAIN == (1u << 8));
  static_assert(e2e::ModalityMask::RADAR_FRONT == (1u << 12));
  static_assert(e2e::ModalityMask::IMU_DATA == (1u << 16));
  static_assert(e2e::ModalityMask::EGO_ODOM == (1u << 17));
  static_assert(e2e::ModalityMask::GNSS_GOAL == (1u << 18));
  static_assert(alignof(e2e::ObservationFrame) == 64);
}

void test_mat4f()
{
  const auto T1 = e2e::Mat4f::from_xy_yaw(10.0f, 5.0f, e2e::kPiF / 2.0f, 1.0f);
  const auto p = e2e::Mat4f::transform_point(T1, 2.0f, 0.0f, 0.0f);
  E2E_CHECK(near(p[0], 10.0f));
  E2E_CHECK(near(p[1], 7.0f));
  E2E_CHECK(near(p[2], 1.0f));
  E2E_CHECK(near(e2e::Mat4f::transform_yaw(T1, 0.25f), e2e::kPiF / 2.0f + 0.25f));

  const auto inv = e2e::Mat4f::invert_rigid(T1);
  const auto prod = e2e::Mat4f::multiply(T1, inv);
  for (size_t r = 0; r < 4; ++r) {
    for (size_t c = 0; c < 4; ++c) {
      E2E_CHECK(near(prod(r, c), r == c ? 1.0f : 0.0f));
    }
  }

  // Wrap-around SE(2) interpolation across +pi / -pi.
  const auto Ta = e2e::Mat4f::from_xy_yaw(0.0f, 0.0f, e2e::kPiF - 0.1f);
  const auto Tb = e2e::Mat4f::from_xy_yaw(4.0f, 2.0f, -e2e::kPiF + 0.1f);
  const auto Tm = e2e::Mat4f::interpolate_se2(Ta, Tb, 0.5f);
  E2E_CHECK(near(Tm(0, 3), 2.0f));
  E2E_CHECK(near(Tm(1, 3), 1.0f));
  E2E_CHECK(near(std::fabs(e2e::Mat4f::extract_yaw(Tm)), e2e::kPiF, 1e-3f));
}

void test_frame_codec()
{
  e2e::LanFramePacket pkt;
  pkt.frame_id = 42;
  pkt.capture_timestamp_ns = 1234567890123ULL;
  pkt.publish_timestamp_ns = 1234567900000ULL;
  pkt.calib_epoch = 7;
  pkt.stream_enabled_mask = e2e::ModalityMask::ALL_CAMS_6 | e2e::ModalityMask::LIDAR_MAIN;
  pkt.modality_valid_mask = e2e::ModalityMask::CAM_FRONT | e2e::ModalityMask::EGO_ODOM;
  pkt.nav_command = static_cast<uint8_t>(e2e::NavCommand::STRAIGHT);
  pkt.transport_profile = static_cast<uint8_t>(e2e::TransportProfile::LAN_NVJPEG_Q90);

  e2e::EgoStatePayload ego;
  ego.T_odom_baselink = e2e::Mat4f::from_xy_yaw(1.5f, -2.5f, 0.3f).m;
  ego.ego_twist = {8.2f, 0.0f, 0.0f, 0.0f, 0.0f, 0.12f};
  ego.ego_accel = {0.4f, -0.1f, 0.0f};
  ego.gnss_goal_odom = {100.0f, 50.0f, 0.0f};
  ego.imu_win.push_back({1000ULL, 0.01f, 0.02f, 0.03f, 0.4f, 0.5f, 9.81f});
  pkt.add_tlv(e2e::kTlvEgoState, ego.encode());

  std::vector<uint8_t> cam_bytes = {0xFF, 0xD8, 0xFF, 0xE0, 0x01, 0x02};
  pkt.add_tlv(e2e::kTlvCamBase, cam_bytes);

  auto encoded = pkt.encode();
  E2E_CHECK(e2e::wire::read_u32(encoded.data()) == e2e::kMagicFrame);

  auto decoded = e2e::LanFramePacket::decode(encoded.data(), encoded.size());
  E2E_CHECK(decoded.has_value());
  E2E_CHECK(decoded->frame_id == 42);
  E2E_CHECK(decoded->capture_timestamp_ns == 1234567890123ULL);
  E2E_CHECK(decoded->publish_timestamp_ns == 1234567900000ULL);
  E2E_CHECK(decoded->calib_epoch == 7);
  E2E_CHECK(decoded->stream_enabled_mask == pkt.stream_enabled_mask);
  E2E_CHECK(decoded->modality_valid_mask == pkt.modality_valid_mask);
  E2E_CHECK(decoded->tlvs.size() == 2);

  const auto * ego_tlv = decoded->find_tlv(e2e::kTlvEgoState);
  E2E_CHECK(ego_tlv != nullptr);
  auto decoded_ego = e2e::EgoStatePayload::decode(ego_tlv->data.data(), ego_tlv->data.size());
  E2E_CHECK(decoded_ego.has_value());
  E2E_CHECK(near(decoded_ego->ego_twist[0], 8.2f));
  E2E_CHECK(decoded_ego->imu_win.size() == 1);
  E2E_CHECK(near(decoded_ego->imu_win[0].az, 9.81f));

  const auto * cam_tlv = decoded->find_tlv(e2e::kTlvCamBase);
  E2E_CHECK(cam_tlv != nullptr && cam_tlv->data == cam_bytes);

  // Flip one bit -> CRC must fail.
  encoded[e2e::kFrameHeaderBytes + 2] ^= 0x01u;
  E2E_CHECK(!e2e::LanFramePacket::decode(encoded.data(), encoded.size()).has_value());
}

void test_traj_codec()
{
  e2e::TrajectoryResponsePacket pkt;
  pkt.capture_timestamp_ns = 987654321000ULL;
  pkt.frame_id = 101;
  pkt.session_id_hash = e2e::fnv1a_64("sess-abc");
  pkt.infer_ms = 23.5f;
  pkt.backbone_age_ms = 140.0f;
  pkt.points = {
    {0.0f, 0.0f, 0.0f, 5.0f, 0.2f, 0.0f},
    {2.5f, 0.1f, 0.04f, 5.1f, 0.1f, 0.5f},
    {5.1f, 0.3f, 0.08f, 5.2f, 0.0f, 1.0f},
  };
  auto encoded = pkt.encode();
  E2E_CHECK(e2e::wire::read_u32(encoded.data()) == e2e::kMagicTraj);

  auto decoded = e2e::TrajectoryResponsePacket::decode(encoded.data(), encoded.size());
  E2E_CHECK(decoded.has_value());
  E2E_CHECK(decoded->capture_timestamp_ns == pkt.capture_timestamp_ns);
  E2E_CHECK(decoded->frame_id == pkt.frame_id);
  E2E_CHECK(decoded->session_id_hash == pkt.session_id_hash);
  E2E_CHECK(near(decoded->infer_ms, 23.5f));
  E2E_CHECK(near(decoded->backbone_age_ms, 140.0f));
  E2E_CHECK(decoded->points.size() == 3);
  E2E_CHECK(near(decoded->points[2].x, 5.1f));
  E2E_CHECK(near(decoded->points[2].time_from_start_s, 1.0f));

  // Corrupt payload -> rejected.
  encoded[e2e::kTrajHeaderBytes + 1] ^= 0x80u;
  E2E_CHECK(!e2e::TrajectoryResponsePacket::decode(encoded.data(), encoded.size()).has_value());
}

void test_lease_codec()
{
  e2e::LeasePacket ping;
  ping.is_ack = 0;
  ping.seq = 17;
  ping.host_monotonic_ns = 555666777888ULL;
  ping.lease_ttl_ms = 300;
  ping.session_id_hash = e2e::fnv1a_64("sess-lease");
  auto encoded = ping.encode();
  E2E_CHECK(encoded.size() == e2e::kLeasePacketBytes);
  E2E_CHECK(e2e::wire::read_u32(encoded.data()) == e2e::kMagicLease);

  auto decoded = e2e::LeasePacket::decode(encoded.data(), encoded.size());
  E2E_CHECK(decoded.has_value());
  E2E_CHECK(decoded->is_ack == 0);
  E2E_CHECK(decoded->seq == 17);
  E2E_CHECK(decoded->host_monotonic_ns == 555666777888ULL);
  E2E_CHECK(decoded->lease_ttl_ms == 300);
  E2E_CHECK(decoded->session_id_hash == ping.session_id_hash);

  // Truncated / bad CRC rejected.
  E2E_CHECK(!e2e::LeasePacket::decode(encoded.data(), encoded.size() - 1).has_value());
  encoded[10] ^= 0x04u;
  E2E_CHECK(!e2e::LeasePacket::decode(encoded.data(), encoded.size()).has_value());
}
}  // namespace

int main()
{
  test_enums_and_masks();
  test_mat4f();
  test_frame_codec();
  test_traj_codec();
  test_lease_codec();
  std::printf("test_proto PASSED\n");
  return 0;
}
