// Copyright 2026 E2E Middleware Project.
// Licensed under the Apache License, Version 2.0.

#include "e2e_runtime_bridge/runtime_bridge.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#define E2E_CHECK(cond)                                                              \
  do {                                                                               \
    if (!(cond)) {                                                                   \
      std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #cond); \
      std::abort();                                                                  \
    }                                                                                \
  } while (0)

namespace
{
bool near(float a, float b, float eps = 1e-2f)
{
  return std::fabs(a - b) <= eps;
}

void test_transform_and_vad_bug_fix()
{
  e2e::bridge::RuntimeBridgeCore core;
  const uint64_t t0 = 1'000'000'000ULL;
  // Record ego driving straight along +X at 10 m/s from x=0 to x=20 over 2 s @ 100 Hz.
  for (int i = 0; i <= 200; ++i) {
    const uint64_t t = t0 + static_cast<uint64_t>(i) * 10'000'000ULL;
    const float x = static_cast<float>(i) * 0.1f;
    core.record_ego_pose(t, e2e::Mat4f::from_xy_yaw(x, 0.0f, 0.0f), 10.0f);
  }

  // Simulate delayed response captured at t=0.5s (x=5.0m, yaw=0), received at t=0.72s (220ms lag).
  // Omit HAS_YAW and HAS_VX to verify derivation AND VAD t=0 velocity fix (actual 10.0, not 2.5!).
  e2e::TrajectoryResponsePacket resp;
  resp.capture_timestamp_ns = t0 + 500'000'000ULL;
  resp.frame_id = 7;
  resp.infer_ms = 65.0f;
  resp.flags = e2e::TrajFlags::OK;  // No HAS_YAW, HAS_VX, HAS_AX
  resp.points = {
    {5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f},
    {10.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f},
    {15.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.5f},
  };

  auto out = core.transform_response(resp, t0 + 720'000'000ULL, false);
  E2E_CHECK(out.has_value());
  E2E_CHECK(std::string_view(out->trajectory.frame_id_str) == "odom");
  E2E_CHECK(out->trajectory.capture_timestamp_ns == resp.capture_timestamp_ns);
  E2E_CHECK(out->trajectory.points.size() == 4);  // prepended t=0 + 3 pts
  // t=0 anchored at capture pose (5.0, 0.0) with actual ego speed 10.0 m/s!
  E2E_CHECK(near(out->trajectory.points[0].x, 5.0f));
  E2E_CHECK(near(out->trajectory.points[0].y, 0.0f));
  E2E_CHECK(near(out->trajectory.points[0].vx, 10.0f));
  // t=1.0s local x=10 -> odom x=15, derived yaw=0, vx=10 m/s.
  E2E_CHECK(near(out->trajectory.points[2].x, 15.0f));
  E2E_CHECK(near(out->trajectory.points[2].yaw, 0.0f));
  E2E_CHECK(near(out->trajectory.points[2].vx, 10.0f));
  E2E_CHECK(near(out->metrics.e2e_age_ms, 220.0f, 1.0f));

  // Standstill heading jitter test (points < 0.05m apart should hold ego yaw).
  e2e::TrajectoryResponsePacket still_resp;
  still_resp.capture_timestamp_ns = t0 + 500'000'000ULL;
  still_resp.flags = e2e::TrajFlags::OK;
  still_resp.points = {
    {0.01f, 0.01f, 0.0f, 0.0f, 0.0f, 0.5f},
    {0.02f, -0.01f, 0.0f, 0.0f, 0.0f, 1.0f},
  };
  auto still_out = core.transform_response(still_resp, t0 + 600'000'000ULL, false);
  E2E_CHECK(still_out.has_value());
  E2E_CHECK(near(still_out->trajectory.points[1].yaw, 0.0f));
  E2E_CHECK(near(still_out->trajectory.points[2].vx, 0.0f));
}

void test_latency_compensation_rotation()
{
  e2e::bridge::RuntimeBridgeCore core;
  const uint64_t t0 = 2'000'000'000ULL;
  // Ego at (10, 20), yaw = +pi/2 (+Y heading), moving at 4 m/s.
  core.record_ego_pose(t0, e2e::Mat4f::from_xy_yaw(10.0f, 20.0f, e2e::kPiF / 2.0f), 4.0f);
  core.record_ego_pose(
    t0 + 200'000'000ULL, e2e::Mat4f::from_xy_yaw(10.0f, 20.8f, e2e::kPiF / 2.0f), 4.0f);

  e2e::TrajectoryResponsePacket resp;
  resp.capture_timestamp_ns = t0;
  resp.flags = e2e::TrajFlags::HAS_YAW | e2e::TrajFlags::HAS_VX | e2e::TrajFlags::OK;
  resp.points = {
    {0.0f, 0.0f, 0.0f, 99.0f, 0.0f, 0.0f},  // bogus t=0 speed must be replaced with 4.0 m/s
    {4.0f, 0.0f, 0.0f, 4.0f, 0.0f, 1.0f},
  };
  auto out = core.transform_response(resp, t0 + 180'000'000ULL, false);
  E2E_CHECK(out.has_value());
  E2E_CHECK(near(out->trajectory.points[0].vx, 4.0f));
  E2E_CHECK(near(out->trajectory.points[1].x, 10.0f));
  E2E_CHECK(near(out->trajectory.points[1].y, 24.0f));
  E2E_CHECK(near(out->trajectory.points[1].yaw, e2e::kPiF / 2.0f));
}

void test_shadow_ade_fde_and_trigger()
{
  e2e::bridge::RuntimeBridgeCore core;
  const uint64_t t0 = 5'000'000'000ULL;
  // Ego drives straight along +X at 5 m/s for 4 s.
  for (int i = 0; i <= 400; ++i) {
    const uint64_t t = t0 + static_cast<uint64_t>(i) * 10'000'000ULL;
    const float x = static_cast<float>(i) * 0.05f;
    core.record_ego_pose(t, e2e::Mat4f::from_xy_yaw(x, 0.0f, 0.0f), 5.0f);
  }

  // Prediction drifts linearly left by +1.0 m per second (so FDE@1s=1m, FDE@2s=2m > 1.5m trigger!).
  e2e::TrajectoryResponsePacket resp;
  resp.capture_timestamp_ns = t0;
  resp.frame_id = 1;
  resp.flags = e2e::TrajFlags::HAS_YAW | e2e::TrajFlags::HAS_VX | e2e::TrajFlags::OK;
  resp.points = {
    {0.0f, 0.0f, 0.0f, 5.0f, 0.0f, 0.0f},
    {5.0f, 1.0f, 0.0f, 5.0f, 0.0f, 1.0f},
    {10.0f, 2.0f, 0.0f, 5.0f, 0.0f, 2.0f},
    {15.0f, 3.0f, 0.0f, 5.0f, 0.0f, 3.0f},
  };
  auto out = core.transform_response(resp, t0 + 50'000'000ULL, true);
  E2E_CHECK(out.has_value());

  auto evals = core.evaluate_shadow(t0 + 3'100'000'000ULL);
  E2E_CHECK(evals.size() == 3);
  E2E_CHECK(evals[0].horizon_s == 1 && near(evals[0].err.fde_m, 1.0f, 0.05f));
  E2E_CHECK(near(evals[0].err.lat_err_m, 1.0f, 0.05f));
  E2E_CHECK(evals[0].divergence_triggered);  // |lat_err@1s| > 0.5m
  E2E_CHECK(evals[1].horizon_s == 2 && near(evals[1].err.fde_m, 2.0f, 0.05f));
  E2E_CHECK(!evals[1].divergence_triggered);  // cooldown active!
  E2E_CHECK(evals[2].horizon_s == 3 && near(evals[2].err.fde_m, 3.0f, 0.05f));
  E2E_CHECK(near(evals[2].err.ade_m, 1.55f, 0.05f));  // mean of 0.1..3.0 = 1.55

  auto stats = core.get_rolling_stats(t0 + 3'200'000'000ULL);
  E2E_CHECK(stats.sample_count == 1);
  E2E_CHECK(near(stats.fde_2s_median_m, 2.0f, 0.05f));
  E2E_CHECK(near(stats.ade_3s_median_m, 1.55f, 0.05f));
}

void test_shadow_standstill_skip()
{
  e2e::bridge::RuntimeBridgeCore core;
  const uint64_t t0 = 10'000'000'000ULL;
  for (int i = 0; i <= 350; ++i) {
    core.record_ego_pose(t0 + static_cast<uint64_t>(i) * 10'000'000ULL, e2e::Mat4f::identity(), 0.0f);
  }
  e2e::TrajectoryResponsePacket resp;
  resp.capture_timestamp_ns = t0;
  resp.points = {{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 5.0f, 0.0f, 0.0f, 0.0f, 2.0f}};
  E2E_CHECK(core.transform_response(resp, t0 + 10'000'000ULL, true).has_value());
  auto evals = core.evaluate_shadow(t0 + 2'100'000'000ULL);
  E2E_CHECK(!evals.empty());
  for (const auto & e : evals) {
    E2E_CHECK(e.is_standstill);
    E2E_CHECK(!e.divergence_triggered);
  }
}

void test_tcp_client_and_lease()
{
  // Spin up a tiny loopback TCP server mimicking e2e_agentd data port.
  int srv = ::socket(AF_INET, SOCK_STREAM, 0);
  E2E_CHECK(srv >= 0);
  int reuse = 1;
  ::setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  struct sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = 0;
  E2E_CHECK(::bind(srv, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0);
  socklen_t alen = sizeof(addr);
  E2E_CHECK(::getsockname(srv, reinterpret_cast<struct sockaddr *>(&addr), &alen) == 0);
  const uint16_t port = ntohs(addr.sin_port);
  E2E_CHECK(::listen(srv, 1) == 0);

  std::atomic<bool> drop_acks{false};
  std::atomic<bool> srv_stop{false};
  std::thread srv_thread([&]() {
    int cfd = ::accept(srv, nullptr, nullptr);
    if (cfd < 0) return;
    struct timeval tv{};
    tv.tv_usec = 100'000;
    ::setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    auto recv_n = [&](uint8_t * dst, size_t n) -> bool {
      size_t got = 0;
      while (got < n && !srv_stop.load()) {
        ssize_t r = ::recv(cfd, dst + got, n - got, 0);
        if (r > 0) got += static_cast<size_t>(r);
        else if (r == 0) return false;
        else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) return false;
      }
      return got == n;
    };

    uint8_t magic_buf[4];
    while (!srv_stop.load()) {
      if (!recv_n(magic_buf, 4)) break;
      uint32_t magic = e2e::wire::read_u32(magic_buf);
      if (magic == e2e::kMagicLease) {
        std::vector<uint8_t> buf(e2e::kLeasePacketBytes);
        std::memcpy(buf.data(), magic_buf, 4);
        if (!recv_n(buf.data() + 4, e2e::kLeasePacketBytes - 4)) break;
        auto ping = e2e::LeasePacket::decode(buf.data(), buf.size());
        if (ping && !drop_acks.load()) {
          ping->is_ack = 1;
          auto ack_bytes = ping->encode();
          (void)::send(cfd, ack_bytes.data(), ack_bytes.size(), MSG_NOSIGNAL);
        }
      } else if (magic == e2e::kMagicFrame) {
        std::vector<uint8_t> hdr(e2e::kFrameHeaderBytes);
        std::memcpy(hdr.data(), magic_buf, 4);
        if (!recv_n(hdr.data() + 4, e2e::kFrameHeaderBytes - 4)) break;
        uint32_t payload = e2e::wire::read_u32(hdr.data() + 8);
        std::vector<uint8_t> full(e2e::kFrameHeaderBytes + payload + e2e::kCrcBytes);
        std::memcpy(full.data(), hdr.data(), e2e::kFrameHeaderBytes);
        if (!recv_n(full.data() + e2e::kFrameHeaderBytes, payload + e2e::kCrcBytes)) break;
        auto frame = e2e::LanFramePacket::decode(full.data(), full.size());
        if (frame) {
          e2e::TrajectoryResponsePacket resp;
          resp.capture_timestamp_ns = frame->capture_timestamp_ns;
          resp.frame_id = frame->frame_id;
          resp.infer_ms = 12.5f;
          resp.points = {{0, 0, 0, 5, 0, 0}, {5, 0, 0, 5, 0, 1}};
          auto rb = resp.encode();
          (void)::send(cfd, rb.data(), rb.size(), MSG_NOSIGNAL);
        }
      }
    }
    ::close(cfd);
  });

  e2e::bridge::LanClientConfig ccfg;
  ccfg.host = "127.0.0.1";
  ccfg.data_port = port;
  ccfg.session_id_hash = e2e::fnv1a_64("unit-test");
  ccfg.lease_period_ms = 50;
  ccfg.lease_ttl_ms = 200;
  e2e::bridge::LanInferenceClient client(ccfg);

  std::atomic<uint64_t> echoed_ts{0};
  client.set_trajectory_callback(
    [&](const e2e::TrajectoryResponsePacket & r) { echoed_ts.store(r.capture_timestamp_ns); });

  E2E_CHECK(client.connect());
  e2e::LanFramePacket f;
  f.frame_id = 9;
  f.capture_timestamp_ns = 111222333444ULL;
  E2E_CHECK(client.send_frame(f));

  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  E2E_CHECK(echoed_ts.load() == 111222333444ULL);
  E2E_CHECK(!client.agent_lease_lost(e2e::bridge::steady_now_ns()));

  // Simulate cable unplug -> drop ACKs -> lease must report lost after >200ms.
  drop_acks.store(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  E2E_CHECK(client.agent_lease_lost(e2e::bridge::steady_now_ns()));

  client.disconnect();
  srv_stop.store(true);
  srv_thread.join();
  ::close(srv);
}
}  // namespace

int main()
{
  test_transform_and_vad_bug_fix();
  test_latency_compensation_rotation();
  test_shadow_ade_fde_and_trigger();
  test_shadow_standstill_skip();
  test_tcp_client_and_lease();
  std::printf("test_runtime_bridge PASSED\n");
  return 0;
}
