// Copyright 2026 E2E Middleware Project.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef E2E_PROTO__E2E_PROTO_HPP_
#define E2E_PROTO__E2E_PROTO_HPP_

#include <zlib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <string_view>
#include <type_traits>
#include <vector>

namespace e2e
{

// ---------------------------------------------------------------------------
// Core Enumerations & Modality Bitmasks
// ---------------------------------------------------------------------------

enum class TransportProfile : uint8_t {
  LOCAL_SHM_IPC = 0,
  LOCAL_CUDA_IPC = 1,
  LAN_NVJPEG_Q90 = 2,
  LAN_NVJPEG_Q95 = 3,
  LAN_NVJPEG_Q80_HALF = 4,
  LAN_RAW_RESIZED = 5,
};

enum class NavCommand : uint8_t {
  UNKNOWN = 0,
  LEFT = 1,
  RIGHT = 2,
  STRAIGHT = 3,
  CHANGE_LEFT = 4,
  CHANGE_RIGHT = 5,
};

enum class DbwStage : uint8_t {
  DISCONNECTED = 0,
  STANDBY = 1,
  ENGAGED = 2,
};

enum class SupervisorState : uint8_t {
  DISCONNECTED = 0,
  MANUAL = 1,
  SHADOW = 2,
  AUTO = 3,
  MRM_STOP = 4,
};

enum class MrmProfile : uint8_t {
  NONE = 0,
  MODERATE = 1,
  EMERGENCY = 2,
};

namespace ModalityMask
{
constexpr uint32_t CAM_FRONT = 1u << 0;
constexpr uint32_t CAM_BACK = 1u << 1;
constexpr uint32_t CAM_FL = 1u << 2;
constexpr uint32_t CAM_BL = 1u << 3;
constexpr uint32_t CAM_FR = 1u << 4;
constexpr uint32_t CAM_BR = 1u << 5;
constexpr uint32_t ALL_CAMS_6 = 0x3Fu;
constexpr uint32_t LIDAR_MAIN = 1u << 8;
constexpr uint32_t RADAR_FRONT = 1u << 12;
constexpr uint32_t IMU_DATA = 1u << 16;
constexpr uint32_t EGO_ODOM = 1u << 17;
constexpr uint32_t GNSS_GOAL = 1u << 18;
}  // namespace ModalityMask

// Wire protocol constants (all integers serialized little-endian).
constexpr uint32_t kMagicFrame = 0x45324546u;  // "E2EF"
constexpr uint32_t kMagicTraj = 0x45324554u;   // "E2ET"
constexpr uint32_t kMagicLease = 0x4532454Cu;  // "E2EL"
constexpr uint16_t kProtoVersion = 1u;

constexpr size_t kFrameHeaderBytes = 64u;
constexpr size_t kTlvHeaderBytes = 8u;
constexpr size_t kTrajHeaderBytes = 44u;
constexpr size_t kWaypointWireBytes = 24u;
constexpr size_t kLeasePacketBytes = 36u;
constexpr size_t kCrcBytes = 4u;
constexpr size_t kMaxPacketBytes = 64u * 1024u * 1024u;  // 64 MiB safety cap

// TLV payload type identifiers for LanFramePacket.
constexpr uint8_t kTlvEgoState = 0x01u;
constexpr uint8_t kTlvCalibTable = 0x02u;
constexpr uint8_t kTlvCamBase = 0x10u;    // 0x10 .. 0x17
constexpr uint8_t kTlvLidarBase = 0x20u;  // 0x20 .. 0x23
constexpr uint8_t kTlvRadarBase = 0x30u;  // 0x30 .. 0x35

// TrajectoryResponsePacket flags.
namespace TrajFlags
{
constexpr uint32_t HAS_YAW = 1u << 0;
constexpr uint32_t HAS_VX = 1u << 1;
constexpr uint32_t HAS_AX = 1u << 2;
constexpr uint32_t OK = 1u << 3;
}  // namespace TrajFlags

// ---------------------------------------------------------------------------
// Geometry & Hashing Utilities
// ---------------------------------------------------------------------------

constexpr float kPiF = 3.14159265358979323846f;
constexpr double kPiD = 3.14159265358979323846;

inline float wrap_angle(float angle_rad) noexcept
{
  double a = std::fmod(static_cast<double>(angle_rad) + kPiD, 2.0 * kPiD);
  if (a < 0.0) {
    a += 2.0 * kPiD;
  }
  return static_cast<float>(a - kPiD);
}

inline double wrap_angle_d(double angle_rad) noexcept
{
  double a = std::fmod(angle_rad + kPiD, 2.0 * kPiD);
  if (a < 0.0) {
    a += 2.0 * kPiD;
  }
  return a - kPiD;
}

inline uint64_t fnv1a_64(std::string_view s) noexcept
{
  uint64_t h = 14695981039346656037ULL;
  for (unsigned char c : s) {
    h ^= static_cast<uint64_t>(c);
    h *= 1099511628211ULL;
  }
  return h;
}

inline uint32_t crc32_compute(const uint8_t * data, size_t len) noexcept
{
  uLong crc = ::crc32(0L, Z_NULL, 0);
  if (data == nullptr || len == 0) {
    return static_cast<uint32_t>(crc);
  }
  constexpr size_t kChunk = 1u << 30;
  size_t offset = 0;
  while (offset < len) {
    const size_t n = std::min(kChunk, len - offset);
    crc = ::crc32(crc, reinterpret_cast<const Bytef *>(data + offset), static_cast<uInt>(n));
    offset += n;
  }
  return static_cast<uint32_t>(crc);
}

// ---------------------------------------------------------------------------
// 4x4 Row-Major SE(3) Matrix Helpers
// ---------------------------------------------------------------------------

struct Mat4f
{
  std::array<float, 16> m{
    1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};

  constexpr float & operator()(size_t r, size_t c) noexcept { return m[r * 4u + c]; }
  constexpr float operator()(size_t r, size_t c) const noexcept { return m[r * 4u + c]; }

  static constexpr Mat4f identity() noexcept { return Mat4f{}; }

  static Mat4f from_xy_yaw(float x, float y, float yaw, float z = 0.0f) noexcept
  {
    const float c = std::cos(yaw);
    const float s = std::sin(yaw);
    Mat4f T;
    T.m = {
      c,    -s,   0.0f, x,
      s,    c,    0.0f, y,
      0.0f, 0.0f, 1.0f, z,
      0.0f, 0.0f, 0.0f, 1.0f};
    return T;
  }

  static Mat4f multiply(const Mat4f & a, const Mat4f & b) noexcept
  {
    Mat4f out;
    for (size_t r = 0; r < 4; ++r) {
      for (size_t c = 0; c < 4; ++c) {
        float sum = 0.0f;
        for (size_t k = 0; k < 4; ++k) {
          sum += a(r, k) * b(k, c);
        }
        out(r, c) = sum;
      }
    }
    return out;
  }

  static Mat4f invert_rigid(const Mat4f & T) noexcept
  {
    Mat4f inv;
    for (size_t r = 0; r < 3; ++r) {
      for (size_t c = 0; c < 3; ++c) {
        inv(r, c) = T(c, r);
      }
    }
    for (size_t r = 0; r < 3; ++r) {
      inv(r, 3) = -(inv(r, 0) * T(0, 3) + inv(r, 1) * T(1, 3) + inv(r, 2) * T(2, 3));
    }
    inv(3, 0) = inv(3, 1) = inv(3, 2) = 0.0f;
    inv(3, 3) = 1.0f;
    return inv;
  }

  static std::array<float, 3> transform_point(
    const Mat4f & T, float x, float y, float z = 0.0f) noexcept
  {
    return {
      T(0, 0) * x + T(0, 1) * y + T(0, 2) * z + T(0, 3),
      T(1, 0) * x + T(1, 1) * y + T(1, 2) * z + T(1, 3),
      T(2, 0) * x + T(2, 1) * y + T(2, 2) * z + T(2, 3)};
  }

  static void transform_point(
    const Mat4f & T, float x, float y, float z, float & ox, float & oy, float & oz) noexcept
  {
    const auto p = transform_point(T, x, y, z);
    ox = p[0];
    oy = p[1];
    oz = p[2];
  }

  static float transform_yaw(const Mat4f & T, float yaw_local) noexcept
  {
    const float lx = std::cos(yaw_local);
    const float ly = std::sin(yaw_local);
    const float wx = T(0, 0) * lx + T(0, 1) * ly;
    const float wy = T(1, 0) * lx + T(1, 1) * ly;
    return std::atan2(wy, wx);
  }

  static float extract_yaw(const Mat4f & T) noexcept { return std::atan2(T(1, 0), T(0, 0)); }

  static Mat4f interpolate_se2(const Mat4f & a, const Mat4f & b, float alpha) noexcept
  {
    const float t = std::clamp(alpha, 0.0f, 1.0f);
    const float x = a(0, 3) + (b(0, 3) - a(0, 3)) * t;
    const float y = a(1, 3) + (b(1, 3) - a(1, 3)) * t;
    const float z = a(2, 3) + (b(2, 3) - a(2, 3)) * t;
    const float yaw_a = extract_yaw(a);
    const float yaw_b = extract_yaw(b);
    const float dyaw = wrap_angle(yaw_b - yaw_a);
    return from_xy_yaw(x, y, wrap_angle(yaw_a + dyaw * t), z);
  }

  static Mat4f from_array(const float arr[16]) noexcept
  {
    Mat4f T;
    std::copy_n(arr, 16, T.m.begin());
    return T;
  }

  void to_array(float arr[16]) const noexcept { std::copy_n(m.begin(), 16, arr); }
};

// ---------------------------------------------------------------------------
// Trajectory Types
// ---------------------------------------------------------------------------

struct Waypoint2D
{
  float x{0.0f};
  float y{0.0f};
  float yaw{0.0f};
  float vx{0.0f};
  float ax{0.0f};
  float time_from_start_s{0.0f};
};

struct TrajectoryMsg
{
  uint64_t capture_timestamp_ns{0};
  uint64_t frame_id{0};
  char frame_id_str[16]{"odom"};
  std::vector<Waypoint2D> points;
};

// ---------------------------------------------------------------------------
// Shared-Memory Zero-Copy ObservationFrame (POSIX /dev/shm + CUDA IPC bytes)
// ---------------------------------------------------------------------------

using CudaIpcHandleBytes = std::array<uint8_t, 64>;

struct alignas(64) ObservationFrame
{
  uint64_t frame_id{0};
  uint64_t capture_timestamp_ns{0};
  uint64_t publish_timestamp_ns{0};
  uint32_t stream_enabled_mask{0};
  uint32_t modality_valid_mask{0};
  uint32_t calib_epoch{0};
  uint8_t nav_command{static_cast<uint8_t>(NavCommand::UNKNOWN)};
  uint8_t reserved[3]{0, 0, 0};
  float T_odom_baselink[16]{
    1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  float ego_twist[6]{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};  // vx,vy,vz,wx,wy,wz
  float ego_accel[3]{0.0f, 0.0f, 0.0f};                    // ax,ay,az
  float gnss_goal_odom[3]{0.0f, 0.0f, 0.0f};

  struct CamSlot
  {
    uint32_t slot_idx{0};
    uint32_t byte_len{0};
    uint16_t w{0};
    uint16_t h{0};
    uint16_t enc{0};
    uint16_t age_ms{std::numeric_limits<uint16_t>::max()};
    uint64_t stamp_ns{0};
    CudaIpcHandleBytes gpu_handle{};
    uint64_t gpu_offset{0};
  } cams[8]{};

  struct LidarSlot
  {
    uint32_t slot_idx{0};
    uint32_t num_pts{0};
    uint32_t point_fmt{0};
    uint16_t age_ms{std::numeric_limits<uint16_t>::max()};
    uint16_t pad{0};
    uint64_t stamp_ns{0};
    CudaIpcHandleBytes gpu_handle{};
    uint64_t gpu_offset{0};
  } lidars[4]{};

  struct RadarPoint
  {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    float v_doppler{0.0f};
    float rcs{0.0f};
    uint32_t flags{0};
  };

  struct RadarSlot
  {
    uint32_t num_returns{0};
    uint16_t age_ms{std::numeric_limits<uint16_t>::max()};
    uint16_t pad{0};
    uint64_t stamp_ns{0};
    RadarPoint pts[512]{};
  } radars[6]{};

  struct ImuSample
  {
    uint64_t stamp_ns{0};
    float gx{0.0f};
    float gy{0.0f};
    float gz{0.0f};
    float ax{0.0f};
    float ay{0.0f};
    float az{0.0f};
  };

  ImuSample imu_win[32]{};
  uint16_t imu_count{0};
  uint8_t tail_pad[6]{0, 0, 0, 0, 0, 0};
};

static_assert(std::is_trivially_copyable_v<ObservationFrame>);
static_assert(alignof(ObservationFrame) == 64);

// ---------------------------------------------------------------------------
// Little-Endian Serialization Helpers
// ---------------------------------------------------------------------------

namespace wire
{
inline void append_u8(std::vector<uint8_t> & buf, uint8_t v)
{
  buf.push_back(v);
}

inline void append_u16(std::vector<uint8_t> & buf, uint16_t v)
{
  buf.push_back(static_cast<uint8_t>(v & 0xFFu));
  buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

inline void append_u32(std::vector<uint8_t> & buf, uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    buf.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu));
  }
}

inline void append_u64(std::vector<uint8_t> & buf, uint64_t v)
{
  for (int i = 0; i < 8; ++i) {
    buf.push_back(static_cast<uint8_t>((v >> (i * 8)) & 0xFFu));
  }
}

inline void append_f32(std::vector<uint8_t> & buf, float v)
{
  uint32_t bits = 0;
  static_assert(sizeof(float) == sizeof(uint32_t));
  std::memcpy(&bits, &v, sizeof(bits));
  append_u32(buf, bits);
}

inline uint8_t read_u8(const uint8_t * p) noexcept
{
  return p[0];
}

inline uint16_t read_u16(const uint8_t * p) noexcept
{
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

inline uint32_t read_u32(const uint8_t * p) noexcept
{
  uint32_t v = 0;
  for (int i = 0; i < 4; ++i) {
    v |= static_cast<uint32_t>(p[i]) << (i * 8);
  }
  return v;
}

inline uint64_t read_u64(const uint8_t * p) noexcept
{
  uint64_t v = 0;
  for (int i = 0; i < 8; ++i) {
    v |= static_cast<uint64_t>(p[i]) << (i * 8);
  }
  return v;
}

inline float read_f32(const uint8_t * p) noexcept
{
  const uint32_t bits = read_u32(p);
  float v = 0.0f;
  std::memcpy(&v, &bits, sizeof(v));
  return v;
}
}  // namespace wire

// ---------------------------------------------------------------------------
// Ego State TLV Payload (0x01)
// Layout: T_odom_baselink(16*f32) + ego_twist(6*f32) + ego_accel(3*f32) +
//         gnss_goal_odom(3*f32) + imu_count(u16) + pad(u16) +
//         imu_count * (stamp_ns(u64) + 6*f32 = 32B)
// ---------------------------------------------------------------------------

struct EgoStatePayload
{
  std::array<float, 16> T_odom_baselink{
    1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
    0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  std::array<float, 6> ego_twist{};
  std::array<float, 3> ego_accel{};
  std::array<float, 3> gnss_goal_odom{};
  std::vector<ObservationFrame::ImuSample> imu_win;

  std::vector<uint8_t> encode() const
  {
    std::vector<uint8_t> out;
    const size_t n_imu = std::min<size_t>(imu_win.size(), 32u);
    out.reserve(116u + n_imu * 32u);
    for (float f : T_odom_baselink) wire::append_f32(out, f);
    for (float f : ego_twist) wire::append_f32(out, f);
    for (float f : ego_accel) wire::append_f32(out, f);
    for (float f : gnss_goal_odom) wire::append_f32(out, f);
    wire::append_u16(out, static_cast<uint16_t>(n_imu));
    wire::append_u16(out, 0u);
    for (size_t i = 0; i < n_imu; ++i) {
      const auto & s = imu_win[i];
      wire::append_u64(out, s.stamp_ns);
      wire::append_f32(out, s.gx);
      wire::append_f32(out, s.gy);
      wire::append_f32(out, s.gz);
      wire::append_f32(out, s.ax);
      wire::append_f32(out, s.ay);
      wire::append_f32(out, s.az);
    }
    return out;
  }

  static std::optional<EgoStatePayload> decode(const uint8_t * data, size_t len)
  {
    if (data == nullptr || len < 116u) {
      return std::nullopt;
    }
    EgoStatePayload p;
    size_t off = 0;
    for (float & f : p.T_odom_baselink) {
      f = wire::read_f32(data + off);
      off += 4;
    }
    for (float & f : p.ego_twist) {
      f = wire::read_f32(data + off);
      off += 4;
    }
    for (float & f : p.ego_accel) {
      f = wire::read_f32(data + off);
      off += 4;
    }
    for (float & f : p.gnss_goal_odom) {
      f = wire::read_f32(data + off);
      off += 4;
    }
    const uint16_t n_imu = wire::read_u16(data + off);
    off += 4;  // count + pad
    if (n_imu > 32u || off + static_cast<size_t>(n_imu) * 32u > len) {
      return std::nullopt;
    }
    p.imu_win.resize(n_imu);
    for (size_t i = 0; i < n_imu; ++i) {
      auto & s = p.imu_win[i];
      s.stamp_ns = wire::read_u64(data + off);
      off += 8;
      s.gx = wire::read_f32(data + off);
      off += 4;
      s.gy = wire::read_f32(data + off);
      off += 4;
      s.gz = wire::read_f32(data + off);
      off += 4;
      s.ax = wire::read_f32(data + off);
      off += 4;
      s.ay = wire::read_f32(data + off);
      off += 4;
      s.az = wire::read_f32(data + off);
      off += 4;
    }
    return p;
  }
};

// ---------------------------------------------------------------------------
// LanFramePacket ("E2EF", 64B LE header + TLVs + 4B CRC32)
// ---------------------------------------------------------------------------

struct TlvBlock
{
  uint8_t type{0};
  std::vector<uint8_t> data;
};

struct LanFramePacket
{
  uint16_t version{kProtoVersion};
  uint16_t flags{0};
  uint64_t frame_id{0};
  uint64_t capture_timestamp_ns{0};
  uint64_t publish_timestamp_ns{0};
  uint32_t calib_epoch{0};
  uint32_t stream_enabled_mask{0};
  uint32_t modality_valid_mask{0};
  uint8_t nav_command{static_cast<uint8_t>(NavCommand::UNKNOWN)};
  uint8_t transport_profile{static_cast<uint8_t>(TransportProfile::LAN_NVJPEG_Q90)};
  std::vector<TlvBlock> tlvs;

  void add_tlv(uint8_t type, const uint8_t * bytes, size_t len)
  {
    TlvBlock blk;
    blk.type = type;
    if (bytes != nullptr && len > 0) {
      blk.data.assign(bytes, bytes + len);
    }
    tlvs.push_back(std::move(blk));
  }

  void add_tlv(uint8_t type, std::vector<uint8_t> data)
  {
    tlvs.push_back(TlvBlock{type, std::move(data)});
  }

  const TlvBlock * find_tlv(uint8_t type) const noexcept
  {
    for (const auto & t : tlvs) {
      if (t.type == type) {
        return &t;
      }
    }
    return nullptr;
  }

  std::vector<uint8_t> encode() const
  {
    size_t payload_bytes = 0;
    for (const auto & t : tlvs) {
      payload_bytes += kTlvHeaderBytes + t.data.size();
    }
    std::vector<uint8_t> out;
    out.reserve(kFrameHeaderBytes + payload_bytes + kCrcBytes);

    // Fixed 64-byte LE header.
    wire::append_u32(out, kMagicFrame);
    wire::append_u16(out, version);
    wire::append_u16(out, flags);
    wire::append_u32(out, static_cast<uint32_t>(payload_bytes));
    wire::append_u64(out, frame_id);
    wire::append_u64(out, capture_timestamp_ns);
    wire::append_u32(out, calib_epoch);
    wire::append_u32(out, stream_enabled_mask);
    wire::append_u32(out, modality_valid_mask);
    wire::append_u8(out, nav_command);
    wire::append_u8(out, transport_profile);
    wire::append_u16(out, static_cast<uint16_t>(tlvs.size()));
    wire::append_u64(out, publish_timestamp_ns);
    for (size_t i = 0; i < 12u; ++i) {
      wire::append_u8(out, 0u);  // reserved[12]
    }
    // Sanity: header must be exactly 64 bytes.

    for (const auto & t : tlvs) {
      wire::append_u8(out, t.type);
      wire::append_u8(out, 0u);
      wire::append_u16(out, 0u);
      wire::append_u32(out, static_cast<uint32_t>(t.data.size()));
      out.insert(out.end(), t.data.begin(), t.data.end());
    }

    const uint32_t crc = crc32_compute(out.data(), out.size());
    wire::append_u32(out, crc);
    return out;
  }

  static std::optional<LanFramePacket> decode(const uint8_t * data, size_t len)
  {
    if (data == nullptr || len < kFrameHeaderBytes + kCrcBytes || len > kMaxPacketBytes) {
      return std::nullopt;
    }
    if (wire::read_u32(data) != kMagicFrame) {
      return std::nullopt;
    }
    const uint16_t version = wire::read_u16(data + 4);
    const uint16_t flags = wire::read_u16(data + 6);
    const uint32_t payload_bytes = wire::read_u32(data + 8);
    if (static_cast<size_t>(payload_bytes) + kFrameHeaderBytes + kCrcBytes != len) {
      return std::nullopt;
    }
    const uint32_t expected_crc = wire::read_u32(data + kFrameHeaderBytes + payload_bytes);
    const uint32_t actual_crc = crc32_compute(data, kFrameHeaderBytes + payload_bytes);
    if (expected_crc != actual_crc) {
      return std::nullopt;
    }

    LanFramePacket pkt;
    pkt.version = version;
    pkt.flags = flags;
    pkt.frame_id = wire::read_u64(data + 12);
    pkt.capture_timestamp_ns = wire::read_u64(data + 20);
    pkt.calib_epoch = wire::read_u32(data + 28);
    pkt.stream_enabled_mask = wire::read_u32(data + 32);
    pkt.modality_valid_mask = wire::read_u32(data + 36);
    pkt.nav_command = wire::read_u8(data + 40);
    pkt.transport_profile = wire::read_u8(data + 41);
    const uint16_t tlv_count = wire::read_u16(data + 42);
    pkt.publish_timestamp_ns = wire::read_u64(data + 44);

    size_t off = kFrameHeaderBytes;
    const size_t end = kFrameHeaderBytes + payload_bytes;
    pkt.tlvs.reserve(tlv_count);
    for (uint16_t i = 0; i < tlv_count; ++i) {
      if (off + kTlvHeaderBytes > end) {
        return std::nullopt;
      }
      const uint8_t type = wire::read_u8(data + off);
      const uint32_t tlen = wire::read_u32(data + off + 4);
      off += kTlvHeaderBytes;
      if (off + tlen > end) {
        return std::nullopt;
      }
      TlvBlock blk;
      blk.type = type;
      blk.data.assign(data + off, data + off + tlen);
      pkt.tlvs.push_back(std::move(blk));
      off += tlen;
    }
    if (off != end) {
      return std::nullopt;
    }
    return pkt;
  }
};

// ---------------------------------------------------------------------------
// TrajectoryResponsePacket ("E2ET", 44B LE header + N*24B waypoints + 4B CRC32)
// ---------------------------------------------------------------------------

struct TrajectoryResponsePacket
{
  uint16_t version{kProtoVersion};
  uint64_t capture_timestamp_ns{0};
  uint64_t frame_id{0};
  uint64_t session_id_hash{0};
  float infer_ms{0.0f};
  float backbone_age_ms{0.0f};
  uint32_t flags{TrajFlags::HAS_YAW | TrajFlags::HAS_VX | TrajFlags::OK};
  std::vector<Waypoint2D> points;

  std::vector<uint8_t> encode() const
  {
    std::vector<uint8_t> out;
    out.reserve(kTrajHeaderBytes + points.size() * kWaypointWireBytes + kCrcBytes);
    wire::append_u32(out, kMagicTraj);
    wire::append_u16(out, version);
    wire::append_u16(out, static_cast<uint16_t>(points.size()));
    wire::append_u64(out, capture_timestamp_ns);
    wire::append_u64(out, frame_id);
    wire::append_u64(out, session_id_hash);
    wire::append_f32(out, infer_ms);
    wire::append_f32(out, backbone_age_ms);
    wire::append_u32(out, flags);

    for (const auto & p : points) {
      wire::append_f32(out, p.x);
      wire::append_f32(out, p.y);
      wire::append_f32(out, p.yaw);
      wire::append_f32(out, p.vx);
      wire::append_f32(out, p.ax);
      wire::append_f32(out, p.time_from_start_s);
    }

    const uint32_t crc = crc32_compute(out.data(), out.size());
    wire::append_u32(out, crc);
    return out;
  }

  static std::optional<TrajectoryResponsePacket> decode(const uint8_t * data, size_t len)
  {
    if (data == nullptr || len < kTrajHeaderBytes + kCrcBytes || len > kMaxPacketBytes) {
      return std::nullopt;
    }
    if (wire::read_u32(data) != kMagicTraj) {
      return std::nullopt;
    }
    const uint16_t version = wire::read_u16(data + 4);
    const uint16_t count = wire::read_u16(data + 6);
    const size_t body_len = static_cast<size_t>(count) * kWaypointWireBytes;
    if (kTrajHeaderBytes + body_len + kCrcBytes != len) {
      return std::nullopt;
    }
    const uint32_t expected_crc = wire::read_u32(data + kTrajHeaderBytes + body_len);
    const uint32_t actual_crc = crc32_compute(data, kTrajHeaderBytes + body_len);
    if (expected_crc != actual_crc) {
      return std::nullopt;
    }

    TrajectoryResponsePacket pkt;
    pkt.version = version;
    pkt.capture_timestamp_ns = wire::read_u64(data + 8);
    pkt.frame_id = wire::read_u64(data + 16);
    pkt.session_id_hash = wire::read_u64(data + 24);
    pkt.infer_ms = wire::read_f32(data + 32);
    pkt.backbone_age_ms = wire::read_f32(data + 36);
    pkt.flags = wire::read_u32(data + 40);

    size_t off = kTrajHeaderBytes;
    pkt.points.resize(count);
    for (uint16_t i = 0; i < count; ++i) {
      auto & p = pkt.points[i];
      p.x = wire::read_f32(data + off);
      off += 4;
      p.y = wire::read_f32(data + off);
      off += 4;
      p.yaw = wire::read_f32(data + off);
      off += 4;
      p.vx = wire::read_f32(data + off);
      off += 4;
      p.ax = wire::read_f32(data + off);
      off += 4;
      p.time_from_start_s = wire::read_f32(data + off);
      off += 4;
    }
    return pkt;
  }
};

// ---------------------------------------------------------------------------
// LeasePacket ("E2EL", fixed 36B LE frame including CRC32)
// ---------------------------------------------------------------------------

struct LeasePacket
{
  uint16_t version{kProtoVersion};
  uint8_t is_ack{0};
  uint8_t flags{0};
  uint32_t seq{0};
  uint64_t host_monotonic_ns{0};
  uint32_t lease_ttl_ms{300};
  uint64_t session_id_hash{0};

  std::vector<uint8_t> encode() const
  {
    std::vector<uint8_t> out;
    out.reserve(kLeasePacketBytes);
    wire::append_u32(out, kMagicLease);
    wire::append_u16(out, version);
    wire::append_u8(out, is_ack);
    wire::append_u8(out, flags);
    wire::append_u32(out, seq);
    wire::append_u64(out, host_monotonic_ns);
    wire::append_u32(out, lease_ttl_ms);
    wire::append_u64(out, session_id_hash);
    const uint32_t crc = crc32_compute(out.data(), out.size());
    wire::append_u32(out, crc);
    return out;
  }

  static std::optional<LeasePacket> decode(const uint8_t * data, size_t len)
  {
    if (data == nullptr || len != kLeasePacketBytes) {
      return std::nullopt;
    }
    if (wire::read_u32(data) != kMagicLease) {
      return std::nullopt;
    }
    const uint32_t expected_crc = wire::read_u32(data + kLeasePacketBytes - kCrcBytes);
    const uint32_t actual_crc = crc32_compute(data, kLeasePacketBytes - kCrcBytes);
    if (expected_crc != actual_crc) {
      return std::nullopt;
    }

    LeasePacket pkt;
    pkt.version = wire::read_u16(data + 4);
    pkt.is_ack = wire::read_u8(data + 6);
    pkt.flags = wire::read_u8(data + 7);
    pkt.seq = wire::read_u32(data + 8);
    pkt.host_monotonic_ns = wire::read_u64(data + 12);
    pkt.lease_ttl_ms = wire::read_u32(data + 20);
    pkt.session_id_hash = wire::read_u64(data + 24);
    return pkt;
  }
};

}  // namespace e2e

#endif  // E2E_PROTO__E2E_PROTO_HPP_
