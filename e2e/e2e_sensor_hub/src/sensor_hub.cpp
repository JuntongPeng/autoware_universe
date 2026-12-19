#include "e2e_sensor_hub/sensor_hub.hpp"

#include <zlib.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace e2e::sensor_hub
{

namespace
{
uint64_t abs_diff_u64(uint64_t a, uint64_t b) noexcept
{
  return (a >= b) ? (a - b) : (b - a);
}

bool in_roi(float x, float y, float z, const LidarRoiBounds & roi) noexcept
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
  return x >= roi.min_x && x <= roi.max_x && y >= roi.min_y && y <= roi.max_y &&
         z >= roi.min_z && z <= roi.max_z;
}

uint32_t bit_to_index(uint32_t bit) noexcept
{
  for (uint32_t i = 0; i < 32; ++i) {
    if ((bit & (1u << i)) != 0u) return i;
  }
  return 31u;
}
}  // namespace

std::vector<uint8_t> CompressedLidarPayload::encode_tlv() const
{
  std::vector<uint8_t> out;
  out.reserve(16u + zlib_data.size());
  e2e::wire::append_u32(out, num_points);
  e2e::wire::append_u32(out, point_stride);
  e2e::wire::append_u32(out, raw_bytes);
  e2e::wire::append_u32(out, compressed_bytes);
  out.insert(out.end(), zlib_data.begin(), zlib_data.end());
  return out;
}

bool CompressedLidarPayload::decode_tlv(
  const uint8_t * data, std::size_t len, CompressedLidarPayload & out)
{
  if (data == nullptr || len < 16u) return false;
  out.num_points = e2e::wire::read_u32(data);
  out.point_stride = e2e::wire::read_u32(data + 4);
  out.raw_bytes = e2e::wire::read_u32(data + 8);
  out.compressed_bytes = e2e::wire::read_u32(data + 12);
  if (16u + static_cast<std::size_t>(out.compressed_bytes) != len) return false;
  out.zlib_data.assign(data + 16, data + len);
  return true;
}

SensorHubCore::SensorHubCore(
  SensorHubConfig config, LocalOdomIntegrator * odom, ShmObservationRing * shm_ring)
: config_(std::move(config)), odom_(odom), shm_ring_(shm_ring)
{
  stream_enabled_mask_.store(config_.initial_enabled_mask, std::memory_order_release);
  if (shm_ring_) {
    shm_ring_->set_stream_enabled_mask(config_.initial_enabled_mask);
  }
}

uint32_t SensorHubCore::cam_bit(std::size_t idx)
{
  return (idx < 8u) ? (1u << static_cast<uint32_t>(idx)) : 0u;
}

uint16_t SensorHubCore::clamp_age_ms(uint64_t diff_ns)
{
  const uint64_t ms = diff_ns / 1000000ULL;
  return static_cast<uint16_t>(std::min<uint64_t>(ms, std::numeric_limits<uint16_t>::max() - 1u));
}

void SensorHubCore::set_stream_enabled_mask(uint32_t mask)
{
  stream_enabled_mask_.store(mask, std::memory_order_release);
  if (shm_ring_) {
    shm_ring_->set_stream_enabled_mask(mask);
  }
}

void SensorHubCore::set_stream_enabled(uint32_t modality_bit, bool enabled)
{
  uint32_t cur = stream_enabled_mask_.load(std::memory_order_acquire);
  uint32_t next = enabled ? (cur | modality_bit) : (cur & ~modality_bit);
  while (!stream_enabled_mask_.compare_exchange_weak(cur, next, std::memory_order_acq_rel)) {
    next = enabled ? (cur | modality_bit) : (cur & ~modality_bit);
  }
  if (shm_ring_) {
    shm_ring_->set_stream_enabled_mask(next);
  }
}

uint32_t SensorHubCore::stream_enabled_mask() const
{
  return stream_enabled_mask_.load(std::memory_order_acquire);
}

void SensorHubCore::set_nav_command(e2e::NavCommand cmd)
{
  nav_command_.store(static_cast<uint8_t>(cmd), std::memory_order_release);
}

void SensorHubCore::set_calib_table(uint32_t calib_epoch, std::vector<uint8_t> calib_bytes)
{
  std::lock_guard<std::mutex> lock(mutex_);
  calib_epoch_ = calib_epoch;
  calib_bytes_ = std::move(calib_bytes);
}

uint64_t SensorHubCore::normalize_timestamp_ns(
  uint32_t stream_key, uint64_t sensor_stamp_ns, uint64_t arrival_mono_ns, ClockDomain domain)
{
  if (domain == ClockDomain::MONOTONIC_HOST || sensor_stamp_ns == 0) {
    return (sensor_stamp_ns == 0) ? arrival_mono_ns : sensor_stamp_ns;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  auto & st = clock_offsets_[stream_key % clock_offsets_.size()];
  const int64_t sample_offset =
    static_cast<int64_t>(arrival_mono_ns) - static_cast<int64_t>(sensor_stamp_ns);
  if (!st.initialized) {
    st.initialized = true;
    st.offset_ns = sample_offset;
  } else {
    // Low-pass track offset to reject transport jitter while staying locked to Host CLOCK_MONOTONIC.
    const int64_t delta = sample_offset - st.offset_ns;
    // If offset jumps by > 500 ms (e.g. NTP/PTP step), re-snap immediately.
    if (std::abs(delta) > 500000000LL) {
      st.offset_ns = sample_offset;
    } else {
      st.offset_ns += delta / 32;
    }
  }
  const int64_t mapped = static_cast<int64_t>(sensor_stamp_ns) + st.offset_ns;
  return (mapped > 0) ? static_cast<uint64_t>(mapped) : arrival_mono_ns;
}

void SensorHubCore::record_rx_stat_locked(uint32_t bit, uint64_t mono_stamp_ns)
{
  const uint32_t idx = bit_to_index(bit);
  auto & st = stats_[idx];
  ++st.rx_count;
  const uint64_t prev = last_rx_stamp_[idx];
  if (prev != 0 && mono_stamp_ns > prev) {
    const double dt_s = static_cast<double>(mono_stamp_ns - prev) * 1e-9;
    if (dt_s > 1e-4 && dt_s < 5.0) {
      const double inst_fps = 1.0 / dt_s;
      st.estimated_fps = (st.estimated_fps == 0.0) ? inst_fps : (0.8 * st.estimated_fps + 0.2 * inst_fps);
    }
  }
  last_rx_stamp_[idx] = mono_stamp_ns;
}

void SensorHubCore::push_camera(const CameraInput & cam, uint64_t arrival_mono_ns)
{
  if (cam.cam_idx >= cam_bufs_.size()) return;
  const uint64_t ts = (cam.stamp_ns == 0) ? arrival_mono_ns : cam.stamp_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  auto & q = cam_bufs_[cam.cam_idx];
  q.push_back({cam, ts});
  while (q.size() > config_.per_stream_ring_cap) q.pop_front();
  record_rx_stat_locked(cam_bit(cam.cam_idx), ts);
}

void SensorHubCore::push_lidar(const LidarInput & lidar, uint64_t arrival_mono_ns)
{
  if (lidar.lidar_idx >= lidar_bufs_.size()) return;
  const uint64_t ts = (lidar.stamp_ns == 0) ? arrival_mono_ns : lidar.stamp_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  auto & q = lidar_bufs_[lidar.lidar_idx];
  q.push_back({lidar, ts});
  while (q.size() > config_.per_stream_ring_cap) q.pop_front();
  record_rx_stat_locked(e2e::ModalityMask::LIDAR_MAIN, ts);
}

void SensorHubCore::push_radar(const RadarInput & radar, uint64_t arrival_mono_ns)
{
  if (radar.radar_idx >= radar_bufs_.size()) return;
  const uint64_t ts = (radar.stamp_ns == 0) ? arrival_mono_ns : radar.stamp_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  auto & q = radar_bufs_[radar.radar_idx];
  q.push_back({radar, ts});
  while (q.size() > config_.per_stream_ring_cap) q.pop_front();
  record_rx_stat_locked(e2e::ModalityMask::RADAR_FRONT, ts);
}

void SensorHubCore::push_imu(
  const e2e::ObservationFrame::ImuSample & imu, uint64_t arrival_mono_ns)
{
  auto sample = imu;
  if (sample.stamp_ns == 0) sample.stamp_ns = arrival_mono_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  imu_buf_.push_back(sample);
  while (imu_buf_.size() > 256u) imu_buf_.pop_front();
  record_rx_stat_locked(e2e::ModalityMask::IMU_DATA, sample.stamp_ns);
}

void SensorHubCore::push_gnss_goal(const GnssGoalInput & gnss, uint64_t arrival_mono_ns)
{
  const uint64_t ts = (gnss.stamp_ns == 0) ? arrival_mono_ns : gnss.stamp_ns;
  std::lock_guard<std::mutex> lock(mutex_);
  gnss_buf_.push_back({gnss, ts});
  while (gnss_buf_.size() > 32u) gnss_buf_.pop_front();
  record_rx_stat_locked(e2e::ModalityMask::GNSS_GOAL, ts);
}

uint32_t SensorHubCore::active_anchor_bit() const
{
  const uint32_t enabled = stream_enabled_mask_.load(std::memory_order_acquire);
  if (config_.anchor_mode == AnchorMode::LIDAR_MAIN) return e2e::ModalityMask::LIDAR_MAIN;
  if (config_.anchor_mode == AnchorMode::CAM_FRONT) return e2e::ModalityMask::CAM_FRONT;
  if (config_.anchor_mode == AnchorMode::FIXED_TIMER) return 0u;
  // AUTO fallback chain: LIDAR_MAIN (10 Hz) -> CAM_FRONT (10-30 Hz) -> FIXED_TIMER (0).
  if ((enabled & e2e::ModalityMask::LIDAR_MAIN) != 0u) return e2e::ModalityMask::LIDAR_MAIN;
  if ((enabled & e2e::ModalityMask::CAM_FRONT) != 0u) return e2e::ModalityMask::CAM_FRONT;
  return 0u;
}

template <typename T>
bool SensorHubCore::find_closest_within(
  const std::deque<T> & q, uint64_t anchor_ns, uint64_t tolerance_ns, std::size_t & out_idx,
  uint64_t & out_abs_diff_ns)
{
  bool found = false;
  uint64_t best = std::numeric_limits<uint64_t>::max();
  std::size_t best_i = 0;
  for (std::size_t i = 0; i < q.size(); ++i) {
    const uint64_t diff = abs_diff_u64(q[i].mono_stamp_ns, anchor_ns);
    if (diff <= tolerance_ns && diff < best) {
      best = diff;
      best_i = i;
      found = true;
    }
  }
  if (found) {
    out_idx = best_i;
    out_abs_diff_ns = best;
  }
  return found;
}

CompressedLidarPayload SensorHubCore::crop_and_compress_lidar(
  const uint8_t * raw_points, std::size_t raw_bytes, PointFormat fmt, const LidarRoiBounds & roi)
{
  CompressedLidarPayload out;
  out.point_stride = sizeof(PointXYZIRC);
  const std::size_t in_stride = static_cast<std::size_t>(fmt);
  if (raw_points == nullptr || in_stride == 0 || raw_bytes < in_stride) return out;

  std::vector<PointXYZIRC> cropped;
  const std::size_t count = raw_bytes / in_stride;
  cropped.reserve(count);

  for (std::size_t i = 0; i < count; ++i) {
    const uint8_t * ptr = raw_points + i * in_stride;
    PointXYZIRC pt{};
    if (fmt == PointFormat::XYZIRCAEDT_32B) {
      PointXYZIRCAEDT src{};
      std::memcpy(&src, ptr, sizeof(src));
      if (!in_roi(src.x, src.y, src.z, roi)) continue;
      pt.x = src.x;
      pt.y = src.y;
      pt.z = src.z;
      pt.intensity = src.intensity;
      pt.return_type = src.return_type;
      pt.channel = src.channel;
    } else {
      // XYZIRC (16B) and XYZIRCT (20B) share identical leading 16-byte layout.
      std::memcpy(&pt, ptr, sizeof(PointXYZIRC));
      if (!in_roi(pt.x, pt.y, pt.z, roi)) continue;
    }
    cropped.push_back(pt);
  }

  out.num_points = static_cast<uint32_t>(cropped.size());
  out.raw_bytes = static_cast<uint32_t>(cropped.size() * sizeof(PointXYZIRC));
  if (out.raw_bytes == 0) return out;

  uLongf dest_len = ::compressBound(static_cast<uLong>(out.raw_bytes));
  out.zlib_data.resize(static_cast<std::size_t>(dest_len));
  const int zrc = ::compress2(
    out.zlib_data.data(), &dest_len,
    reinterpret_cast<const Bytef *>(cropped.data()),
    static_cast<uLong>(out.raw_bytes), Z_BEST_SPEED);
  if (zrc != Z_OK) {
    out.zlib_data.clear();
    out.compressed_bytes = 0;
    return out;
  }
  out.zlib_data.resize(static_cast<std::size_t>(dest_len));
  out.compressed_bytes = static_cast<uint32_t>(dest_len);
  return out;
}

bool SensorHubCore::decompress_lidar_roi(
  const CompressedLidarPayload & payload, std::vector<PointXYZIRC> & out_points)
{
  out_points.clear();
  if (payload.num_points == 0) return true;
  if (payload.raw_bytes != payload.num_points * sizeof(PointXYZIRC)) return false;

  std::vector<uint8_t> raw(payload.raw_bytes);
  uLongf dest_len = static_cast<uLongf>(payload.raw_bytes);
  const int zrc = ::uncompress(
    raw.data(), &dest_len, payload.zlib_data.data(),
    static_cast<uLong>(payload.compressed_bytes));
  if (zrc != Z_OK || dest_len != payload.raw_bytes) return false;

  out_points.resize(payload.num_points);
  std::memcpy(out_points.data(), raw.data(), payload.raw_bytes);
  return true;
}

bool SensorHubCore::build_frame(
  uint64_t capture_timestamp_ns, uint64_t publish_timestamp_ns,
  e2e::ObservationFrame & out_frame, e2e::LanFramePacket * out_lan_packet,
  bool force_include_calib)
{
  out_frame = e2e::ObservationFrame{};
  const uint32_t enabled = stream_enabled_mask_.load(std::memory_order_acquire);
  uint32_t valid_mask = 0u;

  out_frame.capture_timestamp_ns = capture_timestamp_ns;
  out_frame.publish_timestamp_ns = publish_timestamp_ns;
  out_frame.stream_enabled_mask = enabled;
  out_frame.nav_command = nav_command_.load(std::memory_order_acquire);

  if (out_lan_packet != nullptr) {
    *out_lan_packet = e2e::LanFramePacket{};
    out_lan_packet->capture_timestamp_ns = capture_timestamp_ns;
    out_lan_packet->publish_timestamp_ns = publish_timestamp_ns;
    out_lan_packet->stream_enabled_mask = enabled;
    out_lan_packet->nav_command = out_frame.nav_command;
    out_lan_packet->transport_profile = static_cast<uint8_t>(config_.transport_profile);
  }

  // Ego pose interpolation at capture_timestamp_ns (outside mutex_).
  e2e::EgoStatePayload ego_payload;
  if ((enabled & e2e::ModalityMask::EGO_ODOM) != 0u && odom_ != nullptr) {
    OdomSample sample;
    if (odom_->lookup_pose(capture_timestamp_ns, sample)) {
      sample.T_odom_baselink.to_array(out_frame.T_odom_baselink);
      std::memcpy(out_frame.ego_twist, sample.ego_twist, sizeof(out_frame.ego_twist));
      std::memcpy(out_frame.ego_accel, sample.ego_accel, sizeof(out_frame.ego_accel));
      sample.T_odom_baselink.to_array(ego_payload.T_odom_baselink.data());
      std::copy_n(sample.ego_twist, 6, ego_payload.ego_twist.begin());
      std::copy_n(sample.ego_accel, 3, ego_payload.ego_accel.begin());
      valid_mask |= e2e::ModalityMask::EGO_ODOM;
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  out_frame.frame_id = ++frame_id_counter_;
  out_frame.calib_epoch = calib_epoch_;
  if (out_lan_packet != nullptr) {
    out_lan_packet->frame_id = out_frame.frame_id;
    out_lan_packet->calib_epoch = calib_epoch_;
    if (!calib_bytes_.empty() && (force_include_calib || calib_epoch_ != last_sent_calib_epoch_)) {
      out_lan_packet->add_tlv(e2e::kTlvCalibTable, calib_bytes_);
      last_sent_calib_epoch_ = calib_epoch_;
    }
  }

  // Cameras: never fabricate silent black frames; missing/stale => valid=0 & age_ms=UINT16_MAX.
  for (std::size_t i = 0; i < 8u; ++i) {
    auto & slot = out_frame.cams[i];
    slot.slot_idx = static_cast<uint32_t>(i);
    slot.age_ms = std::numeric_limits<uint16_t>::max();
    const uint32_t bit = cam_bit(i);
    if ((enabled & bit) == 0u) {
      stats_[i].valid = false;
      continue;
    }
    const uint64_t tol = (stats_[i].estimated_fps >= 18.0)
                           ? config_.cam_tolerance_fast_ns
                           : config_.cam_tolerance_10hz_ns;
    std::size_t idx = 0;
    uint64_t diff = 0;
    if (find_closest_within(cam_bufs_[i], capture_timestamp_ns, tol, idx, diff)) {
      const auto & cam = cam_bufs_[i][idx];
      slot.byte_len = static_cast<uint32_t>(cam.data.bytes.size());
      slot.w = cam.data.width;
      slot.h = cam.data.height;
      slot.enc = cam.data.enc;
      slot.age_ms = clamp_age_ms(diff);
      slot.stamp_ns = cam.mono_stamp_ns;
      slot.gpu_handle = cam.data.gpu_handle;
      slot.gpu_offset = cam.data.gpu_offset;
      valid_mask |= bit;
      stats_[i].valid = true;
      stats_[i].last_age_ms = slot.age_ms;

      if (out_lan_packet != nullptr) {
        std::vector<uint8_t> tlv;
        tlv.reserve(18u + cam.data.bytes.size());
        e2e::wire::append_u16(tlv, slot.w);
        e2e::wire::append_u16(tlv, slot.h);
        e2e::wire::append_u16(tlv, slot.enc);
        e2e::wire::append_u16(tlv, slot.age_ms);
        e2e::wire::append_u64(tlv, slot.stamp_ns);
        e2e::wire::append_u32(tlv, static_cast<uint32_t>(cam.data.bytes.size()));
        tlv.insert(tlv.end(), cam.data.bytes.begin(), cam.data.bytes.end());
        out_lan_packet->add_tlv(static_cast<uint8_t>(e2e::kTlvCamBase + i), std::move(tlv));
      }
    } else {
      stats_[i].valid = false;
      stats_[i].last_age_ms = std::numeric_limits<uint16_t>::max();
      ++stats_[i].drop_count;
    }
  }

  // LiDARs: ROI crop + zlib fast compression on LAN packets.
  for (std::size_t i = 0; i < 4u; ++i) {
    auto & slot = out_frame.lidars[i];
    slot.slot_idx = static_cast<uint32_t>(i);
    slot.age_ms = std::numeric_limits<uint16_t>::max();
    const uint32_t bit = (i == 0u) ? e2e::ModalityMask::LIDAR_MAIN : 0u;
    if (i == 0u && (enabled & bit) == 0u) {
      stats_[bit_to_index(bit)].valid = false;
      continue;
    }
    if (lidar_bufs_[i].empty()) {
      if (i == 0u) {
        stats_[bit_to_index(bit)].valid = false;
        stats_[bit_to_index(bit)].last_age_ms = std::numeric_limits<uint16_t>::max();
        ++stats_[bit_to_index(bit)].drop_count;
      }
      continue;
    }
    std::size_t idx = 0;
    uint64_t diff = 0;
    if (find_closest_within(lidar_bufs_[i], capture_timestamp_ns, config_.cam_tolerance_10hz_ns, idx, diff)) {
      const auto & lid = lidar_bufs_[i][idx];
      const std::size_t stride = static_cast<std::size_t>(lid.data.point_format);
      slot.num_pts = (stride > 0) ? static_cast<uint32_t>(lid.data.raw_points.size() / stride) : 0u;
      slot.point_fmt = static_cast<uint32_t>(lid.data.point_format);
      slot.age_ms = clamp_age_ms(diff);
      slot.stamp_ns = lid.mono_stamp_ns;
      slot.gpu_handle = lid.data.gpu_handle;
      slot.gpu_offset = lid.data.gpu_offset;
      if (i == 0u) {
        valid_mask |= bit;
        stats_[bit_to_index(bit)].valid = true;
        stats_[bit_to_index(bit)].last_age_ms = slot.age_ms;
      }
      if (out_lan_packet != nullptr) {
        const auto compressed = crop_and_compress_lidar(
          lid.data.raw_points.data(), lid.data.raw_points.size(),
          lid.data.point_format, config_.lidar_roi);
        out_lan_packet->add_tlv(
          static_cast<uint8_t>(e2e::kTlvLidarBase + i), compressed.encode_tlv());
      }
    } else if (i == 0u) {
      stats_[bit_to_index(bit)].valid = false;
      stats_[bit_to_index(bit)].last_age_ms = std::numeric_limits<uint16_t>::max();
      ++stats_[bit_to_index(bit)].drop_count;
    }
  }

  // Radars: tolerance ±40 ms.
  for (std::size_t i = 0; i < 6u; ++i) {
    auto & slot = out_frame.radars[i];
    slot.age_ms = std::numeric_limits<uint16_t>::max();
    const uint32_t bit = (i == 0u) ? e2e::ModalityMask::RADAR_FRONT : 0u;
    if (i == 0u && (enabled & bit) == 0u) {
      stats_[bit_to_index(bit)].valid = false;
      continue;
    }
    std::size_t idx = 0;
    uint64_t diff = 0;
    if (find_closest_within(radar_bufs_[i], capture_timestamp_ns, config_.radar_tolerance_ns, idx, diff)) {
      const auto & rad = radar_bufs_[i][idx];
      const std::size_t n = std::min<std::size_t>(rad.data.returns.size(), 512u);
      slot.num_returns = static_cast<uint32_t>(n);
      slot.age_ms = clamp_age_ms(diff);
      slot.stamp_ns = rad.mono_stamp_ns;
      for (std::size_t k = 0; k < n; ++k) slot.pts[k] = rad.data.returns[k];
      if (i == 0u) {
        valid_mask |= bit;
        stats_[bit_to_index(bit)].valid = true;
        stats_[bit_to_index(bit)].last_age_ms = slot.age_ms;
      }
      if (out_lan_packet != nullptr) {
        std::vector<uint8_t> tlv;
        tlv.reserve(14u + n * 24u);
        e2e::wire::append_u32(tlv, static_cast<uint32_t>(n));
        e2e::wire::append_u16(tlv, slot.age_ms);
        e2e::wire::append_u64(tlv, slot.stamp_ns);
        for (std::size_t k = 0; k < n; ++k) {
          const auto & p = rad.data.returns[k];
          e2e::wire::append_f32(tlv, p.x);
          e2e::wire::append_f32(tlv, p.y);
          e2e::wire::append_f32(tlv, p.z);
          e2e::wire::append_f32(tlv, p.v_doppler);
          e2e::wire::append_f32(tlv, p.rcs);
          e2e::wire::append_u32(tlv, p.flags);
        }
        out_lan_packet->add_tlv(static_cast<uint8_t>(e2e::kTlvRadarBase + i), std::move(tlv));
      }
    } else if (i == 0u) {
      stats_[bit_to_index(bit)].valid = false;
      stats_[bit_to_index(bit)].last_age_ms = std::numeric_limits<uint16_t>::max();
      ++stats_[bit_to_index(bit)].drop_count;
    }
  }

  // IMU bracket: [capture_timestamp_ns - 100 ms, capture_timestamp_ns] (latest up to 32).
  if ((enabled & e2e::ModalityMask::IMU_DATA) != 0u) {
    const uint64_t win_start =
      (capture_timestamp_ns > config_.imu_window_ns)
        ? (capture_timestamp_ns - config_.imu_window_ns)
        : 0ULL;
    std::vector<e2e::ObservationFrame::ImuSample> collected;
    for (const auto & s : imu_buf_) {
      if (s.stamp_ns >= win_start && s.stamp_ns <= capture_timestamp_ns) {
        collected.push_back(s);
      }
    }
    if (!collected.empty()) {
      const std::size_t start = (collected.size() > 32u) ? (collected.size() - 32u) : 0u;
      uint16_t k = 0;
      for (std::size_t i = start; i < collected.size(); ++i, ++k) {
        out_frame.imu_win[k] = collected[i];
        ego_payload.imu_win.push_back(collected[i]);
      }
      out_frame.imu_count = k;
      valid_mask |= e2e::ModalityMask::IMU_DATA;
      stats_[bit_to_index(e2e::ModalityMask::IMU_DATA)].valid = true;
    } else {
      stats_[bit_to_index(e2e::ModalityMask::IMU_DATA)].valid = false;
    }
  }

  // Optional GNSS goal (±200 ms).
  if ((enabled & e2e::ModalityMask::GNSS_GOAL) != 0u) {
    std::size_t idx = 0;
    uint64_t diff = 0;
    if (find_closest_within(gnss_buf_, capture_timestamp_ns, config_.gnss_tolerance_ns, idx, diff)) {
      const auto & g = gnss_buf_[idx].data;
      out_frame.gnss_goal_odom[0] = g.x_odom;
      out_frame.gnss_goal_odom[1] = g.y_odom;
      out_frame.gnss_goal_odom[2] = g.z_odom;
      ego_payload.gnss_goal_odom = {g.x_odom, g.y_odom, g.z_odom};
      valid_mask |= e2e::ModalityMask::GNSS_GOAL;
      stats_[bit_to_index(e2e::ModalityMask::GNSS_GOAL)].valid = true;
      stats_[bit_to_index(e2e::ModalityMask::GNSS_GOAL)].last_age_ms = clamp_age_ms(diff);
    } else {
      stats_[bit_to_index(e2e::ModalityMask::GNSS_GOAL)].valid = false;
      stats_[bit_to_index(e2e::ModalityMask::GNSS_GOAL)].last_age_ms =
        std::numeric_limits<uint16_t>::max();
    }
  }

  out_frame.modality_valid_mask = valid_mask;
  if (out_lan_packet != nullptr) {
    out_lan_packet->modality_valid_mask = valid_mask;
    out_lan_packet->add_tlv(e2e::kTlvEgoState, ego_payload.encode());
  }

  if (shm_ring_ != nullptr) {
    shm_ring_->publish(out_frame, publish_timestamp_ns);
  }
  return true;
}

bool SensorHubCore::maybe_emit_timer_frame(
  uint64_t now_mono_ns, e2e::ObservationFrame & out_frame, e2e::LanFramePacket * out_lan_packet)
{
  const uint32_t anchor = active_anchor_bit();
  uint64_t capture_ns = 0;
  bool should_emit = false;
  if (anchor == e2e::ModalityMask::LIDAR_MAIN) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!lidar_bufs_[0].empty() && lidar_bufs_[0].back().mono_stamp_ns > last_timer_emit_ns_) {
      capture_ns = lidar_bufs_[0].back().mono_stamp_ns;
      last_timer_emit_ns_ = capture_ns;
      should_emit = true;
    }
  } else if (anchor == e2e::ModalityMask::CAM_FRONT) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cam_bufs_[0].empty() && cam_bufs_[0].back().mono_stamp_ns > last_timer_emit_ns_) {
      capture_ns = cam_bufs_[0].back().mono_stamp_ns;
      last_timer_emit_ns_ = capture_ns;
      should_emit = true;
    }
  } else {
    // Fixed timer fallback when neither LIDAR_MAIN nor CAM_FRONT is enabled.
    std::lock_guard<std::mutex> lock(mutex_);
    if (last_timer_emit_ns_ == 0 ||
        now_mono_ns >= last_timer_emit_ns_ + config_.fixed_timer_period_ns) {
      capture_ns = now_mono_ns;
      last_timer_emit_ns_ = now_mono_ns;
      should_emit = true;
    }
  }
  return should_emit ? build_frame(capture_ns, now_mono_ns, out_frame, out_lan_packet) : false;
}

StreamStats SensorHubCore::stream_stats(uint32_t modality_bit) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_[bit_to_index(modality_bit)];
}

}  // namespace e2e::sensor_hub
