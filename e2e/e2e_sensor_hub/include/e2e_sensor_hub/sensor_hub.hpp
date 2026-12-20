#ifndef E2E_SENSOR_HUB__SENSOR_HUB_HPP_
#define E2E_SENSOR_HUB__SENSOR_HUB_HPP_

#include "e2e_sensor_hub/local_odom_integrator.hpp"
#include "e2e_sensor_hub/shm_ring.hpp"

#include <e2e_proto/e2e_proto.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace e2e::sensor_hub
{

enum class AnchorMode : uint8_t
{
  AUTO = 0,         // LIDAR_MAIN -> fallback CAM_FRONT -> FIXED_TIMER
  LIDAR_MAIN = 1,
  CAM_FRONT = 2,
  FIXED_TIMER = 3,
};

enum class ClockDomain : uint8_t
{
  MONOTONIC_HOST = 0,
  UNIX_EPOCH = 1,
  SENSOR_HW_OFFSET = 2,
};

enum class PointFormat : uint32_t
{
  XYZIRC_16B = 16,
  XYZIRCT_20B = 20,
  XYZIRCAEDT_32B = 32,
};

#pragma pack(push, 1)
struct PointXYZIRC
{
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  uint8_t intensity{0};
  uint8_t return_type{0};
  uint16_t channel{0};
};
static_assert(sizeof(PointXYZIRC) == 16);

struct PointFieldSpec
{
  std::string name;
  uint32_t offset{0};
  uint8_t datatype{0};  // matches sensor_msgs::msg::PointField (INT8=1..FLOAT64=8)
};

struct PointXYZIRCAEDT
{
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  uint8_t intensity{0};
  uint8_t return_type{0};
  uint16_t channel{0};
  float azimuth{0.0f};
  float elevation{0.0f};
  float distance{0.0f};
  uint32_t time_stamp{0};
};
static_assert(sizeof(PointXYZIRCAEDT) == 32);
#pragma pack(pop)

struct LidarRoiBounds
{
  float min_x{-50.0f};
  float max_x{80.0f};
  float min_y{-40.0f};
  float max_y{40.0f};
  float min_z{-3.0f};
  float max_z{5.0f};
};

struct CameraInput
{
  uint8_t cam_idx{0};
  uint64_t stamp_ns{0};
  uint16_t width{0};
  uint16_t height{0};
  uint16_t enc{0};  // 0=RAW_BGR8, 1=NVJPEG_Q90, 2=NVJPEG_Q95, 3=NVJPEG_Q80_HALF
  std::vector<uint8_t> bytes;
  e2e::CudaIpcHandleBytes gpu_handle{};
  uint64_t gpu_offset{0};
};

struct LidarInput
{
  uint8_t lidar_idx{0};
  uint64_t stamp_ns{0};
  PointFormat point_format{PointFormat::XYZIRC_16B};
  std::vector<uint8_t> raw_points;
  e2e::CudaIpcHandleBytes gpu_handle{};
  uint64_t gpu_offset{0};
};

struct RadarInput
{
  uint8_t radar_idx{0};
  uint64_t stamp_ns{0};
  std::vector<e2e::ObservationFrame::RadarPoint> returns;
};

struct GnssGoalInput
{
  uint64_t stamp_ns{0};
  float x_odom{0.0f};
  float y_odom{0.0f};
  float z_odom{0.0f};
};

struct StreamStats
{
  uint64_t rx_count{0};
  uint64_t drop_count{0};
  uint16_t last_age_ms{std::numeric_limits<uint16_t>::max()};
  double estimated_fps{0.0};
  bool valid{false};
};

struct SensorHubConfig
{
  AnchorMode anchor_mode{AnchorMode::AUTO};
  uint32_t initial_enabled_mask{
    e2e::ModalityMask::ALL_CAMS_6 | e2e::ModalityMask::LIDAR_MAIN |
    e2e::ModalityMask::RADAR_FRONT | e2e::ModalityMask::IMU_DATA |
    e2e::ModalityMask::EGO_ODOM};
  uint64_t cam_tolerance_10hz_ns{50000000ULL};   // ±50 ms
  uint64_t cam_tolerance_fast_ns{25000000ULL};   // ±25 ms (for >= 20 Hz cameras)
  uint64_t radar_tolerance_ns{40000000ULL};      // ±40 ms
  uint64_t imu_window_ns{100000000ULL};          // [t_c - 100 ms, t_c]
  uint64_t gnss_tolerance_ns{200000000ULL};      // ±200 ms
  uint64_t fixed_timer_period_ns{100000000ULL};  // 10 Hz fallback
  uint64_t max_skew_wait_ns{15000000ULL};        // 15 ms trailing wait
  std::size_t per_stream_ring_cap{16};
  LidarRoiBounds lidar_roi{};
  e2e::TransportProfile transport_profile{e2e::TransportProfile::LAN_NVJPEG_Q90};
};

struct CompressedLidarPayload
{
  uint32_t num_points{0};
  uint32_t point_stride{sizeof(PointXYZIRC)};
  uint32_t raw_bytes{0};
  uint32_t compressed_bytes{0};
  std::vector<uint8_t> zlib_data;

  std::vector<uint8_t> encode_tlv() const;
  static bool decode_tlv(const uint8_t * data, std::size_t len, CompressedLidarPayload & out);
};

/// Multi-modal anchor-based soft-sync hub producing ObservationFrame (local POSIX shm)
/// and compressed LanFramePacket ("E2EF" binary wire codec).
class SensorHubCore
{
public:
  explicit SensorHubCore(
    SensorHubConfig config = {}, LocalOdomIntegrator * odom = nullptr,
    ShmObservationRing * shm_ring = nullptr);

  void set_stream_enabled_mask(uint32_t mask);
  void set_stream_enabled(uint32_t modality_bit, bool enabled);
  uint32_t stream_enabled_mask() const;

  void set_nav_command(e2e::NavCommand cmd);
  void set_calib_table(uint32_t calib_epoch, std::vector<uint8_t> calib_bytes);

  /// Normalizes incoming sensor timestamp to Host CLOCK_MONOTONIC ns (prevents clock skew).
  uint64_t normalize_timestamp_ns(
    uint32_t stream_key, uint64_t sensor_stamp_ns, uint64_t arrival_mono_ns, ClockDomain domain);

  void push_camera(const CameraInput & cam, uint64_t arrival_mono_ns);
  void push_lidar(const LidarInput & lidar, uint64_t arrival_mono_ns);
  void push_radar(const RadarInput & radar, uint64_t arrival_mono_ns);
  void push_imu(const e2e::ObservationFrame::ImuSample & imu, uint64_t arrival_mono_ns);
  void push_gnss_goal(const GnssGoalInput & gnss, uint64_t arrival_mono_ns);

  /// Returns the currently active anchor bit based on AnchorMode & dynamic stream_enabled_mask.
  uint32_t active_anchor_bit() const;

  /// Attempts to assemble an ObservationFrame at anchor_stamp_ns (or fixed-timer tick).
  bool build_frame(
    uint64_t capture_timestamp_ns, uint64_t publish_timestamp_ns,
    e2e::ObservationFrame & out_frame, e2e::LanFramePacket * out_lan_packet = nullptr,
    bool force_include_calib = false);

  /// Convenience timer tick: emits when FIXED_TIMER anchor is active or anchor_stamp is due.
  bool maybe_emit_timer_frame(
    uint64_t now_mono_ns, e2e::ObservationFrame & out_frame,
    e2e::LanFramePacket * out_lan_packet = nullptr);

  /// Crops PointXYZIRC / PointXYZIRCT / PointXYZIRCAEDT points to ROI and compresses via zlib (Z_BEST_SPEED).
  static CompressedLidarPayload crop_and_compress_lidar(
    const uint8_t * raw_points, std::size_t raw_bytes, PointFormat fmt,
    const LidarRoiBounds & roi);
  static bool decompress_lidar_roi(
    const CompressedLidarPayload & payload, std::vector<PointXYZIRC> & out_points);

  /// Converts a generic ROS PointCloud2 buffer into packed PointXYZIRC (16 B/pt),
  /// skipping points with non-finite x/y/z coordinates.
  static std::vector<uint8_t> convert_pointcloud2_to_xyzirc(
    const uint8_t * data, std::size_t data_bytes, uint32_t point_step,
    const std::vector<PointFieldSpec> & fields);

  /// Pure C++ quaternion/rigid-transform helpers (avoids tf2_geometry_msgs distro drift).
  static std::array<double, 3> rotate_vec_quat(
    double qx, double qy, double qz, double qw, double vx, double vy, double vz);
  static std::array<double, 3> transform_point_quat(
    double tx, double ty, double tz, double qx, double qy, double qz, double qw,
    double px, double py, double pz);
  /// Returns quaternion as {qx, qy, qz, qw}.
  static std::array<double, 4> rpy_to_quat(double roll, double pitch, double yaw);

  /// Serializes current hub/stream/odom status into a compact JSON string.
  std::string build_status_json(uint64_t now_mono_ns) const;

  StreamStats stream_stats(uint32_t modality_bit) const;
  uint64_t emitted_frame_count() const { return frame_id_counter_; }

private:
  struct ClockOffsetState
  {
    bool initialized{false};
    int64_t offset_ns{0};  // host_mono_ns - sensor_stamp_ns
  };

  struct BufferedCam
  {
    CameraInput data;
    uint64_t mono_stamp_ns{0};
    uint64_t arrival_mono_ns{0};
  };

  struct BufferedLidar
  {
    LidarInput data;
    uint64_t mono_stamp_ns{0};
    uint64_t arrival_mono_ns{0};
  };

  struct BufferedRadar
  {
    RadarInput data;
    uint64_t mono_stamp_ns{0};
  };

  struct BufferedGnss
  {
    GnssGoalInput data;
    uint64_t mono_stamp_ns{0};
  };

  template <typename T>
  static bool find_closest_within(
    const std::deque<T> & q, uint64_t anchor_ns, uint64_t tolerance_ns, std::size_t & out_idx,
    uint64_t & out_abs_diff_ns);

  static uint16_t clamp_age_ms(uint64_t diff_ns);
  static uint32_t cam_bit(std::size_t idx);
  void record_rx_stat_locked(uint32_t bit, uint64_t mono_stamp_ns);

  SensorHubConfig config_;
  LocalOdomIntegrator * odom_{nullptr};
  ShmObservationRing * shm_ring_{nullptr};

  std::atomic<uint32_t> stream_enabled_mask_{0};
  std::atomic<uint8_t> nav_command_{static_cast<uint8_t>(e2e::NavCommand::STRAIGHT)};
  std::atomic<uint64_t> frame_id_counter_{0};
  uint64_t last_timer_emit_ns_{0};
  uint64_t last_emitted_anchor_ns_{0};
  uint64_t pending_anchor_stamp_ns_{0};
  uint64_t pending_anchor_arrival_ns_{0};
  uint32_t pending_anchor_bit_{0};
  uint32_t last_valid_mask_{0};

  mutable std::mutex mutex_;
  uint32_t calib_epoch_{0};
  uint32_t last_sent_calib_epoch_{0};
  std::vector<uint8_t> calib_bytes_;

  std::array<std::deque<BufferedCam>, 8> cam_bufs_;
  std::array<std::deque<BufferedLidar>, 4> lidar_bufs_;
  std::array<std::deque<BufferedRadar>, 6> radar_bufs_;
  std::deque<e2e::ObservationFrame::ImuSample> imu_buf_;
  std::deque<BufferedGnss> gnss_buf_;

  ClockOffsetState unix_clock_offset_{};
  std::array<ClockOffsetState, 32> clock_offsets_{};
  std::array<StreamStats, 32> stats_{};
  std::array<uint64_t, 32> last_rx_stamp_{};
};

}  // namespace e2e::sensor_hub

#endif  // E2E_SENSOR_HUB__SENSOR_HUB_HPP_
