#ifndef E2E_SENSOR_HUB__SHM_RING_HPP_
#define E2E_SENSOR_HUB__SHM_RING_HPP_

#include <e2e_proto/e2e_proto.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>

namespace e2e::sensor_hub
{

constexpr uint32_t kShmRingMagic = 0x45324553u;  // "E2ES"
constexpr uint16_t kShmRingVersion = 1u;
constexpr std::size_t kShmSlotCount = 8u;

enum class ShmSlotState : uint32_t
{
  FREE = 0,
  WRITING = 1,
  READY = 2,
};

struct alignas(64) ShmRingHeader
{
  uint32_t magic{kShmRingMagic};
  uint16_t version{kShmRingVersion};
  uint16_t slot_count{static_cast<uint16_t>(kShmSlotCount)};
  uint64_t frame_struct_size{sizeof(e2e::ObservationFrame)};
  std::atomic<uint64_t> write_seq{0};
  std::atomic<uint64_t> dropped_write_count{0};
  std::atomic<uint32_t> stream_enabled_mask{0};
  uint8_t pad[20]{};
};

struct alignas(64) ShmSlot
{
  std::atomic<uint64_t> seq{0};
  std::atomic<uint32_t> state{static_cast<uint32_t>(ShmSlotState::FREE)};
  std::atomic<uint32_t> reader_refcount{0};
  std::atomic<uint64_t> lease_deadline_ns{0};
  uint8_t pad[40]{};
  e2e::ObservationFrame frame{};
};

struct alignas(64) ShmRingLayout
{
  ShmRingHeader header;
  ShmSlot slots[kShmSlotCount];
};

static_assert(std::atomic<uint64_t>::is_always_lock_free, "64-bit atomics must be lock-free");
static_assert(std::atomic<uint32_t>::is_always_lock_free, "32-bit atomics must be lock-free");

class ShmObservationRing;

/// RAII reader guard holding a refcounted lease on one ObservationFrame slot.
class ShmReadGuard
{
public:
  ShmReadGuard() = default;
  ~ShmReadGuard();

  ShmReadGuard(const ShmReadGuard &) = delete;
  ShmReadGuard & operator=(const ShmReadGuard &) = delete;
  ShmReadGuard(ShmReadGuard && other) noexcept;
  ShmReadGuard & operator=(ShmReadGuard && other) noexcept;

  explicit operator bool() const { return slot_ != nullptr; }
  const e2e::ObservationFrame * get() const { return slot_ ? &slot_->frame : nullptr; }
  const e2e::ObservationFrame & operator*() const { return slot_->frame; }
  const e2e::ObservationFrame * operator->() const { return &slot_->frame; }
  uint64_t seq() const { return seq_; }

  void release();

private:
  friend class ShmObservationRing;
  ShmReadGuard(ShmSlot * slot, uint64_t seq) : slot_(slot), seq_(seq) {}

  ShmSlot * slot_{nullptr};
  uint64_t seq_{0};
};

struct ShmRingOptions
{
  std::string shm_name{"/e2e_obs_ring"};
  bool create{true};
  bool unlink_on_close{false};
  uint64_t default_lease_ttl_ns{200000000ULL};  // 200 ms reader lease
};

/// POSIX /dev/shm 8-slot SPMC lock-free ring buffer with reader refcount & lease expiration.
class ShmObservationRing
{
public:
  ShmObservationRing() = default;
  ~ShmObservationRing();

  ShmObservationRing(const ShmObservationRing &) = delete;
  ShmObservationRing & operator=(const ShmObservationRing &) = delete;

  bool open(const ShmRingOptions & options, std::string * error = nullptr);
  void close();
  bool is_open() const { return layout_ != nullptr; }
  const std::string & shm_name() const { return options_.shm_name; }

  /// Publishes frame into the next slot whose reader lease is free or expired.
  /// Returns false if all 8 slots hold live unexpired reader leases (increments dropped_write_count).
  bool publish(const e2e::ObservationFrame & frame, uint64_t now_ns, uint64_t * out_seq = nullptr);

  /// Acquires the latest committed READY slot with an active refcounted lease.
  ShmReadGuard acquire_latest(uint64_t now_ns, uint64_t lease_ttl_ns = 0);

  /// Acquires a specific slot index if READY (useful for multi-reader testing & deterministic replay).
  ShmReadGuard acquire_seq(uint64_t target_seq, uint64_t now_ns, uint64_t lease_ttl_ns = 0);

  void set_stream_enabled_mask(uint32_t mask);
  uint32_t stream_enabled_mask() const;
  uint64_t latest_seq() const;
  uint64_t dropped_write_count() const;

  static bool unlink_segment(const std::string & shm_name);

private:
  ShmRingOptions options_;
  int fd_{-1};
  ShmRingLayout * layout_{nullptr};
  std::size_t mapped_bytes_{0};
  std::size_t write_cursor_{0};
};

}  // namespace e2e::sensor_hub

#endif  // E2E_SENSOR_HUB__SHM_RING_HPP_
