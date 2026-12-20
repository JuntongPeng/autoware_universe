#include "e2e_sensor_hub/shm_ring.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <new>

namespace e2e::sensor_hub
{

ShmReadGuard::~ShmReadGuard()
{
  release();
}

ShmReadGuard::ShmReadGuard(ShmReadGuard && other) noexcept
: slot_(other.slot_), seq_(other.seq_)
{
  other.slot_ = nullptr;
  other.seq_ = 0;
}

ShmReadGuard & ShmReadGuard::operator=(ShmReadGuard && other) noexcept
{
  if (this != &other) {
    release();
    slot_ = other.slot_;
    seq_ = other.seq_;
    other.slot_ = nullptr;
    other.seq_ = 0;
  }
  return *this;
}

void ShmReadGuard::release()
{
  if (slot_ != nullptr) {
    const uint32_t prev = slot_->reader_refcount.fetch_sub(1U, std::memory_order_acq_rel);
    if (prev == 0U) {
      // Defensive guard against underflow if an expired lease was forcibly reclaimed by writer.
      slot_->reader_refcount.store(0U, std::memory_order_release);
    }
    slot_ = nullptr;
    seq_ = 0;
  }
}

ShmObservationRing::~ShmObservationRing()
{
  close();
}

bool ShmObservationRing::open(const ShmRingOptions & options, std::string * error)
{
  close();
  options_ = options;
  if (options_.shm_name.empty() || options_.shm_name.front() != '/') {
    if (error) *error = "shm_name must start with '/'";
    return false;
  }

  mapped_bytes_ = sizeof(ShmRingLayout);
  const int flags = options_.create ? (O_CREAT | O_RDWR) : O_RDWR;
  fd_ = ::shm_open(options_.shm_name.c_str(), flags, 0666);
  if (fd_ < 0) {
    if (error) *error = std::string("shm_open failed: ") + std::strerror(errno);
    return false;
  }

  bool needs_init = false;
  struct stat st{};
  if (::fstat(fd_, &st) != 0) {
    if (error) *error = std::string("fstat failed: ") + std::strerror(errno);
    close();
    return false;
  }
  if (options_.create && static_cast<std::size_t>(st.st_size) != mapped_bytes_) {
    if (::ftruncate(fd_, static_cast<off_t>(mapped_bytes_)) != 0) {
      if (error) *error = std::string("ftruncate failed: ") + std::strerror(errno);
      close();
      return false;
    }
    needs_init = true;
  } else if (!options_.create && static_cast<std::size_t>(st.st_size) < mapped_bytes_) {
    if (error) *error = "Existing shm segment is smaller than ShmRingLayout";
    close();
    return false;
  }

  void * ptr = ::mmap(nullptr, mapped_bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
  if (ptr == MAP_FAILED) {
    if (error) *error = std::string("mmap failed: ") + std::strerror(errno);
    close();
    return false;
  }

  layout_ = static_cast<ShmRingLayout *>(ptr);
  if (needs_init || layout_->header.magic != kShmRingMagic ||
      layout_->header.frame_struct_size != sizeof(e2e::ObservationFrame)) {
    if (!options_.create) {
      if (error) *error = "Existing shm ring header magic/size mismatch";
      close();
      return false;
    }
    new (layout_) ShmRingLayout();
  } else if (options_.create) {
    // Recover any slots left in WRITING state by a previously crashed writer process.
    for (std::size_t i = 0; i < kShmSlotCount; ++i) {
      ShmSlot & slot = layout_->slots[i];
      if (slot.state.load(std::memory_order_acquire) ==
          static_cast<uint32_t>(ShmSlotState::WRITING)) {
        slot.reader_refcount.store(0U, std::memory_order_release);
        slot.lease_deadline_ns.store(0ULL, std::memory_order_release);
        slot.state.store(static_cast<uint32_t>(ShmSlotState::FREE), std::memory_order_release);
      }
    }
  }
  write_cursor_ = static_cast<std::size_t>(
    layout_->header.write_seq.load(std::memory_order_acquire) % kShmSlotCount);
  return true;
}

void ShmObservationRing::close()
{
  if (layout_ != nullptr) {
    ::munmap(layout_, mapped_bytes_);
    layout_ = nullptr;
  }
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  if (options_.unlink_on_close && !options_.shm_name.empty()) {
    ::shm_unlink(options_.shm_name.c_str());
    options_.unlink_on_close = false;
  }
  mapped_bytes_ = 0;
}

bool ShmObservationRing::unlink_segment(const std::string & shm_name)
{
  return ::shm_unlink(shm_name.c_str()) == 0;
}

bool ShmObservationRing::publish(
  const e2e::ObservationFrame & frame, uint64_t now_ns, uint64_t * out_seq)
{
  if (layout_ == nullptr) return false;

  for (std::size_t attempt = 0; attempt < kShmSlotCount; ++attempt) {
    const std::size_t idx = (write_cursor_ + attempt) % kShmSlotCount;
    ShmSlot & slot = layout_->slots[idx];

    const uint32_t refs = slot.reader_refcount.load(std::memory_order_acquire);
    const uint64_t deadline = slot.lease_deadline_ns.load(std::memory_order_acquire);
    if (refs > 0U && now_ns < deadline) {
      continue;  // Slot protected by live reader lease.
    }

    // Reclaim expired lease if any reader crashed while holding it.
    if (refs > 0U && now_ns >= deadline) {
      slot.reader_refcount.store(0U, std::memory_order_release);
    }

    uint32_t expected_state = slot.state.load(std::memory_order_acquire);
    if (expected_state == static_cast<uint32_t>(ShmSlotState::WRITING)) {
      continue;
    }
    if (!slot.state.compare_exchange_strong(
          expected_state, static_cast<uint32_t>(ShmSlotState::WRITING),
          std::memory_order_acq_rel)) {
      continue;
    }

    // Re-check refcount after claiming WRITING to prevent racing a reader that arrived just before.
    if (slot.reader_refcount.load(std::memory_order_acquire) > 0U &&
        now_ns < slot.lease_deadline_ns.load(std::memory_order_acquire)) {
      slot.state.store(static_cast<uint32_t>(ShmSlotState::READY), std::memory_order_release);
      continue;
    }

    const uint64_t new_seq = layout_->header.write_seq.fetch_add(1ULL, std::memory_order_acq_rel) + 1ULL;
    std::memcpy(&slot.frame, &frame, sizeof(e2e::ObservationFrame));
    slot.seq.store(new_seq, std::memory_order_release);
    slot.lease_deadline_ns.store(0ULL, std::memory_order_release);
    slot.state.store(static_cast<uint32_t>(ShmSlotState::READY), std::memory_order_release);

    write_cursor_ = (idx + 1U) % kShmSlotCount;
    if (out_seq) *out_seq = new_seq;
    return true;
  }

  layout_->header.dropped_write_count.fetch_add(1ULL, std::memory_order_relaxed);
  return false;
}

ShmReadGuard ShmObservationRing::acquire_latest(uint64_t now_ns, uint64_t lease_ttl_ns)
{
  if (layout_ == nullptr) return {};
  if (lease_ttl_ns == 0) lease_ttl_ns = options_.default_lease_ttl_ns;

  for (int retry = 0; retry < 8; ++retry) {
    ShmSlot * best_slot = nullptr;
    uint64_t best_seq = 0;
    for (std::size_t i = 0; i < kShmSlotCount; ++i) {
      ShmSlot & s = layout_->slots[i];
      if (s.state.load(std::memory_order_acquire) != static_cast<uint32_t>(ShmSlotState::READY)) {
        continue;
      }
      const uint64_t sq = s.seq.load(std::memory_order_acquire);
      if (sq > best_seq) {
        best_seq = sq;
        best_slot = &s;
      }
    }
    if (best_slot == nullptr) return {};

    // Extend lease via CAS-max BEFORE incrementing refcount + verifying state/seq.
    const uint64_t new_deadline = now_ns + lease_ttl_ns;
    uint64_t cur_deadline = best_slot->lease_deadline_ns.load(std::memory_order_acquire);
    while (new_deadline > cur_deadline &&
           !best_slot->lease_deadline_ns.compare_exchange_weak(
             cur_deadline, new_deadline, std::memory_order_acq_rel)) {
    }
    best_slot->reader_refcount.fetch_add(1U, std::memory_order_acq_rel);
    const bool ok =
      best_slot->state.load(std::memory_order_acquire) == static_cast<uint32_t>(ShmSlotState::READY) &&
      best_slot->seq.load(std::memory_order_acquire) == best_seq;
    if (ok) {
      return ShmReadGuard(best_slot, best_seq);
    }
    best_slot->reader_refcount.fetch_sub(1U, std::memory_order_acq_rel);
  }
  return {};
}

ShmReadGuard ShmObservationRing::acquire_seq(
  uint64_t target_seq, uint64_t now_ns, uint64_t lease_ttl_ns)
{
  if (layout_ == nullptr || target_seq == 0) return {};
  if (lease_ttl_ns == 0) lease_ttl_ns = options_.default_lease_ttl_ns;

  for (std::size_t i = 0; i < kShmSlotCount; ++i) {
    ShmSlot & s = layout_->slots[i];
    if (s.state.load(std::memory_order_acquire) != static_cast<uint32_t>(ShmSlotState::READY)) {
      continue;
    }
    if (s.seq.load(std::memory_order_acquire) != target_seq) {
      continue;
    }
    const uint64_t new_deadline = now_ns + lease_ttl_ns;
    uint64_t cur_deadline = s.lease_deadline_ns.load(std::memory_order_acquire);
    while (new_deadline > cur_deadline &&
           !s.lease_deadline_ns.compare_exchange_weak(
             cur_deadline, new_deadline, std::memory_order_acq_rel)) {
    }
    s.reader_refcount.fetch_add(1U, std::memory_order_acq_rel);
    const bool ok =
      s.state.load(std::memory_order_acquire) == static_cast<uint32_t>(ShmSlotState::READY) &&
      s.seq.load(std::memory_order_acquire) == target_seq;
    if (ok) {
      return ShmReadGuard(&s, target_seq);
    }
    s.reader_refcount.fetch_sub(1U, std::memory_order_acq_rel);
  }
  return {};
}

void ShmObservationRing::set_stream_enabled_mask(uint32_t mask)
{
  if (layout_ != nullptr) {
    layout_->header.stream_enabled_mask.store(mask, std::memory_order_release);
  }
}

uint32_t ShmObservationRing::stream_enabled_mask() const
{
  return layout_ ? layout_->header.stream_enabled_mask.load(std::memory_order_acquire) : 0U;
}

uint64_t ShmObservationRing::latest_seq() const
{
  return layout_ ? layout_->header.write_seq.load(std::memory_order_acquire) : 0ULL;
}

uint64_t ShmObservationRing::dropped_write_count() const
{
  return layout_ ? layout_->header.dropped_write_count.load(std::memory_order_acquire) : 0ULL;
}

}  // namespace e2e::sensor_hub
