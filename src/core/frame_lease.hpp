#pragma once
#include <memory>
#include <utility>

#include "core/frame_pool.hpp"
namespace omni {
// Exclusive slot ownership; the pool survives a stop/restart until all leases
// end.
class FrameLease {
 public:
  FrameLease() = default;
  FrameLease(std::shared_ptr<FramePool> pool, int slot)
      : pool_(std::move(pool)), slot_(slot) {}
  ~FrameLease() { reset(); }
  FrameLease(const FrameLease&) = delete;
  FrameLease& operator=(const FrameLease&) = delete;
  FrameLease(FrameLease&& other) noexcept { swap(other); }
  FrameLease& operator=(FrameLease&& other) noexcept {
    if (this != &other) {
      reset();
      swap(other);
    }
    return *this;
  }
  explicit operator bool() const { return pool_ && slot_ >= 0; }
  Frame& frame() { return pool_->at(slot_); }
  const Frame& frame() const { return pool_->at(slot_); }
  void reset() {
    if (pool_ && slot_ >= 0) pool_->release(slot_);
    slot_ = -1;
    pool_.reset();
  }

 private:
  void swap(FrameLease& o) noexcept {
    pool_.swap(o.pool_);
    std::swap(slot_, o.slot_);
  }
  std::shared_ptr<FramePool> pool_;
  int slot_ = -1;
};
}  // namespace omni
