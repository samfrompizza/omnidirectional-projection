#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

#include "core/frame.hpp"

namespace omni {

// Fixed set of preallocated frame buffers. Slots are handed out by index so
// that no allocation happens while streaming.
class FramePool {
 public:
  FramePool(int slots, int width, int height, PixelFormat fmt);

  // Returns a slot index, or -1 when every slot is in use.
  int acquire();

  void release(int index);

  Frame& at(int index);
  const Frame& at(int index) const;

  int capacity() const { return static_cast<int>(slots_.size()); }

 private:
  struct Slot {
    std::vector<uint8_t> storage;
    Frame frame;
    std::atomic<bool> in_use{false};

    Slot() = default;
    Slot(const Slot&) = delete;
    Slot& operator=(const Slot&) = delete;
    // std::atomic is not movable, so these are spelled out so std::vector can
    // relocate Slot objects during resize without invoking a deleted copy.
    Slot(Slot&& other) noexcept
        : storage(std::move(other.storage)),
          frame(other.frame),
          in_use(other.in_use.load(std::memory_order_relaxed)) {}
    Slot& operator=(Slot&& other) noexcept {
      storage = std::move(other.storage);
      frame = other.frame;
      in_use.store(other.in_use.load(std::memory_order_relaxed),
                   std::memory_order_relaxed);
      return *this;
    }
  };

  std::vector<Slot> slots_;
};

}  // namespace omni
