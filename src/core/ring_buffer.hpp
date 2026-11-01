#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace omni {

// Single-producer single-consumer ring buffer with drop-oldest overflow. When
// full, push() overwrites the oldest entry and counts it in dropped(), so a
// slow consumer never blocks the producer and never falls progressively behind.
// head_/tail_ are monotonic counters (never wrapped); the modulo N is applied
// only when indexing slots_, so the buffer holds a full N entries.
template <typename T, size_t N>
class RingBuffer {
 public:
  static_assert(N >= 2, "RingBuffer needs at least two slots");

  bool push(const T& value) {
    const size_t head = head_.load(std::memory_order_relaxed);
    if (head - tail_.load(std::memory_order_acquire) == N) {
      // Full: drop the oldest entry before writing.
      tail_.fetch_add(1, std::memory_order_relaxed);
      dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    slots_[head % N] = value;
    head_.store(head + 1, std::memory_order_release);
    return true;
  }

  bool pop(T& out) {
    if (head_ == tail_) {
      return false;
    }
    out = slots_[tail_ % N];
    tail_.fetch_add(1, std::memory_order_release);
    return true;
  }

  size_t size() const {
    return head_.load(std::memory_order_acquire) -
           tail_.load(std::memory_order_acquire);
  }

  size_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

 private:
  std::array<T, N> slots_{};
  std::atomic<size_t> head_{0};
  std::atomic<size_t> tail_{0};
  std::atomic<size_t> dropped_{0};
};

}  // namespace omni
