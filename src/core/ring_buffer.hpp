#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace omni {

// Single-producer single-consumer fixed-capacity FIFO queue. The producer
// owns head_ and the consumer owns tail_; neither thread ever writes the
// other's index, so the queue is race-free by construction and needs no
// lock and no sequence numbers.
//
// Overflow policy: drop-newest. When the buffer is full, push() discards the
// incoming value, counts it in dropped(), and returns false. The producer
// must never advance tail_ (that is the consumer's pointer), and rejecting
// the newest value is the only way to stay bounded without touching it.
// A consumer that falls behind therefore sees a FIFO stream with gaps, and
// received + dropped == pushed holds exactly.
template <typename T, size_t N>
class RingBuffer {
 public:
  static_assert(N >= 2, "RingBuffer needs at least two slots");

  // Producer side. Returns false when the buffer is full (value dropped).
  bool push(const T& value) {
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t tail = tail_.load(std::memory_order_acquire);
    if (head - tail >= N) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    slots_[head % N] = value;
    head_.store(head + 1, std::memory_order_release);
    return true;
  }

  // Consumer side. Returns false when empty.
  bool pop(T& out) {
    const size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    out = slots_[tail % N];
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }

  // Occupancy. Safe on the producer or consumer thread; a third thread may
  // observe a transient value, so this is guarded against underflow.
  size_t size() const {
    const size_t head = head_.load(std::memory_order_acquire);
    const size_t tail = tail_.load(std::memory_order_acquire);
    return head >= tail ? head - tail : 0;
  }

  size_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

  // Reset the queue to empty and zero the drop counter. Call only when both
  // the producer and consumer threads have stopped (single-threaded access).
  void clear() {
    head_.store(0, std::memory_order_relaxed);
    tail_.store(0, std::memory_order_relaxed);
    dropped_.store(0, std::memory_order_relaxed);
  }

 private:
  std::array<T, N> slots_{};
  std::atomic<size_t> head_{0};  // producer writes, consumer reads
  std::atomic<size_t> tail_{0};  // consumer writes, producer reads
  std::atomic<size_t> dropped_{0};
};

}  // namespace omni
