#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace omni {

// Rolling window of latency samples with percentile queries. Not thread safe;
// each stage owns its own timer and the UI reads a snapshot.
class StageTimer {
 public:
  static constexpr size_t kWindow = 256;

  void add(int64_t ns);
  int64_t percentile(double p) const;
  double mean() const;
  size_t count() const { return count_; }
  void reset();

 private:
  std::array<int64_t, kWindow> samples_{};
  size_t count_ = 0;
  size_t next_ = 0;
};

}  // namespace omni
