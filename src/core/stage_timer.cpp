#include "core/stage_timer.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace omni {

void StageTimer::add(int64_t ns) {
  samples_[next_] = ns;
  next_ = (next_ + 1) % kWindow;
  if (count_ < kWindow) {
    ++count_;
  }
}

int64_t StageTimer::percentile(double p) const {
  if (count_ == 0) {
    return 0;
  }
  std::vector<int64_t> sorted(samples_.begin(),
                              samples_.begin() + static_cast<long>(count_));
  std::sort(sorted.begin(), sorted.end());
  const double clamped = std::min(1.0, std::max(0.0, p));
  // Nearest-rank: ceil(p*N) is 1-indexed; shift to 0-indexed with a floor of 0.
  size_t rank = static_cast<size_t>(
      std::ceil(clamped * static_cast<double>(sorted.size())));
  if (rank == 0) {
    rank = 1;
  }
  rank -= 1;
  return sorted[rank];
}

double StageTimer::mean() const {
  if (count_ == 0) {
    return 0.0;
  }
  int64_t total = 0;
  for (size_t i = 0; i < count_; ++i) {
    total += samples_[i];
  }
  return static_cast<double>(total) / static_cast<double>(count_);
}

void StageTimer::reset() {
  count_ = 0;
  next_ = 0;
}

}  // namespace omni
