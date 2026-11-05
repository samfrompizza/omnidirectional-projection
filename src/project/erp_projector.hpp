#pragma once

#include <atomic>
#include <cstddef>
#include <mutex>

#include "project/map_builder.hpp"
#include "project/projector.hpp"

namespace omni {

// CPU implementation. Remap tables are cached and rebuilt only when the
// projection parameters or the lens rig change.
class ErpProjector : public IProjector {
 public:
  void set_rig(const LensRig& rig) override;
  void project(const Frame& in, Frame& out,
               const ProjectionParams& params) override;
  cv::Mat distortion() const override {
    std::lock_guard<std::mutex> lock(distortion_mutex_);
    return distortion_;
  }

  cv::Mat coverage() const {
    std::lock_guard<std::mutex> l(distortion_mutex_);
    return coverage_;
  }
  cv::Mat seam() const {
    std::lock_guard<std::mutex> l(distortion_mutex_);
    return seam_;
  }
  void enable_overlap(bool enabled) { overlap_enabled_ = enabled; }
  cv::Mat overlap() const {
    std::lock_guard<std::mutex> l(distortion_mutex_);
    return overlap_;
  }
  cv::Mat density() const {
    std::lock_guard<std::mutex> l(distortion_mutex_);
    return density_;
  }
  int64_t last_rebuild_ns() const { return last_rebuild_ns_; }
  size_t map_rebuilds() const { return map_rebuilds_; }

 private:
  void rebuild(const ProjectionParams& params);

  LensRig rig_;
  ProjectionParams cached_params_;
  ProjectionMaps maps_;
  cv::Mat distortion_, density_, coverage_, seam_, overlap_;
  std::atomic<bool> overlap_enabled_{false};
  int64_t last_rebuild_ns_ = 0;
  cv::Mat front_view_;
  cv::Mat rear_view_;
  cv::Mat front_result_;
  cv::Mat rear_result_;
  cv::Mat weight3_;
  cv::Mat inv_weight3_;
  cv::Mat front_scaled_;
  cv::Mat rear_scaled_;
  cv::Mat blended_f_;
  cv::Mat blended_;
  bool has_maps_ = false;
  bool rig_set_ = false;
  size_t map_rebuilds_ = 0;
  // Guards distortion_ — written by the project thread in rebuild(), read by
  // the UI thread via distortion().
  mutable std::mutex distortion_mutex_;
};

}  // namespace omni
