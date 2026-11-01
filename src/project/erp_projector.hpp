#pragma once

#include <cstddef>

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
  const cv::Mat& distortion() const override { return distortion_; }

  size_t map_rebuilds() const { return map_rebuilds_; }

 private:
  void rebuild(const ProjectionParams& params);

  LensRig rig_;
  ProjectionParams cached_params_;
  ProjectionMaps maps_;
  cv::Mat distortion_;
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
};

}  // namespace omni
