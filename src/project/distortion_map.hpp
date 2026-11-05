#pragma once

#include <opencv2/core.hpp>

#include "project/map_builder.hpp"

namespace omni {

// Local area scale of the projection, computed from the remap tables. A value
// of 1 means the output pixel covers the same solid angle as its neighbours;
// values far from 1 mark regions where the projection stretches or compresses.
class DistortionMap {
 public:
  // Returns a CV_32F heatmap normalised to [0, 1], or an empty Mat when the
  // maps are empty.
  static cv::Mat erp_stretch(int width, int height, double fov = 180);
  static cv::Mat compute(const ProjectionMaps& maps);
};

}  // namespace omni
