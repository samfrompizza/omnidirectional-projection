#pragma once

#include <opencv2/core.hpp>

#include "project/projection_params.hpp"

namespace omni {

// Precomputed remap tables for one projection configuration. Rebuilding is
// only needed when the parameters change; per-frame work is a plain remap.
struct ProjectionMaps {
  cv::Mat front_x;
  cv::Mat front_y;
  cv::Mat rear_x;
  cv::Mat rear_y;
  cv::Mat front_valid, rear_valid;
  cv::Mat weight;  // 1.0 = front lens, 0.0 = rear lens
  int out_width = 0;
  int out_height = 0;
  int protected_lens = -1;
};

class MapBuilder {
 public:
  static ProjectionMaps build(const ProjectionParams& params,
                              const LensRig& rig);

  // Compares only ProjectionParams fields. The remap tables ALSO depend on
  // LensRig intrinsics (front/rear fx,fy,cx,cy), which this does not cover.
  // Callers that cache maps must additionally track rig changes (e.g. compare
  // the rig, or bump a generation counter on set_rig).
  static bool same_params(const ProjectionParams& a, const ProjectionParams& b);
};

}  // namespace omni
