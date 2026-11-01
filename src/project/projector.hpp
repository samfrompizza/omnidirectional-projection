#pragma once

#include <opencv2/core.hpp>

#include "core/frame.hpp"
#include "project/projection_params.hpp"

namespace omni {

// Maps a decoded dual-fisheye frame into the requested projection.
class IProjector {
 public:
  virtual ~IProjector() = default;

  virtual void set_rig(const LensRig& rig) = 0;

  // Writes the projection into out. Both frames must already be sized.
  virtual void project(const Frame& in, Frame& out,
                       const ProjectionParams& params) = 0;

  // Heatmap of the current projection, empty until the first projection.
  // Returned by value (shallow copy under a lock) because the heatmap is
  // reassigned by the project thread while the UI thread may read it.
  virtual cv::Mat distortion() const = 0;
};

}  // namespace omni
