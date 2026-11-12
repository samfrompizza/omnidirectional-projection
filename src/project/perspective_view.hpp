#pragma once
#include "geometry/equirectangular_camera.hpp"

namespace omni {
// Inspect an ERP with a rectilinear camera. hfov is horizontal, in degrees.
cv::Mat render_perspective(
    const cv::Mat &erp,
    const insta360_geometry::EquirectangularCamera &source_camera, double yaw,
    double pitch, double roll, double hfov, int width = 960, int height = 640);
}  // namespace omni
