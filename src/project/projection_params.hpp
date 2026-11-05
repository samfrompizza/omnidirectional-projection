#pragma once
#include <opencv2/core.hpp>
#include <string>

#include "geometry/lens_params.hpp"
namespace omni {
enum class ProjectionType { Erp, DynamicErp };
struct ProjectionParams {
  ProjectionType type = ProjectionType::Erp;
  double yaw_deg = 0, pitch_deg = 0, roll_deg = 0, fov_deg = 180;
  int out_width = 1920, out_height = 960;
  double seam_feather_deg = 3;
};
struct LensRig {
  insta360_geometry::LensParams front{960.0 / 3.141592653589793,
                                      960.0 / 3.141592653589793, 480, 480};
  insta360_geometry::LensParams rear = front;
  int half_width = 960, half_height = 960;
  // [roll about Z, pitch about X, yaw about Y], correction before ideal Ry(pi).
  double rear_rotation_deg[3] = {0, 0, 0};
  // Metadata only: directions at infinity are independent of translation.
  double rear_translation[3] = {0, 0, 0};
  bool calibrated = false, rotation_calibrated = false;
  std::string model = "equidistant";
};
}  // namespace omni
