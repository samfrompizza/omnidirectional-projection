#pragma once

#include <opencv2/core.hpp>

#include "geometry/lens_params.hpp"

namespace omni {

enum class ProjectionType { Erp, DynamicErp };

struct ProjectionParams {
  ProjectionType type = ProjectionType::Erp;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  double roll_deg = 0.0;
  double fov_deg = 180.0;
  int out_width = 1920;
  int out_height = 960;
  double seam_feather_deg = 3.0;
};

// Intrinsics of the two fisheye halves as they appear in the decoded frame.
struct LensRig {
  insta360_geometry::LensParams front{480.0, 480.0, 480.0, 480.0};
  insta360_geometry::LensParams rear{480.0, 480.0, 480.0, 480.0};
  int half_width = 960;
  int half_height = 960;
  // Rear-lens pose relative to the front lens, in the ERP frame (X right,
  // Y up, Z forward). rotation_deg = [roll, pitch, yaw] applied as
  // Rz(yaw)·Ry(pitch)·Rx(roll); translation in metres. Identity means the two
  // lenses are treated as coaxial.
  double rear_rotation_deg[3] = {0.0, 0.0, 0.0};
  double rear_translation[3] = {0.0, 0.0, 0.0};
};

}  // namespace omni
