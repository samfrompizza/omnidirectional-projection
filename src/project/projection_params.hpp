#pragma once
#include <opencv2/core.hpp>
#include <string>
#include "geometry/coordinates.hpp"

#include "geometry/lens_params.hpp"
namespace omni {
enum class ProjectionType { Erp, DynamicErp, DynamicErpAruco };
// Transient request, in physical camera coordinates; never saved to a profile.
struct TargetProtection {
  double radius_rad = 0;
  Eigen::Vector3d direction = Eigen::Vector3d::UnitZ();
  int preferred_lens = -1;  // -1 = none, 0 = front, 1 = rear
};
struct ProjectionParams {
  ProjectionType type = ProjectionType::Erp;
  double yaw_deg = 0, pitch_deg = 0, roll_deg = 0, fov_deg = 180;
  int out_width = 1920, out_height = 960;
  double seam_feather_deg = 3;
  bool rotation_override = false;
  Eigen::Matrix3d camera_from_view = Eigen::Matrix3d::Identity();
  TargetProtection protection;
};
inline Eigen::Matrix3d projection_rotation(const ProjectionParams &p) {
  if (p.rotation_override) return p.camera_from_view;
  return p.type != ProjectionType::Erp
      ? view_rotation(p.yaw_deg, p.pitch_deg, p.roll_deg)
      : Eigen::Matrix3d::Identity();
}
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
