#pragma once

#include "detect/aruco.hpp"
#include "project/projection_params.hpp"

namespace omni {
struct DynamicErpConfig {
  int target_id = -1;
  double side_m = .15;
};

// Immutable once attached to a published Frame. All observations belong to
// that frame, while its protection was chosen from the preceding observation.
struct DynamicErpFrame {
  std::vector<MarkerDetection> detections;
  int target_id = -1, selected_lens = -1;
  bool protection_requested = false;
  std::string state = "Searching";
  int64_t detect_ns = 0, tracking_ns = 0;
};

class DynamicErpTracker {
public:
  void reset(const ProjectionParams &, const DynamicErpConfig &);
  ProjectionParams projection(const ProjectionParams &) const;
  void observe(const std::vector<MarkerDetection> &,
               const insta360_geometry::EquirectangularCamera &);
  void set_selected_lens(int lens) { protection_.preferred_lens = lens; }
  int target_id() const { return target_id_; }
  const std::string &state() const { return state_; }

private:
  Eigen::Matrix3d rotation_ = Eigen::Matrix3d::Identity();
  TargetProtection protection_;
  int target_id_ = -1;
  std::string state_ = "Searching";
};
} // namespace omni
