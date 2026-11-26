#include "detect/dynamic_erp.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace omni {
void DynamicErpTracker::reset(const ProjectionParams &p,
                              const DynamicErpConfig &c) {
  rotation_ = view_rotation(p.yaw_deg, p.pitch_deg, p.roll_deg);
  protection_ = {};
  target_id_ = c.target_id;
  state_ = "Searching";
}

ProjectionParams
DynamicErpTracker::projection(const ProjectionParams &seed) const {
  auto p = seed;
  p.rotation_override = true;
  p.camera_from_view = rotation_;
  p.protection = protection_;
  return p;
}

void DynamicErpTracker::observe(
    const std::vector<MarkerDetection> &detections,
    const insta360_geometry::EquirectangularCamera &camera) {
  const MarkerDetection *target = nullptr;
  double largest = -1;
  for (const auto &d : detections) {
    if (target_id_ >= 0 && d.id != target_id_)
      continue;
    const double area = std::abs(cv::contourArea(
        std::vector<cv::Point2f>(d.corners.begin(), d.corners.end())));
    if (!std::isfinite(area) || area <= 0)
      continue;
    if (!target || area > largest || (area == largest && d.id < target->id)) {
      target = &d;
      largest = area;
    }
  }
  auto missing = [&] {
    state_ = protection_.radius_rad > 0 ? "Lost" : "Searching";
  };
  if (!target) {
    missing();
    return;
  }
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d, 4> rays;
  for (size_t i = 0; i < rays.size(); ++i) {
    auto r = camera.pixelToRay(target->corners[i]);
    if (!r) {
      missing();
      return;
    }
    rays[i] = r->normalized();
    sum += rays[i];
  }
  if (!sum.allFinite() || sum.norm() < 1e-9) {
    missing();
    return;
  }
  const Eigen::Vector3d direction = sum.normalized();
  const Eigen::Vector3d previous = rotation_.col(2);
  const double dot = std::clamp(previous.dot(direction), -1., 1.);
  Eigen::Quaterniond delta;
  if (dot < -1 + 1e-12) {
    // A deterministic half-turn; FromTwoVectors has no unique axis here.
    delta = Eigen::AngleAxisd(kPi, rotation_.col(0));
    const Eigen::Vector3d flipped = delta * previous;
    delta = Eigen::Quaterniond::FromTwoVectors(flipped, direction) * delta;
  } else {
    delta = Eigen::Quaterniond::FromTwoVectors(previous, direction);
  }
  rotation_ =
      (delta * Eigen::Quaterniond(rotation_)).normalized().toRotationMatrix();
  double radius = 0;
  for (const auto &r : rays)
    radius = std::max(radius, std::acos(std::clamp(r.dot(direction), -1., 1.)));
  protection_.direction = direction;
  protection_.radius_rad = std::min(kPi, radius * 1.25 + 2 * kPi / 180);
  target_id_ = target->id;
  state_ = "Tracking";
}
} // namespace omni
