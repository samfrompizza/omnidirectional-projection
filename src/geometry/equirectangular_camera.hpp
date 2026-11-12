#pragma once
#include "geometry/camera_model.hpp"
namespace insta360_geometry {
// Optical frame X right, Y down, Z forward. Quaternion rotates +Z onto a ray.
class EquirectangularCamera : public CameraModel {
 public:
  EquirectangularCamera(
      int width, int height, double fov = 180,
      const Eigen::Matrix3d &rotation = Eigen::Matrix3d::Identity());
  std::optional<Eigen::Quaterniond> pixelToQuaternion(
      const cv::Point2d &) const override;
  std::optional<cv::Point2d> quaternionToPixel(
      const Eigen::Quaterniond &) const override;
  std::optional<Eigen::Vector3d> pixelToRay(const cv::Point2d &) const;
  std::optional<cv::Point2d> rayToPixel(const Eigen::Vector3d &) const;
  int width() const { return width_; }
  int height() const { return height_; }
  double fov() const { return fov_; }
  const Eigen::Matrix3d &rotation() const { return rotation_; }

 private:
  int width_, height_;
  double fov_;
  Eigen::Matrix3d rotation_;
};
}  // namespace insta360_geometry
