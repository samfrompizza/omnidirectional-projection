#include "geometry/equirectangular_camera.hpp"

#include <algorithm>
#include <stdexcept>

#include "geometry/coordinates.hpp"
namespace insta360_geometry {
EquirectangularCamera::EquirectangularCamera(int w, int h, double fov,
                                             const Eigen::Matrix3d& r)
    : width_(w), height_(h), fov_(fov), rotation_(r) {
  if (w <= 0 || h <= 0 || !std::isfinite(fov) || fov <= 0 || fov > 180)
    throw std::invalid_argument("invalid ERP size/FOV");
}
std::optional<Eigen::Vector3d> EquirectangularCamera::pixelToRay(
    const cv::Point2d& p) const {
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.x >= width_ ||
      p.y < 0 || p.y >= height_)
    return std::nullopt;
  return rotation_ * omni::erp_ray(p.x, p.y, width_, height_, fov_);
}
std::optional<cv::Point2d> EquirectangularCamera::rayToPixel(
    const Eigen::Vector3d& ray) const {
  if (!ray.allFinite() || ray.norm() < 1e-12) return std::nullopt;
  const Eigen::Vector3d r = rotation_.transpose() * ray.normalized();
  const double lon = std::atan2(r.x(), r.z()),
               lat = std::asin(std::clamp(-r.y(), -1.0, 1.0));
  double u = (lon + omni::kPi) / (2 * omni::kPi) * width_;
  if (u >= width_) u = 0;
  const double v = (0.5 - lat / (fov_ * omni::kPi / 180)) * height_;
  if (v < 0 || v >= height_) return std::nullopt;
  return cv::Point2d(u, v);
}
std::optional<Eigen::Quaterniond> EquirectangularCamera::pixelToQuaternion(
    const cv::Point2d& p) const {
  auto r = pixelToRay(p);
  if (!r) return std::nullopt;
  return Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), *r);
}
std::optional<cv::Point2d> EquirectangularCamera::quaternionToPixel(
    const Eigen::Quaterniond& q) const {
  return rayToPixel(q * Eigen::Vector3d::UnitZ());
}
}  // namespace insta360_geometry
