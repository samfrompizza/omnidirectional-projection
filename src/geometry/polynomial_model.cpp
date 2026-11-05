#include "geometry/polynomial_model.hpp"

#include <cmath>
namespace insta360_geometry {
namespace {
double radius(double t, const LensParams& p) {
  const double q = t * t;
  return t * (1 + q * (p.k[0] + q * (p.k[1] + q * (p.k[2] + q * p.k[3]))));
}
}  // namespace
std::optional<Eigen::Vector3d> PolynomialModel::pixelToRay(
    const cv::Point2d& px, const LensParams& p) const {
  if (!(p.fx > 0 && p.fy > 0)) return std::nullopt;
  const double x = (px.x - p.cx) / p.fx, y = (px.y - p.cy) / p.fy,
               r = std::hypot(x, y);
  if (!std::isfinite(r) || r > radius(p.theta_max, p) + 1e-12)
    return std::nullopt;
  if (r < 1e-14) return Eigen::Vector3d(0, 0, 1);
  double lo = 0, hi = p.theta_max;
  for (int i = 0; i < 60; ++i) {
    double mid = (lo + hi) / 2;
    if (radius(mid, p) < r)
      lo = mid;
    else
      hi = mid;
  }
  const double t = (lo + hi) / 2;
  return Eigen::Vector3d(std::sin(t) * x / r, std::sin(t) * y / r, std::cos(t));
}
std::optional<cv::Point2d> PolynomialModel::rayToPixel(
    const Eigen::Vector3d& ray, const LensParams& p) const {
  if (!ray.allFinite() || ray.norm() < 1e-14) return std::nullopt;
  const double rho = std::hypot(ray.x(), ray.y()), t = std::atan2(rho, ray.z());
  if (t > p.theta_max + 1e-12) return std::nullopt;
  if (rho < 1e-14) return cv::Point2d(p.cx, p.cy);
  const double r = radius(t, p);
  return cv::Point2d(p.cx + p.fx * r * ray.x() / rho,
                     p.cy + p.fy * r * ray.y() / rho);
}
}  // namespace insta360_geometry
