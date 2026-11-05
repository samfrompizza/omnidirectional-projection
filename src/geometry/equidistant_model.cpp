#include "geometry/equidistant_model.hpp"

#include "geometry/polynomial_model.hpp"
namespace insta360_geometry {
std::optional<Eigen::Vector3d> EquidistantModel::pixelToRay(
    const cv::Point2d& px, const LensParams& p) const {
  LensParams q = p;
  for (double& k : q.k) k = 0;
  return PolynomialModel{}.pixelToRay(px, q);
}
std::optional<cv::Point2d> EquidistantModel::rayToPixel(
    const Eigen::Vector3d& ray, const LensParams& p) const {
  LensParams q = p;
  for (double& k : q.k) k = 0;
  return PolynomialModel{}.rayToPixel(ray, q);
}
}  // namespace insta360_geometry
