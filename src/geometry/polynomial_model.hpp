#pragma once
#include "geometry/fisheye_model.hpp"
namespace insta360_geometry {
// theta_d = theta * (1 + k1 theta^2 + ... + k4 theta^8).
class PolynomialModel : public FisheyeModel {
 public:
  std::optional<Eigen::Vector3d> pixelToRay(const cv::Point2d&,
                                            const LensParams&) const override;
  std::optional<cv::Point2d> rayToPixel(const Eigen::Vector3d&,
                                        const LensParams&) const override;
};
}  // namespace insta360_geometry
