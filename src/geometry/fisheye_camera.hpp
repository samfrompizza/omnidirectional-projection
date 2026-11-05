#ifndef INSTA360_GEOMETRY__FISHEYE_CAMERA_HPP_
#define INSTA360_GEOMETRY__FISHEYE_CAMERA_HPP_

#include <Eigen/Geometry>
#include <memory>
#include <opencv2/core/types.hpp>
#include <optional>

#include "geometry/camera_model.hpp"
#include "geometry/fisheye_model.hpp"
#include "geometry/lens_params.hpp"

namespace insta360_geometry {

/// Dual-fisheye camera: maps pixels of a side-by-side dual-fisheye frame to
/// unit quaternions in the camera body frame, and back.
///
/// Body frame: Z along the lens axis (front lens -> +Z, rear lens -> -Z),
/// X right, Y down in the front optical frame, right-handed.
class FisheyeCamera : public CameraModel {
 public:
  FisheyeCamera(LensParams front, LensParams rear, int frame_width,
                std::unique_ptr<const FisheyeModel> model);

  /// Pixel -> rotation quaternion (A1): rotates +Z body onto the ray direction.
  std::optional<Eigen::Quaterniond> pixelToQuaternion(
      const cv::Point2d& pixel) const override;

  /// Rotation quaternion -> pixel.
  std::optional<cv::Point2d> quaternionToPixel(
      const Eigen::Quaterniond& q) const override;

 private:
  LensParams front_;
  LensParams rear_;
  int frame_width_;
  std::unique_ptr<const FisheyeModel> model_;
};

}  // namespace insta360_geometry

#endif  // INSTA360_GEOMETRY__FISHEYE_CAMERA_HPP_
