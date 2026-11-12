#include "project/perspective_view.hpp"

#include <opencv2/imgproc.hpp>

#include "geometry/coordinates.hpp"

namespace omni {
cv::Mat render_perspective(
    const cv::Mat &erp, const insta360_geometry::EquirectangularCamera &camera,
    double yaw, double pitch, double roll, double hfov, int width, int height) {
  if (erp.empty() || width <= 0 || height <= 0 || !std::isfinite(hfov) ||
      hfov < 5 || hfov > 170)
    return {};
  const auto rotation = view_rotation(yaw, pitch, roll);
  const double f = width / (2 * std::tan(hfov * kPi / 360));
  struct Maps {
    int source_w = 0, source_h = 0;
    double source_fov = 0, yaw = 0, pitch = 0, roll = 0, hfov = 0;
    Eigen::Matrix3d source_rotation = Eigen::Matrix3d::Identity();
    cv::Mat x, y;
  };
  thread_local Maps maps;
  const bool rebuild =
      maps.x.size() != cv::Size(width, height) ||
      maps.source_w != camera.width() || maps.source_h != camera.height() ||
      maps.source_fov != camera.fov() ||
      maps.source_rotation != camera.rotation() || maps.yaw != yaw ||
      maps.pitch != pitch || maps.roll != roll || maps.hfov != hfov;
  if (rebuild) {
    maps.x = cv::Mat(height, width, CV_32F, cv::Scalar(-1));
    maps.y = maps.x.clone();
    for (int y = 0; y < height; ++y)
      for (int x = 0; x < width; ++x) {
        auto p = camera.rayToPixel(
            rotation * Eigen::Vector3d((x - (width - 1) * .5) / f,
                                       (y - (height - 1) * .5) / f, 1));
        if (p) {
          maps.x.at<float>(y, x) = static_cast<float>(p->x + 1);
          maps.y.at<float>(y, x) = static_cast<float>(p->y);
        }
      }
    maps.source_w = camera.width();
    maps.source_h = camera.height();
    maps.source_fov = camera.fov();
    maps.source_rotation = camera.rotation();
    maps.yaw = yaw;
    maps.pitch = pitch;
    maps.roll = roll;
    maps.hfov = hfov;
  }
  cv::Mat padded, result;
  cv::copyMakeBorder(erp, padded, 0, 0, 1, 1, cv::BORDER_WRAP);
  cv::remap(padded, result, maps.x, maps.y, cv::INTER_LINEAR,
            cv::BORDER_CONSTANT);
  return result;
}
}  // namespace omni
