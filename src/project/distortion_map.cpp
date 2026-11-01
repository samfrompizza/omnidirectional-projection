#include "project/distortion_map.hpp"

#include <algorithm>
#include <cmath>

namespace omni {
namespace {

// MapBuilder writes -1.0f for rays outside a lens's hemisphere (see
// map_builder.cpp). Real out-of-crop coordinates (e.g. -274) are valid
// samples and must not be mistaken for the sentinel, so validity is tested
// against the exact sentinel value, not ">= 0".
constexpr float kInvalid = -1.0f;

// Picks the map that actually samples this pixel: the front lens where the
// weight is high, the rear lens otherwise.
float sample_x(const ProjectionMaps& maps, int y, int x) {
  const float w = maps.weight.at<float>(y, x);
  const float front = maps.front_x.at<float>(y, x);
  const float rear = maps.rear_x.at<float>(y, x);
  if (w >= 0.5f) {
    return front != kInvalid ? front : rear;
  }
  return rear != kInvalid ? rear : front;
}

float sample_y(const ProjectionMaps& maps, int y, int x) {
  const float w = maps.weight.at<float>(y, x);
  const float front = maps.front_y.at<float>(y, x);
  const float rear = maps.rear_y.at<float>(y, x);
  if (w >= 0.5f) {
    return front != kInvalid ? front : rear;
  }
  return rear != kInvalid ? rear : front;
}

}  // namespace

cv::Mat DistortionMap::compute(const ProjectionMaps& maps) {
  if (maps.front_x.empty() || maps.weight.empty()) {
    return cv::Mat();
  }

  const int rows = maps.front_x.rows;
  const int cols = maps.front_x.cols;
  cv::Mat area(rows, cols, CV_32F, cv::Scalar(0.0f));

  for (int y = 1; y < rows - 1; ++y) {
    float* out = area.ptr<float>(y);
    for (int x = 1; x < cols - 1; ++x) {
      const float px_du = sample_x(maps, y, x + 1) - sample_x(maps, y, x - 1);
      const float py_du = sample_y(maps, y, x + 1) - sample_y(maps, y, x - 1);
      const float px_dv = sample_x(maps, y + 1, x) - sample_x(maps, y - 1, x);
      const float py_dv = sample_y(maps, y + 1, x) - sample_y(maps, y - 1, x);

      // Jacobian of the output-to-input mapping, scaled by the 2-pixel stencil.
      // |det| is fisheye area per ERP pixel, which shrinks toward the poles
      // (longitude lines converge). The distortion measure is its inverse: ERP
      // pixels per fisheye pixel, which grows toward the poles — where ERP
      // stretches the scene most. The +1e-6f guards a zero determinant.
      const float det = px_du * py_dv - py_du * px_dv;
      out[x] = 1.0f / (std::sqrt(std::fabs(det)) + 1e-6f);
    }
  }

  double min_value = 0.0;
  double max_value = 0.0;
  cv::minMaxLoc(area, &min_value, &max_value);
  if (max_value <= 0.0) {
    return area;
  }

  cv::Mat heat;
  area.convertTo(heat, CV_32F, 1.0 / max_value);
  return heat;
}

}  // namespace omni
