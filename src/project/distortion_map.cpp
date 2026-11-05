#include "project/distortion_map.hpp"

#include <cmath>
#include <limits>
namespace omni {
cv::Mat DistortionMap::erp_stretch(int w, int h, double fov) {
  cv::Mat m(h, w, CV_32F);
  const double scale =
      (w / (2 * 3.141592653589793)) / (h / (fov * 3.141592653589793 / 180));
  for (int y = 0; y < h; ++y) {
    double lat =
        (0.5 - static_cast<double>(y) / h) * fov * 3.141592653589793 / 180;
    m.row(y).setTo(scale / std::max(1e-9, std::cos(lat)));
  }
  return m;
}
cv::Mat DistortionMap::compute(const ProjectionMaps& m) {
  if (m.front_x.empty() || m.weight.empty()) return {};
  cv::Mat out(m.front_x.size(), CV_32F,
              cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  for (int y = 1; y < out.rows - 1; ++y)
    for (int x = 1; x < out.cols - 1; ++x) {
      bool front = m.weight.at<float>(y, x) >= 0.5;
      const auto& mx = front ? m.front_x : m.rear_x;
      const auto& my = front ? m.front_y : m.rear_y;
      bool ok = true;
      for (auto d : {cv::Point(0, 0), cv::Point(-1, 0), cv::Point(1, 0),
                     cv::Point(0, -1), cv::Point(0, 1)}) {
        int a = x + d.x, b = y + d.y;
        if ((m.weight.at<float>(b, a) >= 0.5) != front ||
            mx.at<float>(b, a) == -1 || my.at<float>(b, a) == -1)
          ok = false;
      }
      if (!ok) continue;
      double xu = (mx.at<float>(y, x + 1) - mx.at<float>(y, x - 1)) / 2;
      double xv = (mx.at<float>(y + 1, x) - mx.at<float>(y - 1, x)) / 2;
      double yu = (my.at<float>(y, x + 1) - my.at<float>(y, x - 1)) / 2;
      double yv = (my.at<float>(y + 1, x) - my.at<float>(y - 1, x)) / 2;
      out.at<float>(y, x) =
          std::abs(xu * yv - xv * yu);  // source pixel area per output pixel;
                                        // no frame-wise normalization.
    }
  return out;
}
}  // namespace omni
