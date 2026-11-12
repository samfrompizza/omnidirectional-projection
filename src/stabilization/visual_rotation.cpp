#include "stabilization/visual_rotation.hpp"
#include "geometry/coordinates.hpp"
#include "geometry/equidistant_model.hpp"
#include "geometry/polynomial_model.hpp"
#include <Eigen/SVD>
#include <algorithm>
#include <array>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <random>
#include <set>
namespace omni {
namespace {
Eigen::Matrix3d fit(const std::vector<Eigen::Vector3d> &a,
                    const std::vector<Eigen::Vector3d> &b,
                    const std::vector<size_t> &indices) {
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (size_t i : indices)
    covariance += b[i] * a[i].transpose();
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU |
                                                        Eigen::ComputeFullV);
  Eigen::Matrix3d sign = Eigen::Matrix3d::Identity();
  sign(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
  return svd.matrixU() * sign * svd.matrixV().transpose();
}
} // namespace
VisualRotation robust_bearing_rotation(const std::vector<Eigen::Vector3d> &a,
                                       const std::vector<Eigen::Vector3d> &b) {
  VisualRotation out;
  out.matches = a.size();
  if (a.size() != b.size() || a.size() < 30)
    return out;
  for (size_t i = 0; i < a.size(); ++i)
    if (!a[i].allFinite() || !b[i].allFinite())
      return out;
  std::mt19937 random(42);
  std::uniform_int_distribution<size_t> pick(0, a.size() - 1);
  std::vector<size_t> best;
  constexpr double threshold = 0.00872664626; // 0.5 degrees
  for (int iteration = 0; iteration < 160; ++iteration) {
    const size_t x = pick(random), y = pick(random), z = pick(random);
    if (x == y || x == z || y == z || a[x].cross(a[y]).norm() < .15)
      continue;
    const Eigen::Matrix3d r = fit(a, b, {x, y, z});
    std::vector<size_t> inliers;
    for (size_t j = 0; j < a.size(); ++j)
      if ((r * a[j] - b[j]).norm() < threshold)
        inliers.push_back(j);
    if (inliers.size() > best.size())
      best.swap(inliers);
  }
  if (best.size() < 30 || best.size() < .6 * a.size())
    return out;
  const Eigen::Matrix3d r = fit(a, b, best);
  double error = 0;
  for (size_t j : best)
    error += (r * a[j] - b[j]).squaredNorm();
  out.inliers = best.size();
  out.error_deg = std::sqrt(error / best.size()) * 180 / kPi;
  out.previous_from_current = Eigen::Quaterniond(r).normalized();
  out.valid = true;
  return out;
}
VisualRotation BackgroundRotation::update(const cv::Mat &image,
                                          const LensRig &rig) {
  VisualRotation result;
  if (image.empty() || image.cols != rig.half_width * 2 ||
      image.rows != rig.half_height) {
    reset();
    return result;
  }
  const double scale = std::min(1., 320. / rig.half_width);
  cv::Mat gray, current;
  cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  cv::resize(gray, current, {}, scale, scale, cv::INTER_AREA);
  insta360_geometry::EquidistantModel eq;
  insta360_geometry::PolynomialModel poly;
  const auto &model =
      rig.model == "polynomial"
          ? static_cast<const insta360_geometry::FisheyeModel &>(poly)
          : static_cast<const insta360_geometry::FisheyeModel &>(eq);
  auto ray = [&](const cv::Point2f &p) -> std::optional<Eigen::Vector3d> {
    cv::Point2d pixel(p.x / scale, p.y / scale);
    bool rear = pixel.x >= rig.half_width;
    if (rear)
      pixel.x -= rig.half_width;
    auto r = model.pixelToRay(pixel, rear ? rig.rear : rig.front);
    if (!r || r->z() < .26)
      return std::nullopt;
    return rear ? std::optional<Eigen::Vector3d>(
                      rear_to_front(rig.rear_rotation_deg) * *r)
                : r;
  };
  if (previous_.size() == current.size() && !previous_points_.empty()) {
    std::vector<cv::Point2f> tracked, back;
    std::vector<uint8_t> ok, back_ok;
    std::vector<float> error, back_error;
    cv::calcOpticalFlowPyrLK(previous_, current, previous_points_, tracked, ok,
                             error);
    cv::calcOpticalFlowPyrLK(current, previous_, tracked, back, back_ok,
                             back_error);
    std::vector<Eigen::Vector3d> a, b;
    std::vector<cv::Point2f> locations;
    for (size_t i = 0; i < tracked.size(); ++i) {
      if (!ok[i] || !back_ok[i] ||
          cv::norm(back[i] - previous_points_[i]) > .7 || tracked[i].x < 0 ||
          tracked[i].y < 0 || tracked[i].x >= current.cols ||
          tracked[i].y >= current.rows ||
          (tracked[i].x < current.cols / 2) !=
              (previous_points_[i].x < current.cols / 2))
        continue;
      auto from = ray(tracked[i]), to = ray(previous_points_[i]);
      if (from && to) {
        a.push_back(*from);
        b.push_back(*to);
        locations.push_back(previous_points_[i]);
      }
    }
    result = robust_bearing_rotation(a, b);
    if (result.valid) {
      std::set<int> cells;
      int lens[2] = {0, 0};
      for (size_t i = 0; i < a.size(); ++i)
        if ((result.previous_from_current * a[i] - b[i]).norm() <
            .00872664626) {
          cells.insert(static_cast<int>(locations[i].x * 8 / current.cols) +
                       8 * static_cast<int>(locations[i].y * 4 / current.rows));
          ++lens[locations[i].x >= current.cols / 2];
        }
      result.valid = cells.size() >= 6 && lens[0] >= 8 && lens[1] >= 8;
    }
  }
  cv::Mat mask(current.size(), CV_8U, cv::Scalar(0));
  for (int y = 3; y < current.rows - 3; ++y)
    for (int x = 3; x < current.cols - 3; ++x) {
      const bool back = x >= current.cols / 2;
      const auto &lens = back ? rig.rear : rig.front;
      const double local_x = x / scale - (back ? rig.half_width : 0);
      const double theta = std::min(lens.theta_max, std::acos(.26));
      const double t2 = theta * theta;
      const double radius =
          rig.model == "polynomial"
              ? theta * (1 + t2 * (lens.k[0] +
                                   t2 * (lens.k[1] +
                                         t2 * (lens.k[2] + t2 * lens.k[3]))))
              : theta;
      if (std::hypot((local_x - lens.cx) / lens.fx,
                     (y / scale - lens.cy) / lens.fy) < radius)
        mask.at<uint8_t>(y, x) = 255;
    }
  // Recognised markers may be targets, so never deliberately use them as
  // anchors.
  std::vector<std::vector<cv::Point2f>> marker_corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(
      current, cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250),
      marker_corners, ids);
  for (const auto &corners : marker_corners) {
    std::vector<cv::Point> polygon;
    cv::Point2f center;
    for (auto p : corners)
      center += p * .25f;
    for (auto p : corners)
      polygon.emplace_back(center + 1.25f * (p - center));
    cv::fillConvexPoly(mask, polygon, cv::Scalar(0));
  }
  previous_points_.clear();
  // Spatial quota prevents a single small foreground patch dominating RANSAC.
  for (int y = 0; y < 4; ++y)
    for (int x = 0; x < 8; ++x) {
      cv::Rect cell(x * current.cols / 8, y * current.rows / 4,
                    (x + 1) * current.cols / 8 - x * current.cols / 8,
                    (y + 1) * current.rows / 4 - y * current.rows / 4);
      std::vector<cv::Point2f> points;
      cv::goodFeaturesToTrack(current(cell), points, 15, .015, 5, mask(cell));
      for (auto p : points)
        previous_points_.push_back(p + cv::Point2f(cell.x, cell.y));
    }
  previous_ = current;
  return result;
}
} // namespace omni
