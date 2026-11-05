#include "detect/aruco.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
namespace omni {
namespace {
int64_t now() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
}  // namespace
int aruco_dictionary(const std::string& name) {
  const char* names[] = {"DICT_4X4_50",   "DICT_4X4_100",       "DICT_4X4_250",
                         "DICT_4X4_1000", "DICT_5X5_50",        "DICT_5X5_100",
                         "DICT_5X5_250",  "DICT_5X5_1000",      "DICT_6X6_50",
                         "DICT_6X6_100",  "DICT_6X6_250",       "DICT_6X6_1000",
                         "DICT_7X7_50",   "DICT_7X7_100",       "DICT_7X7_250",
                         "DICT_7X7_1000", "DICT_ARUCO_ORIGINAL"};
  for (int i = 0; i < 17; ++i)
    if (name == names[i]) return i;
  throw std::invalid_argument("unknown ArUco dictionary " + name);
}
MarkerDetection estimate_marker(
    int id, const std::array<cv::Point2f, 4>& corners,
    const insta360_geometry::EquirectangularCamera& camera, double side) {
  MarkerDetection out;
  out.id = id;
  out.corners = corners;
  out.distance_m = std::numeric_limits<double>::quiet_NaN();
  out.reprojection_px = std::numeric_limits<double>::quiet_NaN();
  const auto start = now();
  auto invalid = [&](const char* reason) {
    out.reason = reason;
    out.pose_ns = now() - start;
    return out;
  };
  if (!std::isfinite(side) || side <= 0) return invalid("invalid_marker_side");
  std::vector<Eigen::Vector3d> rays;
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (auto p : corners) {
    auto r = camera.pixelToRay(p);
    if (!r) return invalid("invalid_corner");
    rays.push_back(*r);
    sum += *r;
  }
  if (sum.norm() < 1e-9) return invalid("degenerate_direction");
  out.direction = sum.normalized();
  Eigen::Vector3d forward = out.direction;
  Eigen::Vector3d reference = std::abs(forward.y()) < .95
                                  ? Eigen::Vector3d::UnitY()
                                  : Eigen::Vector3d::UnitX();
  Eigen::Vector3d right = reference.cross(forward).normalized(),
                  down = forward.cross(right).normalized();
  std::vector<cv::Point2d> normalized;
  for (const auto& ray : rays) {
    double z = ray.dot(forward);
    if (z <= 1e-8) return invalid("corner_behind_virtual_camera");
    normalized.emplace_back(ray.dot(right) / z, ray.dot(down) / z);
  }
  double m = side / 2;
  std::vector<cv::Point3d> object = {
      {-m, m, 0}, {m, m, 0}, {m, -m, 0}, {-m, -m, 0}};
  double area = 0;
  for (size_t i = 0; i < 4; ++i) {
    const auto& a = normalized[i];
    const auto& b = normalized[(i + 1) % 4];
    area += a.x * b.y - a.y * b.x;
  }
  area = std::abs(area) * 0.5;
  if (area < 1e-12) return invalid("degenerate_corners");
  try {
    std::vector<cv::Mat> rotations, translations;
    int n = cv::solvePnPGeneric(object, normalized, cv::Mat::eye(3, 3, CV_64F),
                                cv::noArray(), rotations, translations, false,
                                cv::SOLVEPNP_IPPE_SQUARE);
    double best = std::numeric_limits<double>::infinity(), distance = 0;
    Eigen::Vector3d best_direction = out.direction;
    // Both square-pose candidates are tested; select positive-depth minimum
    // residual.
    for (int j = 0; j < n; ++j) {
      cv::Mat r;
      cv::Rodrigues(rotations[j], r);
      bool positive = true;
      for (auto p : object) {
        cv::Mat q =
            r * (cv::Mat_<double>(3, 1) << p.x, p.y, p.z) + translations[j];
        if (q.at<double>(2) <= 1e-8) positive = false;
      }
      if (!positive) continue;
      std::vector<cv::Point2d> projected;
      cv::projectPoints(object, rotations[j], translations[j],
                        cv::Mat::eye(3, 3, CV_64F), cv::noArray(), projected);
      double squared = 0;
      for (size_t i = 0; i < 4; ++i) {
        Eigen::Vector3d ray =
            (right * projected[i].x + down * projected[i].y + forward)
                .normalized();
        auto px = camera.rayToPixel(ray);
        if (!px) {
          positive = false;
          break;
        }
        double dx = std::abs(px->x - corners[i].x);
        dx = std::min(dx, camera.width() - dx);
        double dy = px->y - corners[i].y;
        squared += dx * dx + dy * dy;
      }
      double rms = std::sqrt(squared / 4);
      if (positive && rms < best) {
        best = rms;
        distance = cv::norm(translations[j]);
        best_direction = (right * translations[j].at<double>(0) +
                          down * translations[j].at<double>(1) +
                          forward * translations[j].at<double>(2))
                             .normalized();
      }
    }
    out.reprojection_px = best;
    if (!std::isfinite(best) || !std::isfinite(distance) || distance <= 0)
      return invalid("no_positive_pose");
    if (best > 5) return invalid("reprojection_above_5px");
    out.pose_valid = true;
    out.direction = best_direction;
    out.distance_m = distance;
    out.reason = "ok";
    out.pose_ns = now() - start;
    return out;
  } catch (const cv::Exception&) {
    return invalid("pnp_failed");
  }
}
std::vector<MarkerDetection> detect_markers(
    const cv::Mat& image,
    const insta360_geometry::EquirectangularCamera& camera, int dictionary,
    double side, int64_t& detect_ns) {
  const auto start = now();
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::Mat gray;
  cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  cv::aruco::detectMarkers(gray, cv::aruco::getPredefinedDictionary(dictionary),
                           corners, ids);
  detect_ns = now() - start;
  std::vector<MarkerDetection> result;
  for (size_t i = 0; i < ids.size(); ++i) {
    std::array<cv::Point2f, 4> c;
    std::copy(corners[i].begin(), corners[i].end(), c.begin());
    result.push_back(estimate_marker(ids[i], c, camera, side));
  }
  return result;
}
}  // namespace omni
