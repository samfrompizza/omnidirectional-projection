#include "calibration/calibration.hpp"

#include <yaml-cpp/yaml.h>

#include <Eigen/SVD>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <set>

#include "app/config.hpp"
#include "app/video_file.hpp"
#include "geometry/coordinates.hpp"
#include "geometry/polynomial_model.hpp"
namespace omni {
namespace {
double percentile(std::vector<double> v, double q) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::max<size_t>(1, static_cast<size_t>(std::ceil(q * v.size()))) -
           1];
}
std::vector<cv::Point3f> board_points(cv::Size size, double step) {
  std::vector<cv::Point3f> p;
  for (int y = 0; y < size.height; ++y)
    for (int x = 0; x < size.width; ++x) p.emplace_back(x * step, y * step, 0);
  return p;
}
}  // namespace
CalibrationResult calibrate_lens(
    const std::vector<std::vector<cv::Point2f>>& train,
    const std::vector<std::vector<cv::Point2f>>& validation, cv::Size size,
    cv::Size board, double step, double fov) {
  if (train.size() < 8 || validation.size() < 3 || step <= 0 ||
      board.width < 3 || board.height < 3 || board.width > 100 ||
      board.height > 100 || !std::isfinite(step) || !std::isfinite(fov) ||
      fov <= 0 || fov >= 360)
    throw std::runtime_error(
        "need >=8 training and >=3 independent validation poses, positive "
        "square size");
  const auto obj = board_points(board, step);
  for (auto* set : {&train, &validation})
    for (auto& v : *set)
      if (v.size() != obj.size())
        throw std::runtime_error("board point count mismatch");
  std::vector<std::vector<cv::Point3f>> objects(train.size(), obj);
  cv::Mat K = (cv::Mat_<double>(3, 3) << size.width / kPi, 0, size.width / 2.0,
               0, size.height / kPi, size.height / 2.0, 0, 0, 1),
          D = cv::Mat::zeros(4, 1, CV_64F);
  std::vector<cv::Mat> r, t;
  CalibrationResult out;
  out.training_rms = cv::fisheye::calibrate(
      objects, train, size, K, D, r, t,
      cv::fisheye::CALIB_RECOMPUTE_EXTRINSIC | cv::fisheye::CALIB_FIX_SKEW |
          cv::fisheye::CALIB_USE_INTRINSIC_GUESS |
          cv::fisheye::CALIB_CHECK_COND,
      cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 200,
                       1e-9));
  out.lens = {K.at<double>(0, 0), K.at<double>(1, 1), K.at<double>(0, 2),
              K.at<double>(1, 2)};
  for (int i = 0; i < 4; ++i) out.lens.k[i] = D.at<double>(i);
  out.lens.theta_max = fov * kPi / 360;
  for (const auto& image : validation) {
    std::vector<cv::Point2f> normalized;
    cv::fisheye::undistortPoints(image, normalized, K, D);
    cv::Mat rv, tv;
    if (!cv::solvePnP(obj, normalized, cv::Mat::eye(3, 3, CV_64F),
                      cv::noArray(), rv, tv))
      throw std::runtime_error("validation pose failed");
    std::vector<cv::Point2f> projected;
    cv::fisheye::projectPoints(obj, projected, rv, tv, K, D);
    for (size_t i = 0; i < image.size(); ++i)
      out.validation_errors.push_back(cv::norm(projected[i] - image[i]));
  }
  out.validation_p50 = percentile(out.validation_errors, .5);
  out.validation_p95 = percentile(out.validation_errors, .95);
  if (!std::isfinite(out.training_rms) || !std::isfinite(out.validation_p95))
    throw std::runtime_error("non-finite calibration");
  return out;
}
Eigen::Matrix3d fit_rotation(const std::vector<Eigen::Vector3d>& f,
                             const std::vector<Eigen::Vector3d>& r,
                             std::vector<double>& errors) {
  if (f.size() != r.size() || f.size() < 6)
    throw std::runtime_error("need >=6 overlap correspondences");
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < f.size(); ++i) {
    if (!f[i].allFinite() || !r[i].allFinite() || f[i].norm() < 1e-9 ||
        r[i].norm() < 1e-9)
      throw std::runtime_error("invalid overlap ray");
    covariance += f[i].normalized() * r[i].normalized().transpose();
  }
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
  if (svd.singularValues()[1] < 1e-5)
    throw std::runtime_error("degenerate overlap correspondences");
  Eigen::Matrix3d d = Eigen::Matrix3d::Identity();
  d(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
  Eigen::Matrix3d rot = svd.matrixU() * d * svd.matrixV().transpose();
  errors.clear();
  for (size_t i = 0; i < f.size(); ++i)
    errors.push_back(
        std::acos(std::clamp(f[i].normalized().dot(rot * r[i].normalized()),
                             -1.0, 1.0)) *
        180 / kPi);
  return rot;
}
bool run_calibration(const std::string& manifest, std::string& error) {
  try {
    namespace fs = std::filesystem;
    auto root = YAML::LoadFile(manifest);
    auto base = fs::absolute(manifest).parent_path();
    auto path = [&](const std::string& s) {
      fs::path q(s);
      return (q.is_absolute() ? q : base / q).lexically_normal().string();
    };
    AppConfig c;
    if (!load_config(path(root["profile"].as<std::string>()), c, error))
      return false;
    c.prefer_hw = false;
    auto b = root["board"];
    cv::Size board(b["columns"].as<int>(), b["rows"].as<int>());
    double step = b["square_size_m"].as<double>();
    int every = root["sample_every_frames"]
                    ? root["sample_every_frames"].as<int>()
                    : 15;
    if (every <= 0)
      throw std::runtime_error("sample_every_frames must be positive");
    std::set<std::string> training_hashes, validation_hashes;
    for (auto lens : {"front", "rear"})
      for (auto group : {"train", "validation"}) {
        auto files = root[lens][group];
        if (!files || !files.IsSequence() || files.size() == 0)
          throw std::runtime_error(
              "train/validation video lists are required for both lenses");
        for (auto v : files) {
          auto hash = sha256_file(path(v.as<std::string>()));
          (std::string(group) == "train" ? training_hashes : validation_hashes)
              .insert(hash);
        }
      }
    for (const auto& hash : training_hashes)
      if (validation_hashes.count(hash))
        throw std::runtime_error(
            "training and validation must use independent recordings (same "
            "content found)");
    YAML::Node report;
    report["schema_version"] = 2;
    report["manifest_sha256"] = sha256_file(manifest);
    report["coordinates"] = "optical_x_right_y_down_z_forward";
    report["profile_input_sha256"] =
        sha256_file(path(root["profile"].as<std::string>()));
    cv::Size image_size;
    for (int lens = 0; lens < 2; ++lens) {
      const std::string name = lens ? "rear" : "front";
      std::vector<std::vector<cv::Point2f>> train, validation;
      for (auto group : {"train", "validation"}) {
        auto& set = std::string(group) == "train" ? train : validation;
        for (auto video : root[name][group]) {
          auto file = path(video.as<std::string>());
          SourceInfo info;
          uint64_t rejected = 0;
          std::vector<cv::Point2f> previous;
          bool ok = visit_video(
              file, c,
              [&](Frame& f) {
                if (f.source_index % every) return true;
                cv::Size current(f.width / 2, f.height);
                if (image_size.area() && image_size != current)
                  throw std::runtime_error(
                      "calibration videos have different resolutions");
                image_size = current;
                cv::Mat image(f.height, f.width, CV_8UC3, f.data, f.stride),
                    gray;
                cv::cvtColor(image(cv::Rect(lens * f.width / 2, 0, f.width / 2,
                                            f.height)),
                             gray, cv::COLOR_BGR2GRAY);
                std::vector<cv::Point2f> corners;
                if (!cv::findChessboardCornersSB(gray, board, corners,
                                                 cv::CALIB_CB_NORMALIZE_IMAGE |
                                                     cv::CALIB_CB_EXHAUSTIVE)) {
                  ++rejected;
                  return true;
                }
                double delta = 0;
                if (!previous.empty())
                  for (size_t i = 0; i < corners.size(); ++i)
                    delta += cv::norm(corners[i] - previous[i]);
                if (!previous.empty() &&
                    delta / corners.size() < 0.01 * image_size.width) {
                  ++rejected;
                  return true;
                }
                previous = corners;
                set.push_back(corners);
                YAML::Node sample;
                sample["file"] = file;
                sample["frame"] = f.source_index;
                sample["group"] = group;
                std::vector<double> points;
                for (auto q : corners) {
                  points.push_back(q.x);
                  points.push_back(q.y);
                }
                sample["corners_xy"] = points;
                report[name]["samples"].push_back(sample);
                return true;
              },
              info, error);
          if (!ok) return false;
          report[name]["inputs"][file]["sha256"] = sha256_file(file);
          report[name]["inputs"][file]["rejected"] = rejected;
        }
      }
      double fov =
          root[name]["fov_deg"] ? root[name]["fov_deg"].as<double>() : 180;
      if (!std::isfinite(fov) || fov <= 0 || fov >= 360)
        throw std::runtime_error("declared lens fov_deg must be in (0,360)");
      auto result =
          calibrate_lens(train, validation, image_size, board, step, fov);
      (lens ? c.rig.rear : c.rig.front) = result.lens;
      auto n = report[name];
      n["training_views"] = train.size();
      n["validation_views"] = validation.size();
      n["train_rms_px"] = result.training_rms;
      n["validation_p50_px"] = result.validation_p50;
      n["validation_p95_px"] = result.validation_p95;
      n["validation_errors_px"] = result.validation_errors;
      n["declared_fov_deg"] = fov;
      std::vector<int> cells(64, 0);
      for (const auto& view : train)
        for (auto q : view) {
          int x = std::clamp(static_cast<int>(q.x / image_size.width * 8), 0,
                             7),
              y = std::clamp(static_cast<int>(q.y / image_size.height * 8), 0,
                             7);
          ++cells[y * 8 + x];
        }
      n["training_corner_coverage_8x8"] = cells;
      n["training_occupied_cells"] = std::count_if(
          cells.begin(), cells.end(), [](int count) { return count > 0; });
    }
    c.rig.half_width = image_size.width;
    c.rig.half_height = image_size.height;
    c.crop_size = image_size.height;
    c.rig.model = "polynomial";
    c.rig.calibrated = true;
    c.rig.rotation_calibrated = false;
    std::fill(c.extrinsics_rotation_deg, c.extrinsics_rotation_deg + 3, 0);
    if (auto pairs = root["overlap_correspondences"]) {
      std::vector<Eigen::Vector3d> front, rear;
      insta360_geometry::PolynomialModel model;
      for (auto pair : pairs) {
        auto a = pair["front"].as<std::vector<double>>(),
             b = pair["rear"].as<std::vector<double>>();
        if (a.size() != 2 || b.size() != 2)
          throw std::runtime_error("overlap pixels need [x,y]");
        auto f = model.pixelToRay({a[0], a[1]}, c.rig.front),
             r = model.pixelToRay({b[0], b[1]}, c.rig.rear);
        if (!f || !r)
          throw std::runtime_error("overlap ray outside declared FOV");
        front.push_back(*f);
        rear.push_back(*r);
      }
      std::vector<double> residuals;
      Eigen::Matrix3d rot = fit_rotation(front, rear, residuals);
      Eigen::Matrix3d ideal =
          Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitY()).toRotationMatrix();
      Eigen::Vector3d angles =
          (rot * ideal.transpose()).eulerAngles(1, 0, 2) * 180 / kPi;
      c.extrinsics_rotation_deg[0] = angles[2];
      c.extrinsics_rotation_deg[1] = angles[1];
      c.extrinsics_rotation_deg[2] = angles[0];
      double p95 = percentile(residuals, .95);
      if (p95 > 5)
        throw std::runtime_error(
            "overlap angular p95 exceeds 5 degrees; inspect correspondences");
      c.rig.rotation_calibrated = true;
      report["rotation"]["residuals_deg"] = residuals;
      report["rotation"]["p95_deg"] = p95;
    }
    report["rotation"]["calibrated"] = c.rig.rotation_calibrated;
    report["board"] = root["board"];
    report["profile"] = path(root["output_profile"].as<std::string>());
    if (!save_config(path(root["output_profile"].as<std::string>()), c, error))
      return false;
    std::ofstream out(path(root["report"].as<std::string>()));
    out << report << "\n";
    if (!out) throw std::runtime_error("cannot write calibration report");
    return true;
  } catch (const std::exception& e) {
    error = e.what();
    return false;
  }
}
}  // namespace omni
