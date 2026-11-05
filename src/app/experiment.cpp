#include "app/experiment.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <opencv2/aruco.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "app/config.hpp"
#include "app/video_file.hpp"
#include "core/frame_pool.hpp"
#include "detect/aruco.hpp"
#include "geometry/coordinates.hpp"
#include "project/erp_projector.hpp"
namespace omni {
namespace {
struct Measures {
  uint64_t frames = 0, visible = 0, correct = 0, wrong = 0, valid = 0, gap = 0,
           max_gap = 0;
  std::vector<double> errors, relative, decode, project, rebuild, detect, pose,
      total;
};
double quantile(std::vector<double> v, double q) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::max<size_t>(1, static_cast<size_t>(std::ceil(q * v.size()))) -
           1];
}
std::string quoted(std::string s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '\"') out += '\"';
    out += c;
  }
  return out + '\"';
}
void timing(YAML::Node n, const char* name, const std::vector<double>& v) {
  n[name]["samples"] = v.size();
  n[name]["p50_ms"] = quantile(v, .5);
  n[name]["p95_ms"] = quantile(v, .95);
}
}  // namespace
bool run_experiment(const std::string& manifest, std::string& error) {
  try {
    namespace fs = std::filesystem;
    auto root = YAML::LoadFile(manifest);
    auto base = fs::absolute(manifest).parent_path();
    auto path = [&](const std::string& s) {
      fs::path q(s);
      return (q.is_absolute() ? q : base / q).lexically_normal().string();
    };
    auto profile = path(root["profile"].as<std::string>());
    const int previous_threads = cv::getNumThreads();
    struct RestoreThreads {
      int count;
      ~RestoreThreads() { cv::setNumThreads(count); }
    } restore{previous_threads};
    int threads = root["opencv_threads"] ? root["opencv_threads"].as<int>() : 1;
    if (threads < 1 || threads > 64)
      throw std::runtime_error("opencv_threads must be in 1..64");
    cv::setNumThreads(threads);
    AppConfig config;
    if (!load_config(profile, config, error)) return false;
    bool allow =
        root["allow_uncalibrated"] && root["allow_uncalibrated"].as<bool>();
    if (!config.rig.calibrated && !allow)
      throw std::runtime_error(
          "uncalibrated profile: calibrate first or explicitly set "
          "allow_uncalibrated: true for diagnostics");
    if (config.projection.fov_deg != 180)
      throw std::runtime_error(
          "paired experiment requires full 180-degree ERP");
    config.prefer_hw = root["prefer_hw"] ? root["prefer_hw"].as<bool>() : false;
    int loops = root["loops"] ? root["loops"].as<int>() : 1,
        warmup = root["warmup_frames"] ? root["warmup_frames"].as<int>() : 5;
    if (loops < 1 || loops > 100 || warmup < 0)
      throw std::runtime_error(
          "loops must be 1..100; warmup_frames nonnegative");
    auto detector = root["aruco"];
    int dict = aruco_dictionary(detector["dictionary"].as<std::string>()),
        target = detector["target_id"].as<int>();
    double side = detector["side_m"].as<double>();
    auto dictionary = cv::aruco::getPredefinedDictionary(dict);
    if (target < 0 || target >= dictionary->bytesList.rows ||
        !std::isfinite(side) || side <= 0)
      throw std::runtime_error("invalid target_id/side_m");
    auto directory = fs::path(path(root["output_dir"].as<std::string>()));
    fs::create_directories(directory);
    if (fs::exists(directory / "results.csv") ||
        fs::exists(directory / "run.yaml"))
      throw std::runtime_error(
          "output directory already contains experiment results; choose a new "
          "directory");
    fs::copy_file(manifest, directory / "manifest.yaml",
                  fs::copy_options::overwrite_existing);
    fs::copy_file(profile, directory / "profile.yaml",
                  fs::copy_options::overwrite_existing);
    std::ofstream csv(directory / "results.csv");
    if (!csv) throw std::runtime_error("cannot create results.csv");
    csv << std::setprecision(12)
        << "clip,cycle,frame,pts_ns,branch,yaw,pitch,roll,visible,expected_id,"
           "detected_id,pose_valid,reason,distance_m,ground_truth_m,abs_error_"
           "m,relative_error,ray_x,ray_y,ray_z,c0x,c0y,c1x,c1y,c2x,c2y,c3x,c3y,"
           "reprojection_px,decode_ms,project_ms,rebuild_ms,detect_ms,pnp_ms,"
           "result_ms,warmup\n";
    YAML::Node report;
    report["schema_version"] = 2;
    report["coordinates"] = "optical_x_right_y_down_z_forward";
    report["manifest_sha256"] = sha256_file(manifest);
    report["profile_sha256"] = sha256_file(profile);
    report["git_revision"] = OMNI_GIT_REVISION;
    report["build_source_sha256"] = OMNI_SOURCE_SHA256;
    report["opencv_version"] = CV_VERSION;
    report["opencv_threads"] = cv::getNumThreads();
    report["intrinsics_calibrated"] = config.rig.calibrated;
    report["rotation_calibrated"] = config.rig.rotation_calibrated;
    report["note"] =
        "Each cycle is reported independently; repeats are not independent "
        "observations. Result latency ends before CSV/image export. Offline "
        "input is processed without intentional drops.";
    if (!root["clips"] || !root["clips"].IsSequence() ||
        root["clips"].size() == 0)
      throw std::runtime_error("clips list is required");
    unsigned clip_number = 0;
    for (auto clip : root["clips"]) {
      std::string file = path(clip["file"].as<std::string>()),
                  name = clip["name"] ? clip["name"].as<std::string>()
                                      : fs::path(file).stem().string();
      std::string key = std::to_string(clip_number++) + "_" + name;
      report["inputs"][key]["path"] = file;
      report["inputs"][key]["sha256"] = sha256_file(file);
      std::vector<std::pair<uint64_t, uint64_t>> ranges;
      if (clip["orientations"]) {
        for (auto interval : clip["orientations"]) {
          uint64_t first = interval["first_frame"].as<uint64_t>(),
                   last = interval["last_frame"].as<uint64_t>();
          if (first > last ||
              (!ranges.empty() && first <= ranges.back().second))
            throw std::runtime_error(
                "orientation ranges must be sorted, disjoint, inclusive");
          ranges.emplace_back(first, last);
        }
      }
      for (int cycle = 0; cycle < loops; ++cycle) {
        Measures metrics[2];
        ErpProjector projector[2];
        bool initialized = false;
        SourceInfo info;
        FramePool output(2, config.projection.out_width,
                         config.projection.out_height, PixelFormat::BGR24);
        bool ok = visit_video(
            file, config,
            [&](Frame& in) {
              if (!initialized) {
                LensRig rig;
                if (!resolve_rig(config, in.width, in.height, rig, error))
                  throw std::runtime_error(error);
                for (auto& p : projector) p.set_rig(rig);
                initialized = true;
              }
              uint64_t first = clip["first_frame"]
                                   ? clip["first_frame"].as<uint64_t>()
                                   : 0,
                       last = clip["last_frame"]
                                  ? clip["last_frame"].as<uint64_t>()
                                  : UINT64_MAX;
              if (in.source_index < first) return true;
              if (in.source_index > last) return false;
              YAML::Node orientation = clip["dynamic"];
              if (clip["orientations"]) {
                bool found = false;
                for (size_t i = 0; i < ranges.size(); ++i)
                  if (in.source_index >= ranges[i].first &&
                      in.source_index <= ranges[i].second) {
                    orientation = clip["orientations"][i];
                    found = true;
                    break;
                  }
                if (!found)
                  throw std::runtime_error(
                      "orientation ranges do not cover selected frame " +
                      std::to_string(in.source_index));
              }
              if (!orientation)
                throw std::runtime_error(
                    "clip.dynamic or orientations is required");
              bool visible = clip["target_visible"]
                                 ? clip["target_visible"].as<bool>()
                                 : true;
              if (orientation["target_visible"])
                visible = orientation["target_visible"].as<bool>();
              double truth =
                  clip["distance_m"] ? clip["distance_m"].as<double>() : 0;
              if (orientation["distance_m"])
                truth = orientation["distance_m"].as<double>();
              if (truth < 0 || !std::isfinite(truth))
                throw std::runtime_error(
                    "distance_m must be finite and positive when supplied");
              const double decode_ms = in.decode_ns * 1e-6;
              for (int pass = 0; pass < 2; ++pass) {
                const int branch = (pass + in.source_index) % 2;
                auto& m = metrics[branch];
                ProjectionParams params = config.projection;
                params.type =
                    branch ? ProjectionType::DynamicErp : ProjectionType::Erp;
                if (branch) {
                  params.yaw_deg = orientation["yaw"].as<double>();
                  params.pitch_deg = orientation["pitch"].as<double>();
                  params.roll_deg = orientation["roll"].as<double>();
                } else
                  params.yaw_deg = params.pitch_deg = params.roll_deg = 0;
                for (double angle :
                     {params.yaw_deg, params.pitch_deg, params.roll_deg})
                  if (!std::isfinite(angle))
                    throw std::runtime_error("orientation must be finite");
                const int64_t start = monotonic_ns();
                Frame& out = output.at(branch);
                projector[branch].project(in, out, params);
                double project_ms = (monotonic_ns() - start) * 1e-6;
                cv::Mat image(out.height, out.width, CV_8UC3, out.data,
                              out.stride);
                insta360_geometry::EquirectangularCamera camera(
                    out.width, out.height, params.fov_deg,
                    branch ? view_rotation(params.yaw_deg, params.pitch_deg,
                                           params.roll_deg)
                           : Eigen::Matrix3d::Identity());
                int64_t detect_ns = 0;
                auto detections =
                    detect_markers(image, camera, dict, side, detect_ns);
                const double result_ms = decode_ms + in.prepare_ns * 1e-6 +
                                         (monotonic_ns() - start) * 1e-6;
                const MarkerDetection* correct = nullptr;
                uint64_t wrong = 0;
                int64_t pnp = 0;
                for (auto& d : detections) {
                  pnp += d.pose_ns;
                  if (d.id == target && !correct)
                    correct = &d;
                  else if (d.id != target)
                    ++wrong;
                }
                bool warm = m.frames < static_cast<uint64_t>(warmup);
                ++m.frames;
                if (visible) {
                  ++m.visible;
                  if (correct) {
                    ++m.correct;
                    m.gap = 0;
                  } else {
                    ++m.gap;
                    m.max_gap = std::max(m.max_gap, m.gap);
                  }
                } else
                  m.gap = 0;
                m.wrong += wrong;
                if (visible && correct && correct->pose_valid) {
                  ++m.valid;
                  if (truth > 0) {
                    m.errors.push_back(std::abs(correct->distance_m - truth));
                    m.relative.push_back(m.errors.back() / truth);
                  }
                }
                if (!warm) {
                  m.decode.push_back(decode_ms);
                  m.project.push_back(project_ms);
                  m.detect.push_back(detect_ns * 1e-6);
                  m.pose.push_back(pnp * 1e-6);
                  m.total.push_back(result_ms);
                }
                if (projector[branch].last_rebuild_ns() > 0)
                  m.rebuild.push_back(projector[branch].last_rebuild_ns() *
                                      1e-6);
                auto row = [&](const MarkerDetection* d) {
                  csv << quoted(name) << ',' << cycle << ',' << in.source_index
                      << ',' << in.pts_ns << ','
                      << (branch ? "dynamic" : "static") << ','
                      << params.yaw_deg << ',' << params.pitch_deg << ','
                      << params.roll_deg << ',' << visible << ',' << target
                      << ',';
                  if (d) csv << d->id;
                  csv << ',' << (d && d->pose_valid) << ','
                      << quoted(d ? d->reason : "not_detected") << ',';
                  if (d && d->pose_valid) csv << d->distance_m;
                  csv << ',';
                  if (truth > 0) csv << truth;
                  csv << ',';
                  if (d && d->id == target && d->pose_valid && truth > 0)
                    csv << std::abs(d->distance_m - truth);
                  csv << ',';
                  if (d && d->id == target && d->pose_valid && truth > 0)
                    csv << std::abs(d->distance_m - truth) / truth;
                  for (int i = 0; i < 3; ++i) {
                    csv << ',';
                    if (d) csv << d->direction[i];
                  }
                  for (int i = 0; i < 4; ++i) {
                    csv << ',';
                    if (d) csv << d->corners[i].x;
                    csv << ',';
                    if (d) csv << d->corners[i].y;
                  }
                  csv << ',';
                  if (d && std::isfinite(d->reprojection_px))
                    csv << d->reprojection_px;
                  csv << ',' << decode_ms << ',' << project_ms << ','
                      << projector[branch].last_rebuild_ns() * 1e-6 << ','
                      << detect_ns * 1e-6 << ',' << pnp * 1e-6 << ','
                      << result_ms << ',' << warm << '\n';
                };
                if (!correct) row(nullptr);
                for (auto& d : detections) row(&d);
                auto samples = clip["save_frames"];
                if (cycle == 0 && samples)
                  for (auto frame : samples)
                    if (frame.as<uint64_t>() == in.source_index) {
                      cv::Mat annotated = image.clone();
                      for (auto& d : detections) {
                        for (int i = 0; i < 4; ++i)
                          cv::line(annotated, d.corners[i],
                                   d.corners[(i + 1) % 4],
                                   cv::Scalar(0, 255, 0), 2);
                      }
                      std::string stem = std::to_string(clip_number - 1) + "_" +
                                         std::to_string(in.source_index) +
                                         (branch ? "_dynamic" : "_static");
                      if (!cv::imwrite((directory / (stem + ".png")).string(),
                                       annotated))
                        throw std::runtime_error("cannot export illustration");
                      cv::FileStorage data(
                          (directory / (stem + "_maps.yml.gz")).string(),
                          cv::FileStorage::WRITE);
                      data << "erp_stretch" << projector[branch].distortion()
                           << "source_area_per_output_pixel"
                           << projector[branch].density();
                    }
              }
              if (!csv) throw std::runtime_error("CSV write failed");
              return true;
            },
            info, error);
        if (!ok) return false;
        for (int branch = 0; branch < 2; ++branch) {
          const auto& m = metrics[branch];
          if (m.frames == 0)
            throw std::runtime_error("selected clip contains no frames");
          auto n = report["results"][key][cycle][branch ? "dynamic" : "static"];
          n["frames"] = m.frames;
          n["visible_frames"] = m.visible;
          n["correct_id_frames"] = m.correct;
          n["wrong_ids"] = m.wrong;
          n["valid_distance_frames"] = m.valid;
          n["max_missing_streak"] = m.max_gap;
          if (m.visible) {
            n["p_det"] = static_cast<double>(m.correct) / m.visible;
            n["p_valid"] = static_cast<double>(m.valid) / m.visible;
          }
          n["distance_reference_samples"] = m.errors.size();
          if (!m.total.empty())
            n["processing_fps"] =
                1000.0 / (std::accumulate(m.total.begin(), m.total.end(), 0.0) /
                          m.total.size());
          n["source_fps"] = info.fps;
          if (!m.errors.empty()) {
            n["mae_m"] =
                std::accumulate(m.errors.begin(), m.errors.end(), 0.0) /
                m.errors.size();
            n["mean_relative_error"] =
                std::accumulate(m.relative.begin(), m.relative.end(), 0.0) /
                m.relative.size();
          }
          timing(n, "decode", m.decode);
          timing(n, "project", m.project);
          timing(n, "map_rebuild", m.rebuild);
          timing(n, "detect", m.detect);
          timing(n, "pnp", m.pose);
          timing(n, "result", m.total);
        }
      }
    }
    std::ofstream summary(directory / "summary.csv");
    if (!summary) throw std::runtime_error("cannot create summary.csv");
    summary << "clip,cycle,branch,frames,visible_frames,p_det,wrong_ids,p_"
               "valid,mae_m,mean_relative_error,max_missing_streak,result_p50_"
               "ms,result_p95_ms\n";
    for (auto clip : report["results"]) {
      for (size_t cycle = 0; cycle < clip.second.size(); ++cycle)
        for (auto branch : {"static", "dynamic"}) {
          auto n = clip.second[cycle][branch];
          summary << quoted(clip.first.as<std::string>()) << ',' << cycle << ','
                  << branch;
          for (auto key :
               {"frames", "visible_frames", "p_det", "wrong_ids", "p_valid",
                "mae_m", "mean_relative_error", "max_missing_streak"}) {
            summary << ',';
            if (n[key]) summary << n[key].as<std::string>();
          }
          summary << ',' << n["result"]["p50_ms"].as<double>() << ','
                  << n["result"]["p95_ms"].as<double>() << '\n';
        }
    }
    summary.close();
    if (!summary) throw std::runtime_error("summary.csv write failed");
    csv.close();
    if (!csv) throw std::runtime_error("CSV close failed");
    std::ofstream metadata(directory / "run.yaml");
    metadata << report << "\n";
    if (!metadata) throw std::runtime_error("metadata write failed");
    return true;
  } catch (const std::exception& e) {
    error = e.what();
    return false;
  }
}
}  // namespace omni
