#include "app/config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <opencv2/imgproc.hpp>

#include "geometry/coordinates.hpp"
namespace omni {
namespace {
template <class T>
void read(const YAML::Node &n, const char *key, T &v) {
  if (n[key]) v = n[key].as<T>();
}
void lens_read(const YAML::Node &n, insta360_geometry::LensParams &p) {
  if (!n) return;
  read(n, "fx", p.fx);
  read(n, "fy", p.fy);
  read(n, "cx", p.cx);
  read(n, "cy", p.cy);
  double fov = p.theta_max * 360 / kPi;
  read(n, "fov_deg", fov);
  p.theta_max = fov * kPi / 360;
  if (n["k"]) {
    auto k = n["k"].as<std::vector<double>>();
    if (k.size() != 4)
      throw std::runtime_error("lens.k needs four coefficients");
    std::copy(k.begin(), k.end(), p.k);
  }
}
YAML::Node lens_write(const insta360_geometry::LensParams &p) {
  YAML::Node n;
  n["fx"] = p.fx;
  n["fy"] = p.fy;
  n["cx"] = p.cx;
  n["cy"] = p.cy;
  n["k"] = std::vector<double>(p.k, p.k + 4);
  n["fov_deg"] = p.theta_max * 360 / kPi;
  return n;
}
bool finite_lens(const insta360_geometry::LensParams &p) {
  if (!std::isfinite(p.fx) || !std::isfinite(p.fy) || p.fx <= 0 || p.fy <= 0 ||
      !std::isfinite(p.cx) || !std::isfinite(p.cy) ||
      !std::isfinite(p.theta_max) || p.theta_max <= 0 || p.theta_max >= kPi)
    return false;
  for (double k : p.k)
    if (!std::isfinite(k)) return false;
  for (int i = 0; i <= 200; ++i) {
    double t = p.theta_max * i / 200, q = t * t;
    double deriv =
        1 +
        q * (3 * p.k[0] + q * (5 * p.k[1] + q * (7 * p.k[2] + q * 9 * p.k[3])));
    if (deriv <= 0) return false;
  }
  return true;
}
}  // namespace
bool load_config(const std::string &path, AppConfig &output,
                 std::string &error) {
  try {
    auto root = YAML::LoadFile(path);
    AppConfig c;
    if (!root["schema_version"] || root["schema_version"].as<int>() != 2) {
      error =
          "legacy config: schema_version: 2 and optical coordinates required; "
          "start from config/default.yaml and recalibrate old extrinsics";
      return false;
    }
    if (!root["coordinates"] || root["coordinates"].as<std::string>() !=
                                    "optical_x_right_y_down_z_forward") {
      error = "coordinates must be optical_x_right_y_down_z_forward";
      return false;
    }
    if (auto n = root["source"]) {
      std::string type = "camera";
      read(n, "type", type);
      if (type != "camera" && type != "file")
        throw std::runtime_error("source.type must be camera or file");
      read(n, "file", c.source.file);
      if (type == "camera") c.source.file.clear();
      if (type == "file" && c.source.file.empty())
        throw std::runtime_error("source.file is required for file source");
      read(n, "resolution", c.source.resolution);
      read(n, "sdk_timestamp_scale_ns", c.source.sdk_timestamp_scale_ns);
      read(n, "bitrate", c.source.bitrate);
      read(n, "loop", c.source.loop);
      read(n, "sdk_stitch", c.source.sdk_stitch);
      read(n, "sdk_width", c.source.sdk_width);
      read(n, "sdk_height", c.source.sdk_height);
    }
    if (auto n = root["decode"]) {
      read(n, "prefer_hw", c.prefer_hw);
      read(n, "vaapi_device", c.vaapi_device);
    }
    if (auto n = root["lens"]) {
      lens_read(n["front"], c.rig.front);
      lens_read(n["rear"], c.rig.rear);
      read(n, "model", c.rig.model);
      read(n, "rotate_halves", c.rotate_halves);
      read(n, "crop_size", c.crop_size);
      read(n, "half_width", c.rig.half_width);
      read(n, "half_height", c.rig.half_height);
    }
    if (auto n = root["calibration"]) {
      read(n, "intrinsics_calibrated", c.rig.calibrated);
      read(n, "rotation_calibrated", c.rig.rotation_calibrated);
    }
    if (auto n = root["extrinsics"]) {
      for (auto key : {"translation", "rotation_deg"})
        if (n[key]) {
          auto v = n[key].as<std::vector<double>>();
          if (v.size() != 3)
            throw std::runtime_error(std::string("extrinsics.") + key +
                                     " needs three values");
          std::copy(v.begin(), v.end(),
                    std::string(key) == "translation"
                        ? c.extrinsics_translation
                        : c.extrinsics_rotation_deg);
        }
    }
    if (auto n = root["projection"]) {
      std::string type = "erp";
      read(n, "type", type);
      if (type != "erp" && type != "dynamic_erp" && type != "dynamic_erp_aruco")
        throw std::runtime_error("projection.type must be erp, dynamic_erp or dynamic_erp_aruco");
      c.projection.type =
          type == "erp" ? ProjectionType::Erp : type == "dynamic_erp"
              ? ProjectionType::DynamicErp : ProjectionType::DynamicErpAruco;
      read(n, "yaw", c.projection.yaw_deg);
      read(n, "pitch", c.projection.pitch_deg);
      read(n, "roll", c.projection.roll_deg);
      read(n, "fov", c.projection.fov_deg);
      read(n, "out_width", c.projection.out_width);
      read(n, "out_height", c.projection.out_height);
      read(n, "seam_feather_deg", c.projection.seam_feather_deg);
    }
    if (auto n = root["dynamic_erp"]) {
      read(n, "target_id", c.dynamic_erp.target_id);
      read(n, "side_m", c.dynamic_erp.side_m);
    }
    if (auto n = root["stabilization"]) {
      auto &s = c.stabilization;
      read(n, "enabled", s.enabled);
      read(n, "visual_correction", s.visual_correction);
      read(n, "smoothing_s", s.smoothing_s);
      read(n, "acceleration_scale", s.acceleration_scale);
      read(n, "time_offset_ns", s.time_offset_ns);
      read(n, "calibrated", s.calibrated);
      if (n["camera_from_imu_wxyz"]) {
        auto q = n["camera_from_imu_wxyz"].as<std::vector<double>>();
        if (q.size() != 4) throw std::runtime_error("stabilization quaternion needs w,x,y,z");
        s.camera_from_imu = Eigen::Quaterniond(q[0], q[1], q[2], q[3]);
      }
      if (n["gyro_bias_rad_s"]) {
        auto b = n["gyro_bias_rad_s"].as<std::vector<double>>();
        if (b.size() != 3) throw std::runtime_error("stabilization bias needs three values");
        s.gyro_bias = Eigen::Vector3d(b[0], b[1], b[2]);
      }
    }
    if (auto n = root["ui"]) {
      read(n, "view", c.view);
      read(n, "zoom", c.zoom);
      read(n, "virtual_hfov", c.virtual_hfov);
      // Old profiles remain usable after removing the diagnostic UI views.
      for (const char* removed : {"distortion", "coverage", "seam", "front",
                                  "rear", "density", "overlap"})
        if (c.view == removed) c.view = "erp";
    }
    if (!validate_config(c, error)) return false;
    output = c;
    error.clear();
    return true;
  } catch (const std::exception &e) {
    error = "cannot load config " + path + ": " + e.what();
    return false;
  }
}
bool save_config(const std::string &path, const AppConfig &c,
                 std::string &error) {
  if (!validate_config(c, error)) return false;
  YAML::Node n;
  n["schema_version"] = 2;
  n["coordinates"] = "optical_x_right_y_down_z_forward";
  auto s = n["source"];
  s["type"] = c.source.file.empty() ? "camera" : "file";
  s["file"] = c.source.file;
  s["resolution"] = c.source.resolution;
  s["sdk_timestamp_scale_ns"] = c.source.sdk_timestamp_scale_ns;
  s["bitrate"] = c.source.bitrate;
  s["loop"] = c.source.loop;
  s["sdk_stitch"] = c.source.sdk_stitch;
  s["sdk_width"] = c.source.sdk_width;
  s["sdk_height"] = c.source.sdk_height;
  n["decode"]["prefer_hw"] = c.prefer_hw;
  n["decode"]["vaapi_device"] = c.vaapi_device;
  auto l = n["lens"];
  l["front"] = lens_write(c.rig.front);
  l["rear"] = lens_write(c.rig.rear);
  l["model"] = c.rig.model;
  l["rotate_halves"] = c.rotate_halves;
  l["crop_size"] = c.crop_size;
  l["half_width"] = c.rig.half_width;
  l["half_height"] = c.rig.half_height;
  n["calibration"]["intrinsics_calibrated"] = c.rig.calibrated;
  n["calibration"]["rotation_calibrated"] = c.rig.rotation_calibrated;
  n["extrinsics"]["rotation_deg"] = std::vector<double>(
      c.extrinsics_rotation_deg, c.extrinsics_rotation_deg + 3);
  n["extrinsics"]["translation"] = std::vector<double>(
      c.extrinsics_translation, c.extrinsics_translation + 3);
  auto pr = n["projection"];
  pr["type"] = c.projection.type == ProjectionType::Erp ? "erp" :
      c.projection.type == ProjectionType::DynamicErp ? "dynamic_erp" : "dynamic_erp_aruco";
  pr["yaw"] = c.projection.yaw_deg;
  pr["pitch"] = c.projection.pitch_deg;
  pr["roll"] = c.projection.roll_deg;
  pr["fov"] = c.projection.fov_deg;
  pr["out_width"] = c.projection.out_width;
  pr["out_height"] = c.projection.out_height;
  pr["seam_feather_deg"] = c.projection.seam_feather_deg;
  n["dynamic_erp"]["target_id"] = c.dynamic_erp.target_id;
  n["dynamic_erp"]["side_m"] = c.dynamic_erp.side_m;
  auto st = n["stabilization"];
  const auto &sc = c.stabilization;
  st["enabled"] = sc.enabled;
  st["visual_correction"] = sc.visual_correction;
  st["smoothing_s"] = sc.smoothing_s;
  st["acceleration_scale"] = sc.acceleration_scale;
  st["time_offset_ns"] = sc.time_offset_ns;
  st["calibrated"] = sc.calibrated;
  st["camera_from_imu_wxyz"] = std::vector<double>{sc.camera_from_imu.w(), sc.camera_from_imu.x(), sc.camera_from_imu.y(), sc.camera_from_imu.z()};
  st["gyro_bias_rad_s"] = std::vector<double>{sc.gyro_bias.x(), sc.gyro_bias.y(), sc.gyro_bias.z()};
  n["ui"]["view"] = c.view;
  n["ui"]["zoom"] = c.zoom;
  n["ui"]["virtual_hfov"] = c.virtual_hfov;
  std::ofstream f(path);
  f << n << "\n";
  if (!f) {
    error = "cannot write config " + path;
    return false;
  }
  return true;
}
bool validate_config(const AppConfig &c, std::string &error) {
  auto fail = [&](const std::string &s) {
    error = s;
    return false;
  };
  if (!finite_lens(c.rig.front) || !finite_lens(c.rig.rear))
    return fail(
        "lens: finite positive fx/fy, valid FOV and monotonic polynomial "
        "required");
  if (c.rig.model != "equidistant" && c.rig.model != "polynomial")
    return fail("lens.model must be equidistant or polynomial");
  if (c.rig.half_width <= 0 || c.rig.half_height <= 0 ||
      c.crop_size != c.rig.half_height)
    return fail(
        "lens dimensions/crop_size: cropping is unsupported; crop_size must "
        "equal half_height");
  const auto &st = c.stabilization;
  if (c.dynamic_erp.target_id < -1 || c.dynamic_erp.target_id >= 250)
    return fail("dynamic_erp.target_id must be -1 or in 0..249 (DICT_6X6_250)");
  if (!std::isfinite(c.dynamic_erp.side_m) || c.dynamic_erp.side_m <= 0)
    return fail("dynamic_erp.side_m must be finite and positive");
  if (st.enabled && (c.projection.type == ProjectionType::DynamicErpAruco ||
                     c.view == "dynamic_erp_aruco"))
    return fail("Dynamic ERP (ArUco) cannot be combined with IMU stabilization");
  if (!std::isfinite(st.smoothing_s) || st.smoothing_s < .05 || st.smoothing_s > 3)
    return fail("stabilization.smoothing_s must be in [0.05,3]");
  if (!std::isfinite(st.acceleration_scale) || st.acceleration_scale < 0 || st.acceleration_scale > 20 ||
      (st.calibrated && st.acceleration_scale == 0))
    return fail("stabilization acceleration_scale must be positive after calibration");
  if (!st.camera_from_imu.coeffs().allFinite() || std::abs(st.camera_from_imu.norm() - 1) > 1e-5 ||
      !st.gyro_bias.allFinite() || st.gyro_bias.norm() > .5)
    return fail("stabilization requires a unit quaternion and finite gyro bias below 0.5 rad/s");
  if (st.time_offset_ns < -500000000 || st.time_offset_ns > 500000000)
    return fail("stabilization time_offset_ns must be within +/-500 ms");
  if (st.enabled && !c.source.file.empty())
    return fail("IMU stabilization requires a live camera; video files contain no IMU stream");
  const auto &p = c.projection;
  if (p.out_width <= 0 || p.out_height <= 0 || p.out_width > 8192 ||
      p.out_height > 8192)
    return fail("projection output dimensions must be in 1..8192");
  for (double v : {p.yaw_deg, p.pitch_deg, p.roll_deg, p.fov_deg,
                   p.seam_feather_deg, c.zoom})
    if (!std::isfinite(v)) return fail("projection/ui values must be finite");
  if (p.fov_deg <= 0 || p.fov_deg > 180)
    return fail("projection.fov must be in (0,180]");
  if (p.seam_feather_deg < 0 || p.seam_feather_deg > 45)
    return fail("seam_feather_deg must be in [0,45]");
  if (c.zoom < 1 || c.zoom > 8) return fail("ui.zoom must be in [1,8]");
  if (!std::isfinite(c.virtual_hfov) || c.virtual_hfov < 5 ||
      c.virtual_hfov > 170)
    return fail("ui.virtual_hfov must be in [5,170]");
  if (c.source.sdk_width < 2 || c.source.sdk_width > 8192 ||
      c.source.sdk_height < 1 || c.source.sdk_width != 2 * c.source.sdk_height)
    return fail("SDK output must be 2:1, width in [2,8192]");
  if (c.source.sdk_stitch && !c.source.file.empty())
    return fail("SDK live stitching requires a camera source");
  for (double v : c.extrinsics_rotation_deg)
    if (!std::isfinite(v)) return fail("extrinsics rotation must be finite");
  for (double v : c.extrinsics_translation)
    if (!std::isfinite(v)) return fail("extrinsics translation must be finite");
  if (c.source.resolution != "1920x960" && c.source.resolution != "2240x1120" &&
      c.source.resolution != "2560x1280" && c.source.resolution != "3840x1920")
    return fail("source.resolution unsupported");
  if (c.source.sdk_timestamp_scale_ns != 1 && c.source.sdk_timestamp_scale_ns != 1000 && c.source.sdk_timestamp_scale_ns != 1000000)
    return fail("source.sdk_timestamp_scale_ns must be 1, 1000 or 1000000");
  if (c.source.bitrate <= 0) return fail("source.bitrate must be positive");
  if (c.view != "raw" && c.view != "erp" && c.view != "dynamic_erp" &&
      c.view != "dynamic_erp_aruco" &&
      c.view != "pnp_marker" &&
      c.view != "sdk_stitched" && c.view != "perspective")
    return fail("ui.view unsupported");
  return true;
}
bool resolve_rig(const AppConfig &c, int width, int height, LensRig &rig,
                 std::string &error) {
  if (width <= 0 || height <= 0 || width % 2 ||
      (c.rotate_halves && width / 2 != height)) {
    error =
        "side-by-side input requires even width; rotated halves must be square";
    return false;
  }
  rig = c.rig;
  if (rig.calibrated &&
      (width / 2 != rig.half_width || height != rig.half_height)) {
    error =
        "calibration resolution differs from source; recalibrate this "
        "recording mode";
    return false;
  }
  double sx = (width / 2.0) / rig.half_width,
         sy = static_cast<double>(height) / rig.half_height;
  for (auto *l : {&rig.front, &rig.rear}) {
    l->fx *= sx;
    l->cx *= sx;
    l->fy *= sy;
    l->cy *= sy;
  }
  rig.half_width = width / 2;
  rig.half_height = height;
  std::copy(c.extrinsics_rotation_deg, c.extrinsics_rotation_deg + 3,
            rig.rear_rotation_deg);
  std::copy(c.extrinsics_translation, c.extrinsics_translation + 3,
            rig.rear_translation);
  return true;
}
void prepare_halves(cv::Mat &frame, bool rotate) {
  if (!rotate) return;
  if (frame.cols != frame.rows * 2)
    throw std::runtime_error("rotation requires square fisheye halves");
  cv::Mat a, b;
  cv::rotate(frame(cv::Rect(0, 0, frame.rows, frame.rows)), a,
             cv::ROTATE_90_CLOCKWISE);
  cv::rotate(frame(cv::Rect(frame.rows, 0, frame.rows, frame.rows)), b,
             cv::ROTATE_90_COUNTERCLOCKWISE);
  a.copyTo(frame(cv::Rect(0, 0, frame.rows, frame.rows)));
  b.copyTo(frame(cv::Rect(frame.rows, 0, frame.rows, frame.rows)));
}
}  // namespace omni
