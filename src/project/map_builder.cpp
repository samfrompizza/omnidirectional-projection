#include "project/map_builder.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

#include "geometry/equidistant_model.hpp"

namespace omni {
namespace {

constexpr double kPi = 3.14159265358979323846;

double deg_to_rad(double deg) { return deg * kPi / 180.0; }

// Rotation applied to the body-frame ray before it is mapped onto the lenses.
// Order: yaw about the body Y axis, then pitch about X, then roll about Z.
Eigen::Matrix3d rotation_matrix(double yaw_deg, double pitch_deg,
                                double roll_deg) {
  const double y = deg_to_rad(yaw_deg);
  const double p = deg_to_rad(pitch_deg);
  const double r = deg_to_rad(roll_deg);

  Eigen::Matrix3d ry;
  ry << std::cos(y), 0.0, std::sin(y), 0.0, 1.0, 0.0, -std::sin(y), 0.0,
      std::cos(y);

  Eigen::Matrix3d rx;
  rx << 1.0, 0.0, 0.0, 0.0, std::cos(p), -std::sin(p), 0.0, std::sin(p),
      std::cos(p);

  Eigen::Matrix3d rz;
  rz << std::cos(r), -std::sin(r), 0.0, std::sin(r), std::cos(r), 0.0, 0.0,
      0.0, 1.0;

  return rz * rx * ry;
}

// Unit ray for an ERP output pixel, expressed in the camera body frame.
//
// ERP frame: +Z forward (image center), +X right, +Y up. Body frame: +X along
// the front lens axis, +Y left, +Z down. The conversion is the same one used
// by EquirectangularCamera: ray_body = (ray_erp.z, -ray_erp.x, -ray_erp.y).
Eigen::Vector3d erp_ray(int x, int y, int width, int height, double fov_rad) {
  const double lon = (static_cast<double>(x) / width) * 2.0 * kPi - kPi;
  const double lat =
      (static_cast<double>(y) / height) * fov_rad - fov_rad / 2.0;
  const double cos_lat = std::cos(lat);
  return Eigen::Vector3d(cos_lat * std::cos(lon), -cos_lat * std::sin(lon),
                         -std::sin(lat));
}

// Body ray to lens optical frame (Z along the optical axis, X right, Y down).
Eigen::Vector3d body_to_optical(const Eigen::Vector3d& ray, bool front) {
  if (front) {
    return Eigen::Vector3d(-ray.y(), -ray.z(), ray.x());
  }
  return Eigen::Vector3d(ray.y(), -ray.z(), -ray.x());
}

double smoothstep(double edge0, double edge1, double x) {
  if (edge1 <= edge0) {
    return x >= edge1 ? 1.0 : 0.0;
  }
  const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

}  // namespace

ProjectionMaps MapBuilder::build(const ProjectionParams& params,
                                 const LensRig& rig) {
  ProjectionMaps maps;
  maps.out_width = params.out_width;
  maps.out_height = params.out_height;
  maps.front_x.create(params.out_height, params.out_width, CV_32F);
  maps.front_y.create(params.out_height, params.out_width, CV_32F);
  maps.rear_x.create(params.out_height, params.out_width, CV_32F);
  maps.rear_y.create(params.out_height, params.out_width, CV_32F);
  maps.weight.create(params.out_height, params.out_width, CV_32F);

  const Eigen::Matrix3d rotation =
      params.type == ProjectionType::DynamicErp
          ? rotation_matrix(params.yaw_deg, params.pitch_deg, params.roll_deg)
          : Eigen::Matrix3d::Identity();

  const insta360_geometry::EquidistantModel model;
  const double feather = std::max(1e-4, deg_to_rad(params.seam_feather_deg));
  const double fov_rad =
      std::clamp(deg_to_rad(params.fov_deg), deg_to_rad(1.0), kPi);

  for (int y = 0; y < params.out_height; ++y) {
    float* fx = maps.front_x.ptr<float>(y);
    float* fy = maps.front_y.ptr<float>(y);
    float* rx = maps.rear_x.ptr<float>(y);
    float* ry = maps.rear_y.ptr<float>(y);
    float* w = maps.weight.ptr<float>(y);

    for (int x = 0; x < params.out_width; ++x) {
      const Eigen::Vector3d ray_body =
          rotation * erp_ray(x, y, params.out_width, params.out_height, fov_rad);

      const Eigen::Vector3d front_optical = body_to_optical(ray_body, true);
      const Eigen::Vector3d rear_optical = body_to_optical(ray_body, false);

      const auto front_px = model.rayToPixel(front_optical, rig.front);
      const auto rear_px = model.rayToPixel(rear_optical, rig.rear);

      fx[x] = front_px ? static_cast<float>(front_px->x) : -1.0f;
      fy[x] = front_px ? static_cast<float>(front_px->y) : -1.0f;
      rx[x] = rear_px ? static_cast<float>(rear_px->x) : -1.0f;
      ry[x] = rear_px ? static_cast<float>(rear_px->y) : -1.0f;

      // ray_body.x() is the component along the front lens axis.
      w[x] = static_cast<float>(smoothstep(-feather, feather, ray_body.x()));
    }
  }

  return maps;
}

bool MapBuilder::same_params(const ProjectionParams& a,
                             const ProjectionParams& b) {
  return a.type == b.type && a.yaw_deg == b.yaw_deg &&
         a.pitch_deg == b.pitch_deg && a.roll_deg == b.roll_deg &&
         a.fov_deg == b.fov_deg && a.out_width == b.out_width &&
         a.out_height == b.out_height &&
         a.seam_feather_deg == b.seam_feather_deg;
}

}  // namespace omni
