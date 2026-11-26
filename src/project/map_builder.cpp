#include "project/map_builder.hpp"

#include <algorithm>

#include "geometry/coordinates.hpp"
#include "geometry/equidistant_model.hpp"
#include "geometry/polynomial_model.hpp"
namespace omni {
namespace {
// Certify the entire spherical cap, including parts outside a cropped ERP.
// Fisheye projection is smooth and invertible below theta_max. Coordinate
// extrema occur on the cap boundary. A conservative angular Lipschitz bound
// covers the gaps between boundary samples, in addition to the pixel reserve.
double cap_margin(const TargetProtection &cap, const LensRig &rig, int lens,
                  const insta360_geometry::FisheyeModel &model) {
  const auto &p = lens == 0 ? rig.front : rig.rear;
  const Eigen::Matrix3d local = lens == 0 ? Eigen::Matrix3d::Identity()
      : rear_to_front(rig.rear_rotation_deg).transpose().eval();
  const Eigen::Vector3d center = local * cap.direction;
  const double theta = std::acos(std::clamp(center.z(), -1., 1.));
  const double limit = theta + cap.radius_rad;
  if (limit >= kPi || limit > p.theta_max) return -1;
  double polynomial_bound = 1, derivative_bound = 1, power = limit * limit;
  for (int i = 0; i < 4; ++i) {
    const double coefficient = rig.model == "polynomial" ? std::abs(p.k[i]) : 0;
    polynomial_bound += coefficient * power;
    derivative_bound += (2 * i + 3) * coefficient * power;
    power *= limit * limit;
  }
  const double tangential = limit < 1e-8 ? 1 : limit / std::sin(limit);
  const double lipschitz = std::max(p.fx, p.fy) *
      std::max(derivative_bound, polynomial_bound * tangential);
  constexpr int samples = 128;
  const double reserve = 1 + lipschitz * std::sin(cap.radius_rad) * kPi / samples;
  auto inside = [&](const Eigen::Vector3d &r, double margin) {
    auto q = model.rayToPixel(r, p);
    return q && std::isfinite(q->x) && std::isfinite(q->y) &&
        q->x >= margin && q->y >= margin &&
        q->x <= rig.half_width - 1 - margin &&
        q->y <= rig.half_height - 1 - margin;
  };
  if (!inside(center, 1)) return -1;
  const Eigen::Vector3d reference = std::abs(center.y()) < .9
      ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitX();
  const Eigen::Vector3d right = reference.cross(center).normalized();
  const Eigen::Vector3d down = center.cross(right);
  for (int i = 0; i < samples; ++i) {
    const double a = 2 * kPi * i / samples;
    const Eigen::Vector3d r = std::cos(cap.radius_rad) * center +
        std::sin(cap.radius_rad) * (std::cos(a) * right + std::sin(a) * down);
    if (!inside(r, reserve)) return -1;
  }
  return p.theta_max - limit;
}
}  // namespace
ProjectionMaps MapBuilder::build(const ProjectionParams& p,
                                 const LensRig& rig) {
  ProjectionMaps m;
  m.out_width = p.out_width;
  m.out_height = p.out_height;
  for (cv::Mat* a : {&m.front_x, &m.front_y, &m.rear_x, &m.rear_y, &m.weight})
    a->create(p.out_height, p.out_width, CV_32F);
  m.front_valid = cv::Mat::zeros(p.out_height, p.out_width, CV_8U);
  m.rear_valid = m.front_valid.clone();
  const Eigen::Matrix3d rot = projection_rotation(p);
  // Rays depend on output geometry, not the per-frame attitude.
  thread_local cv::Mat rays;
  thread_local double ray_fov = 0;
  if (rays.cols != p.out_width || rays.rows != p.out_height || ray_fov != p.fov_deg) {
    rays.create(p.out_height, p.out_width, CV_64FC3);
    for (int y = 0; y < p.out_height; ++y)
      for (int x = 0; x < p.out_width; ++x) {
        const auto r = erp_ray(x, y, p.out_width, p.out_height, p.fov_deg);
        rays.at<cv::Vec3d>(y, x) = {r.x(), r.y(), r.z()};
      }
    ray_fov = p.fov_deg;
  }
  const Eigen::Matrix3d rear = rear_to_front(rig.rear_rotation_deg).transpose();
  insta360_geometry::PolynomialModel poly;
  insta360_geometry::EquidistantModel eq;
  const insta360_geometry::FisheyeModel& model =
      rig.model == "polynomial"
          ? static_cast<const insta360_geometry::FisheyeModel&>(poly)
          : eq;
  const auto &cap = p.protection;
  if (p.type == ProjectionType::DynamicErpAruco &&
      std::isfinite(cap.radius_rad) && cap.radius_rad > 0 && cap.radius_rad < kPi &&
      cap.direction.allFinite() && std::abs(cap.direction.norm() - 1) < 1e-8) {
    const double front_margin = cap_margin(cap, rig, 0, model);
    const double rear_margin = cap_margin(cap, rig, 1, model);
    if (cap.preferred_lens == 0 && front_margin >= 0) m.protected_lens = 0;
    else if (cap.preferred_lens == 1 && rear_margin >= 0) m.protected_lens = 1;
    else if (front_margin >= 0 || rear_margin >= 0)
      m.protected_lens = front_margin >= rear_margin ? 0 : 1;
  }
  auto valid = [&](const std::optional<cv::Point2d>& q) {
    return q && std::isfinite(q->x) && std::isfinite(q->y) && q->x >= 0 &&
           q->y >= 0 && q->x <= rig.half_width - 1 &&
           q->y <= rig.half_height - 1;
  };
  const double e =
      std::sin(std::clamp(p.seam_feather_deg, 0.0, 45.0) * kPi / 180);
  const double cap_cos = std::cos(cap.radius_rad);
  const double outer_radius = std::min(kPi, cap.radius_rad + 2 * kPi / 180);
  const double outer_cos = std::cos(outer_radius);
  const cv::Mat &cached_rays = rays;
  cv::parallel_for_(cv::Range(0, p.out_height), [&](const cv::Range &rows) {
  for (int y = rows.start; y < rows.end; ++y)
    for (int x = 0; x < p.out_width; ++x) {
      const auto r0 = cached_rays.at<cv::Vec3d>(y, x);
      Eigen::Vector3d ray = rot * Eigen::Vector3d(r0[0], r0[1], r0[2]);
      auto f = model.rayToPixel(ray, rig.front),
           r = model.rayToPixel(rear * ray, rig.rear);
      bool vf = valid(f), vr = valid(r);
      m.front_valid.at<uint8_t>(y, x) = vf ? 255 : 0;
      m.rear_valid.at<uint8_t>(y, x) = vr ? 255 : 0;
      m.front_x.at<float>(y, x) = vf ? f->x : -1;
      m.front_y.at<float>(y, x) = vf ? f->y : -1;
      m.rear_x.at<float>(y, x) = vr ? r->x : -1;
      m.rear_y.at<float>(y, x) = vr ? r->y : -1;
      double w = e > 0 ? std::clamp((ray.z() + e) / (2 * e), 0.0, 1.0)
                       : (ray.z() >= 0 ? 1.0 : 0.0);
      w = w * w * (3 - 2 * w);
      if (vf && !vr) w = 1;
      if (!vf) w = 0;
      if (m.protected_lens >= 0 && (m.protected_lens == 0 ? vf : vr)) {
        const double desired = m.protected_lens == 0 ? 1. : 0.;
        if (w != desired) {
          const double dot = std::clamp(ray.dot(cap.direction), -1., 1.);
          if (dot >= cap_cos) w = desired;
          else if (dot > outer_cos) {
            const double alpha = std::clamp(
                (cap.radius_rad + 2 * kPi / 180 - std::acos(dot)) / (2 * kPi / 180), 0., 1.);
            const double smooth = alpha * alpha * (3 - 2 * alpha);
            w = (1 - smooth) * w + smooth * desired;
          }
        }
      }
      m.weight.at<float>(y, x) = w;
    }
  });
  return m;
}
bool MapBuilder::same_params(const ProjectionParams& a,
                             const ProjectionParams& b) {
  return a.rotation_override == b.rotation_override &&
         a.protection.radius_rad == b.protection.radius_rad &&
         a.protection.preferred_lens == b.protection.preferred_lens &&
         (a.protection.direction.array() == b.protection.direction.array()).all() &&
         (!a.rotation_override || (a.camera_from_view.array() == b.camera_from_view.array()).all()) &&
         a.type == b.type && a.yaw_deg == b.yaw_deg &&
         a.pitch_deg == b.pitch_deg && a.roll_deg == b.roll_deg &&
         a.fov_deg == b.fov_deg && a.out_width == b.out_width &&
         a.out_height == b.out_height &&
         a.seam_feather_deg == b.seam_feather_deg;
}
}  // namespace omni
