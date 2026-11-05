#include "project/map_builder.hpp"

#include <algorithm>

#include "geometry/coordinates.hpp"
#include "geometry/equidistant_model.hpp"
#include "geometry/polynomial_model.hpp"
namespace omni {
ProjectionMaps MapBuilder::build(const ProjectionParams& p,
                                 const LensRig& rig) {
  ProjectionMaps m;
  m.out_width = p.out_width;
  m.out_height = p.out_height;
  for (cv::Mat* a : {&m.front_x, &m.front_y, &m.rear_x, &m.rear_y, &m.weight})
    a->create(p.out_height, p.out_width, CV_32F);
  m.front_valid = cv::Mat::zeros(p.out_height, p.out_width, CV_8U);
  m.rear_valid = m.front_valid.clone();
  const Eigen::Matrix3d rot =
      p.type == ProjectionType::DynamicErp
          ? view_rotation(p.yaw_deg, p.pitch_deg, p.roll_deg)
          : Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d rear = rear_to_front(rig.rear_rotation_deg).transpose();
  insta360_geometry::PolynomialModel poly;
  insta360_geometry::EquidistantModel eq;
  const insta360_geometry::FisheyeModel& model =
      rig.model == "polynomial"
          ? static_cast<const insta360_geometry::FisheyeModel&>(poly)
          : eq;
  auto valid = [&](const std::optional<cv::Point2d>& q) {
    return q && std::isfinite(q->x) && std::isfinite(q->y) && q->x >= 0 &&
           q->y >= 0 && q->x <= rig.half_width - 1 &&
           q->y <= rig.half_height - 1;
  };
  const double e =
      std::sin(std::clamp(p.seam_feather_deg, 0.0, 45.0) * kPi / 180);
  for (int y = 0; y < p.out_height; ++y)
    for (int x = 0; x < p.out_width; ++x) {
      Eigen::Vector3d ray =
          rot * erp_ray(x, y, p.out_width, p.out_height, p.fov_deg);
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
      m.weight.at<float>(y, x) = w;
    }
  return m;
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
