#pragma once
#include <Eigen/Geometry>
#include <cmath>
namespace omni {
constexpr double kPi = 3.14159265358979323846;
inline Eigen::Matrix3d view_rotation(double yaw, double pitch, double roll) {
  return (Eigen::AngleAxisd(yaw * kPi / 180, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(pitch * kPi / 180, Eigen::Vector3d::UnitX()) *
          Eigen::AngleAxisd(roll * kPi / 180, Eigen::Vector3d::UnitZ()))
      .toRotationMatrix();
}
// Correction maps ideal rear rays into the front optical frame.
inline Eigen::Matrix3d rear_to_front(const double r[3]) {
  return view_rotation(r[2], r[1], r[0]) *
         Eigen::AngleAxisd(kPi, Eigen::Vector3d::UnitY()).toRotationMatrix();
}
inline Eigen::Vector3d erp_ray(double u, double v, int w, int h,
                               double fov = 180) {
  const double lon = 2 * kPi * u / w - kPi,
               lat = (0.5 - v / h) * fov * kPi / 180;
  return {std::cos(lat) * std::sin(lon), -std::sin(lat),
          std::cos(lat) * std::cos(lon)};
}
}  // namespace omni
