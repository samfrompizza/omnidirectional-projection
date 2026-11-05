#include "project/erp_projector.hpp"

#include <algorithm>
#include <chrono>
#include <opencv2/imgproc.hpp>

#include "core/log.hpp"
#include "project/distortion_map.hpp"

namespace omni {
namespace {

// The remap tables depend on the lens intrinsics (front/rear fx,fy,cx,cy) as
// well as the half-image size. MapBuilder::same_params covers only the
// ProjectionParams, so rig changes must be detected separately: only bump the
// generation when the rig actually differs, and rebuild the maps on change.
bool same_rig(const LensRig& a, const LensRig& b) {
  return a.model == b.model && a.front.theta_max == b.front.theta_max &&
         a.rear.theta_max == b.rear.theta_max &&
         std::equal(a.front.k, a.front.k + 4, b.front.k) &&
         std::equal(a.rear.k, a.rear.k + 4, b.rear.k) &&
         a.front.fx == b.front.fx && a.front.fy == b.front.fy &&
         a.front.cx == b.front.cx && a.front.cy == b.front.cy &&
         a.rear.fx == b.rear.fx && a.rear.fy == b.rear.fy &&
         a.rear.cx == b.rear.cx && a.rear.cy == b.rear.cy &&
         a.half_width == b.half_width && a.half_height == b.half_height &&
         a.rear_rotation_deg[0] == b.rear_rotation_deg[0] &&
         a.rear_rotation_deg[1] == b.rear_rotation_deg[1] &&
         a.rear_rotation_deg[2] == b.rear_rotation_deg[2] &&
         a.rear_translation[0] == b.rear_translation[0] &&
         a.rear_translation[1] == b.rear_translation[1] &&
         a.rear_translation[2] == b.rear_translation[2];
}

}  // namespace

void ErpProjector::set_rig(const LensRig& rig) {
  if (rig_set_ && same_rig(rig_, rig)) {
    return;
  }
  rig_ = rig;
  rig_set_ = true;
  has_maps_ = false;
}

void ErpProjector::rebuild(const ProjectionParams& params) {
  const auto start = std::chrono::steady_clock::now();
  maps_ = MapBuilder::build(params, rig_);
  // Build snapshots outside the publication lock: the UI only waits for a
  // header swap.
  cv::Mat distortion = DistortionMap::erp_stretch(
      params.out_width, params.out_height, params.fov_deg);
  cv::Mat density = DistortionMap::compute(maps_);
  cv::Mat front, rear, coverage, seam, weight_u8;
  maps_.front_valid.convertTo(front, CV_8U);
  maps_.rear_valid.convertTo(rear, CV_8U);
  cv::Mat zero = cv::Mat::zeros(front.size(), CV_8U);
  cv::merge(std::vector<cv::Mat>{rear, front, zero}, coverage);
  maps_.weight.convertTo(weight_u8, CV_8U, 255);
  cv::cvtColor(weight_u8, seam, cv::COLOR_GRAY2BGR);
  {
    std::lock_guard<std::mutex> lock(distortion_mutex_);
    distortion_ = distortion;
    density_ = density;
    coverage_ = coverage;
    seam_ = seam;
  }
  // Precompute the seam blend weights as 3-channel front weights so the
  // per-frame path is just two multiplies and an add.
  cv::cvtColor(maps_.weight, weight3_, cv::COLOR_GRAY2BGR);
  inv_weight3_ = cv::Scalar::all(1.0) - weight3_;
  cached_params_ = params;
  has_maps_ = true;
  ++map_rebuilds_;
  last_rebuild_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::steady_clock::now() - start)
                         .count();
}

void ErpProjector::project(const Frame& in, Frame& out,
                           const ProjectionParams& params) {
  last_rebuild_ns_ = 0;
  if (in.data == nullptr || out.data == nullptr) {
    return;
  }
  if (in.fmt != PixelFormat::BGR24 || out.fmt != PixelFormat::BGR24) {
    log(LogLevel::Warn, "projector: frames must be BGR24");
    return;
  }
  if (in.width != rig_.half_width * 2 || in.height != rig_.half_height) {
    log(LogLevel::Warn, "projector: input size does not match lens rig");
    return;
  }
  if (out.width != params.out_width || out.height != params.out_height) {
    log(LogLevel::Warn, "projector: output size does not match parameters");
    return;
  }

  if (!has_maps_ || !MapBuilder::same_params(cached_params_, params)) {
    rebuild(params);
  }

  // The decoded frame holds both lenses side by side: the front is the left
  // half (x in [0, half_width)), the rear is the right half (x in
  // [half_width, 2*half_width)). MapBuilder writes lens-local coordinates
  // (0..half_width) for each half, so each half is remapped against its own
  // sub-view rather than adding the half_width offset to the map.
  front_view_ =
      cv::Mat(rig_.half_height, rig_.half_width, CV_8UC3, in.data, in.stride);
  rear_view_ =
      cv::Mat(rig_.half_height, rig_.half_width, CV_8UC3,
              in.data + static_cast<size_t>(rig_.half_width) * 3, in.stride);

  cv::remap(front_view_, front_result_, maps_.front_x, maps_.front_y,
            cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  cv::remap(rear_view_, rear_result_, maps_.rear_x, maps_.rear_y,
            cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

  if (overlap_enabled_) {
    cv::Mat mask, mixed;
    cv::bitwise_and(maps_.front_valid, maps_.rear_valid, mask);
    cv::addWeighted(front_result_, 0.5, rear_result_, 0.5, 0, mixed);
    cv::Mat snapshot = cv::Mat::zeros(mixed.size(), mixed.type());
    mixed.copyTo(snapshot, mask);
    std::lock_guard<std::mutex> lock(distortion_mutex_);
    overlap_ = snapshot;
  }
  // Feather the seam: weight is 1 near the front lens axis, 0 near the rear.
  // The multiply must run in float — declaring CV_8UC3 would saturate the
  // [0,1] weights to 0/1 and binarize the blend.
  cv::multiply(front_result_, weight3_, front_scaled_, 1.0, CV_32F);
  cv::multiply(rear_result_, inv_weight3_, rear_scaled_, 1.0, CV_32F);
  cv::add(front_scaled_, rear_scaled_, blended_f_);
  blended_f_.convertTo(blended_, CV_8U);

  cv::Mat out_view(out.height, out.width, CV_8UC3, out.data, out.stride);
  blended_.copyTo(out_view);
}

}  // namespace omni
