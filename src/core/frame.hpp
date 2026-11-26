#pragma once

#include <cstdint>
#include <Eigen/Geometry>
#include <vector>
#include <memory>

namespace omni {
struct DynamicErpFrame;

enum class PixelFormat { BGR24, NV12 };

// Describes a buffer owned by a FramePool slot. Does not own memory.
struct Frame {
  uint8_t* data = nullptr;
  int width = 0;
  int height = 0;
  int stride = 0;
  PixelFormat fmt = PixelFormat::BGR24;
  int64_t capture_ts_ns = 0;
  bool camera_time_valid = false;
  Eigen::Matrix3d camera_from_view = Eigen::Matrix3d::Identity();
  bool stabilized = false, visual_rotation_valid = false;
  double raw_rotation_deg = 0, residual_rotation_deg = 0;
  int64_t sdk_callback_timestamp =
      0;  // Original SDK access-unit timestamp, when associated with this frame.
  // Indexed by Stage: sdk, decode, project, upload, render.
  int64_t stage_ts_ns[5] = {0, 0, 0, 0, 0};
  uint64_t seq = 0;
  uint64_t session = 0, cycle = 0, source_index = 0, params_version = 0;
  int64_t pts_ns = 0, decode_ns = 0, prepare_ns = 0;
  double view_yaw = 0, view_pitch = 0, view_roll = 0, view_fov = 180;
  bool dynamic_projection = false, reprojected = false;
  std::shared_ptr<const DynamicErpFrame> dynamic_erp;
};

enum Stage {
  kStageSdk = 0,
  kStageDecode = 1,
  kStageProject = 2,
  kStageUpload = 3,
  kStageRender = 4,
  kStageCount = 5
};

// One compressed video packet as delivered by a source.
struct EncodedPacket {
  std::vector<uint8_t> data;
  int64_t ts_ns = 0;
  int64_t sdk_timestamp = 0;
  bool camera_time_valid = false;
  bool keyframe = false;
  int64_t dts_ns = INT64_MIN;
  int64_t ingress_ns = 0;
  bool complete = true;
  bool discontinuity = false;
};

}  // namespace omni
