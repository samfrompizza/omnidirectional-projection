#pragma once

#include <cstdint>
#include <vector>

namespace omni {

enum class PixelFormat { BGR24, NV12 };

// Describes a buffer owned by a FramePool slot. Does not own memory.
struct Frame {
  uint8_t* data = nullptr;
  int width = 0;
  int height = 0;
  int stride = 0;
  PixelFormat fmt = PixelFormat::BGR24;
  int64_t capture_ts_ns = 0;
  // Indexed by Stage: sdk, decode, project, upload, render.
  int64_t stage_ts_ns[5] = {0, 0, 0, 0, 0};
  uint32_t seq = 0;
};

enum Stage { kStageSdk = 0, kStageDecode = 1, kStageProject = 2,
             kStageUpload = 3, kStageRender = 4, kStageCount = 5 };

// One compressed video packet as delivered by a source.
struct EncodedPacket {
  std::vector<uint8_t> data;
  int64_t ts_ns = 0;
  bool keyframe = false;
};

}  // namespace omni
