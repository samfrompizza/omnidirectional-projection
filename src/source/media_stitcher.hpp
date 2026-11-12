#pragma once
#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace ins_camera {
class PreviewParam;
struct GyroData;
struct ExposureData;
}  // namespace ins_camera
namespace omni {
// Implemented in an optional, lazily loaded module so MediaSDK and its GPU
// dependencies are required only when the user starts SDK stitching.
class MediaStitcher {
 public:
  virtual ~MediaStitcher() = default;
  virtual void configure(const ins_camera::PreviewParam &, int, int) = 0;
  virtual void start() = 0;
  virtual void stop() = 0;
  virtual void video(const uint8_t *, size_t, int64_t, uint8_t, int) = 0;
  virtual void gyro(const std::vector<ins_camera::GyroData> &) = 0;
  virtual void exposure(const ins_camera::ExposureData &) = 0;
  virtual bool latest(cv::Mat &, int64_t &, std::string &) = 0;
};
std::shared_ptr<MediaStitcher> load_media_stitcher(std::string &error);
}  // namespace omni
