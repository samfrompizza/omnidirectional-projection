#pragma once
#include <string>
#include <vector>

#include "core/frame.hpp"
#include "stabilization/types.hpp"
namespace omni {
struct SourceConfig {
  std::string file;
  std::string resolution = "1920x960";
  int bitrate = 524288;
  bool loop = true;
  bool sdk_stitch = false;
  bool enable_imu = false;
  int64_t sdk_timestamp_scale_ns = 1000000; // CameraSDK 2.1.8 / ONE RS: milliseconds, hardware verified.
  int sdk_width = 960, sdk_height = 480;
};
enum class SourceStatus { Ready, Again, End, Error };
struct SourceInfo {
  int width = 0, height = 0;
  bool h265 = false, connected = false;
  double fps = 30;
  std::string reason;
  std::vector<uint8_t> extradata;
};
class IFrameSource {
 public:
  virtual ~IFrameSource() = default;
  virtual bool start(const SourceConfig &) = 0;
  virtual void stop() = 0;
  virtual bool pollEncoded(EncodedPacket &) = 0;
  virtual SourceStatus status() const { return SourceStatus::Again; }
  virtual SourceInfo info() const = 0;
  virtual bool pollImu(ImuSample &) { return false; }
  virtual bool pollExposure(ExposureSample &) { return false; }
};
}  // namespace omni
