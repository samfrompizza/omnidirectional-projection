#include <ins_realtime_stitcher.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <stdexcept>

#include "source/media_stitcher_api.hpp"
#include "source/stitched_frame.hpp"
extern "C" {
#include <libavutil/pixfmt.h>
}
namespace {
struct Stitcher {
  std::unique_ptr<ins::RealTimeStitcher> sdk;
  std::mutex mutex;
  std::vector<uint8_t> rgba;
  int width = 0, height = 0;
  int64_t timestamp = 0;
  std::string error;
  bool started = false;
};
void copy_error(char *dst, size_t size, const char *message) {
  if (size) std::snprintf(dst, size, "%s", message);
}
template <class Fn>
bool guarded(char *error, size_t size, Fn fn) {
  try {
    fn();
    if (size) error[0] = 0;
    return true;
  } catch (const std::exception &e) {
    copy_error(error, size, e.what());
    return false;
  } catch (...) {
    copy_error(error, size, "Unknown MediaSDK error");
    return false;
  }
}
void stop(void *ptr) {
  auto &s = *static_cast<Stitcher *>(ptr);
  if (s.started) {
    s.started = false;
    s.sdk->CancelStitch();
  }
}
void *create(char *error, size_t size) {
  std::unique_ptr<Stitcher> s;
  if (!guarded(error, size, [&] {
        static std::once_flag init;
        std::call_once(init, [] { ins::InitEnv(); });
        s = std::make_unique<Stitcher>();
        s->sdk = std::make_unique<ins::RealTimeStitcher>();
      }))
    return nullptr;
  return s.release();
}
void destroy(void *ptr) {
  stop(ptr);
  delete static_cast<Stitcher *>(ptr);
}
bool configure(void *ptr, const OmniMediaCamera *camera, int w, int h,
               char *error, size_t size) {
  return guarded(error, size, [&] {
    auto &s = *static_cast<Stitcher *>(ptr);
    ins::CameraInfo info;
    info.cameraName = camera->name;
    info.decode_type = static_cast<ins::VideoDecodeType>(camera->codec);
    std::vector<std::string> calibration;
    for (size_t i = 0; i < camera->calibration_count; ++i)
      calibration.emplace_back(camera->calibration[i]);
    if (calibration.empty())
      throw std::runtime_error("Camera calibration missing");
    info.SetCalibration(calibration, camera->src_width, camera->src_height,
                        camera->dst_width, camera->dst_height, camera->offset_x,
                        camera->offset_y);
    s.sdk->SetCameraInfo(info);
    s.sdk->SetStitchType(ins::STITCH_TYPE::DYNAMICSTITCH);
    s.sdk->EnableFlowState(false);
    s.sdk->SetOutputSize(w, h);
    s.sdk->SetStitchStateCallback([&s](int code, const char *message) {
      if (!code) return;
      std::lock_guard<std::mutex> lock(s.mutex);
      s.error = "MediaSDK " + std::to_string(code) + ": " +
                (message ? message : "error");
      s.rgba.clear();
    });
    s.sdk->SetStitchRealTimeDataCallback([&s](uint8_t *data[4], int stride[4],
                                              int width, int height, int format,
                                              int64_t timestamp) {
      std::lock_guard<std::mutex> lock(s.mutex);
      const auto previous_error = s.error;
      if (!omni::copy_stitched_rgba(data, stride, width, height, format,
                                    s.rgba, s.error)) {
        if (s.error != previous_error) std::fprintf(stderr, "%s\n", s.error.c_str());
        return;
      }
      s.width = width;
      s.height = height;
      s.timestamp = timestamp;
      s.error.clear();
    });
  });
}
bool start(void *ptr, char *error, size_t size) {
  return guarded(error, size, [&] {
    auto &s = *static_cast<Stitcher *>(ptr);
    s.started = true;
    s.sdk->StartStitch();
  });
}
void video(void *ptr, const uint8_t *bytes, size_t size, int64_t ts,
           uint8_t type, int index) {
  auto &s = *static_cast<Stitcher *>(ptr);
  char error[512];
  if (!guarded(error, sizeof(error),
               [&] { s.sdk->HandleVideoData(bytes, size, ts, type, index); })) {
    std::lock_guard<std::mutex> lock(s.mutex);
    s.error = error;
    s.rgba.clear();
  }
}
void gyro(void *ptr, const OmniMediaGyro *samples, size_t size) {
  auto &s = *static_cast<Stitcher *>(ptr);
  std::vector<ins::GyroData> converted;
  converted.reserve(size);
  for (size_t i = 0; i < size; ++i) {
    auto g = samples[i];
    converted.push_back({g.timestamp, g.ax, g.ay, g.az, g.gx, g.gy, g.gz});
  }
  s.sdk->HandleGyroData(converted);
}
void exposure(void *ptr, double timestamp, double exposure_time) {
  ins::ExposureData data{};
  data.timestamp = timestamp;
  data.exposure_time = exposure_time;
  static_cast<Stitcher *>(ptr)->sdk->HandleExposureData(data);
}
bool latest(void *ptr, void *context, OmniMediaPixels pixels, char *error,
            size_t size) {
  auto &s = *static_cast<Stitcher *>(ptr);
  std::lock_guard<std::mutex> lock(s.mutex);
  copy_error(error, size, s.error.c_str());
  if (s.rgba.empty() || !s.error.empty()) return false;
  pixels(context, s.rgba.data(), s.width * 4, s.width, s.height, s.timestamp);
  return true;
}
const OmniMediaApi api{create, destroy, configure, start, stop,
                       video,  gyro,    exposure,  latest};
}  // namespace
extern "C" const OmniMediaApi *omni_media_api() { return &api; }
