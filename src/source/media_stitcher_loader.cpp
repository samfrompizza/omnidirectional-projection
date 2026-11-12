#include <dlfcn.h>

#include <mutex>
#include <stdexcept>

#include "source/media_stitcher.hpp"
#include "source/media_stitcher_api.hpp"
#ifdef OMNI_MEDIA_MODULE
#include <ins_types.h>
#include <stream_types.h>

#include <opencv2/imgproc.hpp>
#endif
namespace omni {
#ifdef OMNI_MEDIA_MODULE
namespace {
class ModuleStitcher final : public MediaStitcher {
 public:
  explicit ModuleStitcher(const OmniMediaApi *api) : api_(api) {
    char error[1024]{};
    handle_ = api_->create(error, sizeof(error));
    if (!handle_) throw std::runtime_error(error);
  }
  ~ModuleStitcher() override { api_->destroy(handle_); }
  void configure(const ins_camera::PreviewParam &preview, int w,
                 int h) override {
    std::vector<std::string> calibration;
    for (size_t i = 0; i < preview.GetCalibrationCount(); ++i)
      calibration.push_back(preview.GetCalibration(i));
    std::vector<const char *> strings;
    for (const auto &c : calibration) strings.push_back(c.c_str());
    OmniMediaCamera camera{preview.camera_name.c_str(),
                           static_cast<int>(preview.encode_type),
                           strings.data(),
                           strings.size(),
                           preview.GetCropSrcWidth(),
                           preview.GetCropSrcHeight(),
                           preview.GetCropDstWidth(),
                           preview.GetCropDstHeight(),
                           preview.GetCropOffsetX(),
                           preview.GetCropOffsetY()};
    char error[1024]{};
    if (!api_->configure(handle_, &camera, w, h, error, sizeof(error)))
      throw std::runtime_error(error);
  }
  void start() override {
    char error[1024]{};
    if (!api_->start(handle_, error, sizeof(error)))
      throw std::runtime_error(error);
  }
  void stop() override { api_->stop(handle_); }
  void video(const uint8_t *data, size_t size, int64_t ts, uint8_t type,
             int index) override {
    api_->video(handle_, data, size, ts, type, index);
  }
  void gyro(const std::vector<ins_camera::GyroData> &samples) override {
    std::vector<OmniMediaGyro> converted;
    converted.reserve(samples.size());
    for (auto s : samples)
      converted.push_back({s.timestamp, s.ax, s.ay, s.az, s.gx, s.gy, s.gz});
    api_->gyro(handle_, converted.data(), converted.size());
  }
  void exposure(const ins_camera::ExposureData &s) override {
    api_->exposure(handle_, s.timestamp, s.exposure_time);
  }
  bool latest(cv::Mat &bgr, int64_t &ts, std::string &error) override {
    struct Destination {
      cv::Mat rgba;
      int64_t timestamp = 0;
    } destination;
    char message[1024]{};
    const bool ok = api_->latest(
        handle_, &destination,
        [](void *context, const uint8_t *data, size_t stride, int w, int h,
           int64_t timestamp) {
          auto &out = *static_cast<Destination *>(context);
          out.rgba = cv::Mat(h, w, CV_8UC4, const_cast<uint8_t *>(data), stride)
                         .clone();
          out.timestamp = timestamp;
        },
        message, sizeof(message));
    error = message;
    if (!ok) {
      bgr.release();
      return false;
    }
    cv::cvtColor(destination.rgba, bgr, cv::COLOR_RGBA2BGR);
    ts = destination.timestamp;
    return true;
  }

 private:
  const OmniMediaApi *api_;
  void *handle_ = nullptr;
};
}  // namespace
#endif
std::shared_ptr<MediaStitcher> load_media_stitcher(std::string &error) {
#ifdef OMNI_MEDIA_MODULE
  // Prefer the vendor's own dependencies, including its private OpenCV and
  // protobuf symbols. The bridge exchanges only C buffers, never their objects.
  // Keep the runtime loaded until process exit for its thread-local resources.
  static void *module = nullptr;
  static std::mutex mutex;
  std::lock_guard<std::mutex> lock(mutex);
  if (!module)
    module = dlopen(OMNI_MEDIA_MODULE, RTLD_NOW | RTLD_LOCAL | RTLD_DEEPBIND);
  if (!module) {
    error = std::string("MediaSDK load failed: ") + dlerror();
    return {};
  }
  auto get_api =
      reinterpret_cast<OmniMediaGetApi>(dlsym(module, "omni_media_api"));
  if (!get_api) {
    error = "MediaSDK bridge API missing";
    return {};
  }
  try {
    return std::make_shared<ModuleStitcher>(get_api());
  } catch (const std::exception &e) {
    error = e.what();
    return {};
  }
#else
  error =
      "SDK stitching unavailable: configure OMNI_MEDIA_SDK_ROOT and rebuild";
  return {};
#endif
}
}  // namespace omni
