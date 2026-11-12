#include "source/camera_source.hpp"

#include <chrono>
#include <ctime>

#include "camera.h"
#include "core/log.hpp"
#include "device_discovery.h"
#include "ins_types.h"
#include "photography_settings.h"
#include "stream_delegate.h"

namespace omni {
namespace {

ins_camera::VideoResolution to_sdk_resolution(const std::string &name) {
  if (name == "3840x1920") {
    return ins_camera::VideoResolution::RES_3840_1920P30;
  }
  if (name == "2560x1280") {
    return ins_camera::VideoResolution::RES_2560_1280P30;
  }
  if (name == "2240x1120") {
    return ins_camera::VideoResolution::RES_2240_1120P30;
  }
  return ins_camera::VideoResolution::RES_1920_960P30;
}

void resolution_size(const std::string &name, int &width, int &height) {
  if (name == "3840x1920") {
    width = 3840;
    height = 1920;
  } else if (name == "2560x1280") {
    width = 2560;
    height = 1280;
  } else if (name == "2240x1120") {
    width = 2240;
    height = 1120;
  } else {
    width = 1920;
    height = 960;
  }
}

// Bridges the SDK callback into the owning CameraSource.
class CameraStreamDelegate : public ins_camera::StreamDelegate {
 public:
  CameraStreamDelegate(CameraSource *owner,
                       std::shared_ptr<MediaStitcher> stitcher)
      : owner_(owner), stitcher_(std::move(stitcher)) {}

  void OnAudioData(const uint8_t *, size_t, int64_t) override {}

  void OnVideoData(const uint8_t *data, size_t size, int64_t timestamp,
                   uint8_t type, int stream_index) override {
    if (stitcher_ && size)
      stitcher_->video(data, size, timestamp, type, stream_index);
    if (stream_index != 0 || size == 0) {
      return;
    }
    owner_->on_video_data(data, size, timestamp, stream_index);
  }

  void OnGyroData(const std::vector<ins_camera::GyroData> &data) override {
    if (stitcher_) stitcher_->gyro(data);
  }

  void OnExposureData(const ins_camera::ExposureData &data) override {
    if (stitcher_) stitcher_->exposure(data);
  }

 private:
  CameraSource *owner_;
  std::shared_ptr<MediaStitcher> stitcher_;
};

}  // namespace

CameraSource::CameraSource() = default;

CameraSource::~CameraSource() { stop(); }

bool CameraSource::start(const SourceConfig &config) {
  stop();
  packets_.clear();
  recovering_ = false;
  lost_ = 0;
  info_ = SourceInfo{};

  ins_camera::DeviceDiscovery discovery;
  auto devices = discovery.GetAvailableDevices();
  if (devices.empty()) {
    info_.reason = "camera not found";
    log(LogLevel::Warn, info_.reason);
    return false;
  }

  camera_ = std::make_shared<ins_camera::Camera>(devices[0].info);
  if (!camera_->Open()) {
    discovery.FreeDeviceDescriptors(devices);
    camera_.reset();
    info_.reason = "camera failed to open";
    log(LogLevel::Error, info_.reason);
    return false;
  }
  discovery.FreeDeviceDescriptors(devices);

  if (config.sdk_stitch) {
    std::string error;
    stitcher_ = load_media_stitcher(error);
    if (!stitcher_) {
      stop();
      info_.reason = error;
      return false;
    }
    stitcher_->configure(camera_->GetPreviewParam(), config.sdk_width,
                         config.sdk_height);
  }
  delegate_ = std::make_shared<CameraStreamDelegate>(this, stitcher_);
  camera_->SetStreamDelegate(delegate_);
  camera_->SyncLocalTimeToCamera(static_cast<uint64_t>(std::time(nullptr)), 0);

  ins_camera::LiveStreamParam param;
  param.video_resolution = to_sdk_resolution(config.resolution);
  param.lrv_video_resulution = ins_camera::VideoResolution::RES_1440_720P30;
  param.video_bitrate = static_cast<uint32_t>(config.bitrate);
  param.enable_audio = false;
  param.enable_gyro = false;
  param.using_lrv = false;

  if (!camera_->StartLiveStreaming(param)) {
    camera_->Close();
    camera_.reset();
    delegate_.reset();
    info_.reason = "camera refused to start streaming";
    log(LogLevel::Error, info_.reason);
    return false;
  }
  if (stitcher_) stitcher_->start();

  resolution_size(config.resolution, info_.width, info_.height);
  info_.h265 =
      camera_->GetVideoEncodeType() == ins_camera::VideoEncodeType::H265;
  info_.connected = true;
  running_.store(true);
  log(LogLevel::Info, "camera streaming at " + config.resolution);
  return true;
}

void CameraSource::stop() {
  running_.store(false);
  if (camera_) {
    camera_->StopLiveStreaming();
    if (stitcher_) stitcher_->stop();
    camera_->Close();
  }
  camera_.reset();
  delegate_.reset();
  stitcher_.reset();
  info_.connected = false;
}

bool CameraSource::latest_stitched(cv::Mat &image, int64_t &ts,
                                   std::string &error) const {
  if (!stitcher_) {
    error = "SDK stitching is off; enable it while stopped and press Start";
    image.release();
    return false;
  }
  return stitcher_->latest(image, ts, error);
}

bool CameraSource::pollEncoded(EncodedPacket &out) {
  if (!running_.load()) {
    return false;
  }
  return packets_.pop(out);
}

SourceInfo CameraSource::info() const {
  SourceInfo result = info_;
  if (camera_ && running_.load() && !camera_->IsConnected()) {
    result.connected = false;
    result.reason = "Camera disconnected";
  }
  return result;
}

bool CameraSource::read_calibration(std::string &raw) {
  if (!camera_) {
    return false;
  }
  const ins_camera::PreviewParam preview = camera_->GetPreviewParam();
  if (preview.GetCalibrationCount() == 0) {
    return false;
  }
  raw = preview.GetCalibration(0);
  return !raw.empty();
}

void CameraSource::on_video_data(const uint8_t *data, size_t size,
                                 int64_t timestamp, int) {
  if (!running_.load()) {
    return;
  }
  EncodedPacket packet;
  packet.data.assign(data, data + size);
  // Annex-B IDR (H.264 type 5, H.265 types 19/20/21). Keep parameter sets in
  // the same chunk.
  bool key = false;
  for (size_t i = 0; i + 4 < size; ++i)
    if (data[i] == 0 && data[i + 1] == 0) {
      size_t j = i + 2;
      if (data[j] == 0) ++j;
      if (j < size && data[j] == 1 && j + 1 < size) {
        int h = data[j + 1];
        key |= info_.h265 ? (((h >> 1) & 63) >= 16 && ((h >> 1) & 63) <= 21)
                          : ((h & 31) == 5);
      }
    }
  if (recovering_ && !key) {
    lost_.fetch_add(1);
    return;
  }
  packet.keyframe = key;
  packet.discontinuity = recovering_;
  packet.complete = false;
  packet.ingress_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch())
                          .count();
  packet.ts_ns = timestamp;
  if (packets_.push(packet))
    recovering_ = false;
  else {
    recovering_ = true;
    lost_.fetch_add(1);
  }
}

}  // namespace omni
