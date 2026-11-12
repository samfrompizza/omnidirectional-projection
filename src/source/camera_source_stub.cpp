#include "source/camera_source.hpp"
namespace omni {
CameraSource::CameraSource() = default;
CameraSource::~CameraSource() { stop(); }
bool CameraSource::start(const SourceConfig &) {
  info_ = {};
  info_.reason = "Camera backend disabled at build time; select a video file";
  return false;
}
void CameraSource::stop() {
  running_ = false;
  info_.connected = false;
}
bool CameraSource::pollEncoded(EncodedPacket &) { return false; }
bool CameraSource::pollImu(ImuSample &) { return false; }
bool CameraSource::pollExposure(ExposureSample &) { return false; }
void CameraSource::on_imu(const ImuSample &) {}
void CameraSource::on_exposure(const ExposureSample &) {}
SourceInfo CameraSource::info() const { return info_; }
bool CameraSource::read_calibration(std::string &raw) {
  raw.clear();
  return false;
}
bool CameraSource::latest_stitched(cv::Mat &image, int64_t &,
                                   std::string &error) const {
  image.release();
  error = "Camera backend disabled at build time";
  return false;
}
}  // namespace omni
