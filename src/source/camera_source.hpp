#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "core/ring_buffer.hpp"
#include "source/frame_source.hpp"
#include "source/media_stitcher.hpp"

namespace ins_camera {
class Camera;
class StreamDelegate;
}  // namespace ins_camera

namespace omni {

// Live stream from an Insta360 camera over USB. The SDK delivers H.264/H.265
// packets on its own thread; they are copied into a ring buffer and drained by
// pollEncoded so the SDK callback never blocks.
class CameraSource : public IFrameSource {
 public:
  CameraSource();
  ~CameraSource() override;

  bool start(const SourceConfig &config) override;
  void stop() override;
  bool pollEncoded(EncodedPacket &out) override;
  SourceInfo info() const override;
  bool pollImu(ImuSample &) override;
  bool pollExposure(ExposureSample &) override;
  int64_t timestamp_scale_ns() const { return timestamp_scale_ns_; }
  void on_imu(const ImuSample &);
  void on_exposure(const ExposureSample &);

  // Returns the raw calibration blob reported by the camera, if any.
  bool read_calibration(std::string &raw);
  bool latest_stitched(cv::Mat &, int64_t &, std::string &) const;

  // Called by the SDK delegate.
  void on_video_data(const uint8_t *data, size_t size, int64_t timestamp,
                     int stream_index);

 private:
  std::shared_ptr<ins_camera::Camera> camera_;
  std::shared_ptr<ins_camera::StreamDelegate> delegate_;
  std::shared_ptr<MediaStitcher> stitcher_;
  RingBuffer<EncodedPacket, 64> packets_;
  RingBuffer<ImuSample, 1024> imu_;
  RingBuffer<ExposureSample, 256> exposure_;
  bool imu_gap_ = false;
  int64_t timestamp_scale_ns_ = 1000000;
  SourceInfo info_;
  bool recovering_ = false;
  std::atomic<size_t> lost_{0};

 public:
  size_t dropped() const { return lost_.load(); }
  std::atomic<bool> running_{false};
};

}  // namespace omni
