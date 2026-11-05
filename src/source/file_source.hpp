#pragma once

#include <string>

#include "source/frame_source.hpp"

struct AVFormatContext;
struct AVCodecParameters;

namespace omni {

// Demuxes a recorded video file into compressed packets. The decoder cannot
// tell this apart from a live camera stream.
class FileSource : public IFrameSource {
 public:
  FileSource() = default;
  ~FileSource() override;

  // Owns a raw AVFormatContext*, so copying would double-close it.
  FileSource(const FileSource&) = delete;
  FileSource& operator=(const FileSource&) = delete;

  bool start(const SourceConfig& config) override;
  void stop() override;
  bool pollEncoded(EncodedPacket& out) override;
  SourceInfo info() const override;
  SourceStatus status() const override { return status_; }

 private:
  AVFormatContext* format_ = nullptr;
  int stream_index_ = -1;
  SourceInfo info_;
  bool eof_ = false;
  SourceStatus status_ = SourceStatus::Again;
};

}  // namespace omni
