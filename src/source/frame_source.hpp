#pragma once

#include <string>

#include "core/frame.hpp"

namespace omni {

struct SourceConfig {
  std::string file;
  std::string resolution = "1920x960";
  int bitrate = 524288;
};

struct SourceInfo {
  int width = 0;
  int height = 0;
  bool h265 = false;
  bool connected = false;
  std::string reason;
};

// Produces compressed video packets. Implementations must never block the
// caller for longer than a single packet read.
class IFrameSource {
 public:
  virtual ~IFrameSource() = default;

  virtual bool start(const SourceConfig& config) = 0;
  virtual void stop() = 0;

  // Returns false when no packet is currently available.
  virtual bool pollEncoded(EncodedPacket& out) = 0;

  virtual SourceInfo info() const = 0;
};

}  // namespace omni
