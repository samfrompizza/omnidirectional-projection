#pragma once

#include <string>

#include "core/frame.hpp"

namespace omni {

// Turns compressed packets into BGR24 frames written into a pool slot.
class IDecoder {
 public:
  virtual ~IDecoder() = default;

  virtual bool open(bool h265, bool prefer_hw,
                    const std::string& vaapi_device = "/dev/dri/renderD128") = 0;
  virtual void close() = 0;

  // Returns true when a frame was produced. The caller owns the slot.
  virtual bool decode(const EncodedPacket& packet, Frame& out) = 0;

  virtual bool hardware() const = 0;
};

}  // namespace omni
