#pragma once
#include <functional>
#include <string>
#include <vector>

#include "core/frame.hpp"
namespace omni {
class IDecoder {
 public:
  virtual ~IDecoder() = default;
  virtual void configure(const std::vector<uint8_t>&) = 0;
  virtual bool open(bool, bool, const std::string& = "/dev/dri/renderD128") = 0;
  virtual void close() = 0;
  virtual bool decode(const EncodedPacket&, Frame&) = 0;
  // null packet drains the parser and delayed codec frames. Callback sees every
  // output.
  virtual int process(const EncodedPacket*, Frame&,
                      const std::function<void(Frame&)>&) = 0;
  virtual bool hardware() const = 0;
};
}  // namespace omni
