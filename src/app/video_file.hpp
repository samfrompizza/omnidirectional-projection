#pragma once
#include <functional>

#include "app/config.hpp"
namespace omni {
// The frame is borrowed for the callback duration. Returning false ends
// normally.
bool visit_video(const std::string&, const AppConfig&,
                 const std::function<bool(Frame&)>&, SourceInfo&, std::string&);
std::string sha256_file(const std::string&);
int64_t monotonic_ns();
}  // namespace omni
