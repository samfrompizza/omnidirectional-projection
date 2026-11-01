#pragma once

#include <ostream>
#include <string>

namespace omni {

enum class LogLevel { Info, Warn, Error };

// Redirects log output. Passing nullptr restores stderr.
void set_log_stream(std::ostream* stream);

// Appends to a file in addition to the stream. Empty path disables it.
void set_log_file(const std::string& path);

void log(LogLevel level, const std::string& message);

}  // namespace omni
