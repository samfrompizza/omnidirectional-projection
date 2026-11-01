#include "core/log.hpp"

#include <chrono>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>

namespace omni {
namespace {

std::mutex g_mutex;
std::ostream* g_stream = &std::cerr;
std::ofstream g_file;

const char* level_name(LogLevel level) {
  switch (level) {
    case LogLevel::Info:
      return "INFO";
    case LogLevel::Warn:
      return "WARN";
    case LogLevel::Error:
      return "ERROR";
  }
  return "INFO";
}

std::string timestamp() {
  const auto now = std::chrono::system_clock::now();
  const auto seconds = std::chrono::system_clock::to_time_t(now);
  const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
                          now.time_since_epoch()) %
                      1000;
  std::tm tm_buf{};
  localtime_r(&seconds, &tm_buf);
  std::ostringstream out;
  out << std::put_time(&tm_buf, "%H:%M:%S") << '.' << std::setfill('0')
      << std::setw(3) << millis.count();
  return out.str();
}

}  // namespace

void set_log_stream(std::ostream* stream) {
  std::lock_guard<std::mutex> lock(g_mutex);
  g_stream = stream != nullptr ? stream : &std::cerr;
}

void set_log_file(const std::string& path) {
  std::lock_guard<std::mutex> lock(g_mutex);
  if (path.empty()) {
    g_file.close();
    return;
  }
  g_file.open(path, std::ios::app);
}

void log(LogLevel level, const std::string& message) {
  std::lock_guard<std::mutex> lock(g_mutex);
  const std::string line =
      timestamp() + " [" + level_name(level) + "] " + message;
  if (g_stream != nullptr) {
    *g_stream << line << '\n';
    g_stream->flush();
  }
  if (g_file.is_open()) {
    g_file << line << '\n';
    g_file.flush();
  }
}

}  // namespace omni
