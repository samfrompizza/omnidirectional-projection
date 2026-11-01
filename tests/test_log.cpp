#include <gtest/gtest.h>

#include <sstream>

#include "core/log.hpp"

TEST(Log, FormatsLevelAndMessage) {
  std::ostringstream out;
  omni::set_log_stream(&out);
  omni::log(omni::LogLevel::Warn, "camera missing");
  const std::string text = out.str();
  EXPECT_NE(text.find("WARN"), std::string::npos);
  EXPECT_NE(text.find("camera missing"), std::string::npos);
}

TEST(Log, ErrorLevelIsTagged) {
  std::ostringstream out;
  omni::set_log_stream(&out);
  omni::log(omni::LogLevel::Error, "boom");
  EXPECT_NE(out.str().find("ERROR"), std::string::npos);
}
