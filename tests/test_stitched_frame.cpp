#include <gtest/gtest.h>

#include "source/stitched_frame.hpp"

TEST(StitchedFrame, LegacySdkTagAndFfmpegRgbaCopyPaddedRows) {
  // Two RGBA pixels per row, followed by four bytes of padding.
  std::vector<uint8_t> source = {1,2,3,255,4,5,6,255,99,99,99,99,
                                 7,8,9,255,10,11,12,255,99,99,99,99};
  uint8_t* planes[4] = {source.data(), nullptr, nullptr, nullptr};
  int stride[4] = {12, 0, 0, 0};
  const std::vector<uint8_t> expected = {1,2,3,255,4,5,6,255,
                                         7,8,9,255,10,11,12,255};
  std::vector<uint8_t> copy;
  std::string error;
  for (int format : {0, static_cast<int>(AV_PIX_FMT_RGBA)}) {
    ASSERT_TRUE(omni::copy_stitched_rgba(planes, stride, 2, 2, format, copy, error)) << error;
    EXPECT_EQ(copy, expected);
    EXPECT_TRUE(error.empty());
  }
  source[0] = 123;
  EXPECT_EQ(copy[0], 1);  // SDK can reuse its original buffer.
}

TEST(StitchedFrame, RejectsPlanarYuvUnknownFormatsAndInvalidBuffers) {
  std::vector<uint8_t> source(32);
  uint8_t* planes[4] = {source.data(), source.data() + 16, nullptr, nullptr};
  int stride[4] = {16, 8, 0, 0};
  std::vector<uint8_t> copy(10);
  std::string error;
  EXPECT_FALSE(omni::copy_stitched_rgba(planes, stride, 2, 2, 0, copy, error));
  EXPECT_TRUE(copy.empty());
  planes[1] = nullptr;
  EXPECT_FALSE(omni::copy_stitched_rgba(planes, stride, 2, 2, 99, copy, error));
  stride[0] = 7;
  EXPECT_FALSE(omni::copy_stitched_rgba(planes, stride, 2, 2, 0, copy, error));
  EXPECT_NE(error.find("stride=7"), std::string::npos);
  stride[0] = 16;
  planes[0] = nullptr;
  EXPECT_FALSE(omni::copy_stitched_rgba(planes, stride, 2, 2, 0, copy, error));
}
