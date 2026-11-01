#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "core/frame_pool.hpp"
#include "project/erp_projector.hpp"

namespace {

omni::LensRig make_rig() {
  omni::LensRig rig;
  rig.front = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  rig.rear = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  rig.half_width = 960;
  rig.half_height = 960;
  return rig;
}

omni::ProjectionParams make_params() {
  omni::ProjectionParams params;
  params.type = omni::ProjectionType::Erp;
  params.out_width = 1920;
  params.out_height = 960;
  params.seam_feather_deg = 3.0;
  return params;
}

// Fills a pool slot with a deterministic gradient so the projection output is
// non-trivial and comparable between runs.
void fill_gradient(omni::Frame& frame) {
  cv::Mat view(frame.height, frame.width, CV_8UC3, frame.data, frame.stride);
  for (int y = 0; y < frame.height; ++y) {
    for (int x = 0; x < frame.width; ++x) {
      view.at<cv::Vec3b>(y, x) =
          cv::Vec3b(static_cast<uchar>(x % 256), static_cast<uchar>(y % 256),
                    static_cast<uchar>((x + y) % 256));
    }
  }
}

// Fills the left half (front lens) with `front` and the right half (rear lens)
// with `rear`, so the projection output reveals which half each pixel sampled.
void fill_halves(omni::Frame& frame, const cv::Vec3b& front,
                 const cv::Vec3b& rear) {
  cv::Mat view(frame.height, frame.width, CV_8UC3, frame.data, frame.stride);
  const int half = frame.width / 2;
  view(cv::Rect(0, 0, half, frame.height)).setTo(front);
  view(cv::Rect(half, 0, half, frame.height)).setTo(rear);
}

}  // namespace

TEST(ErpProjector, ProducesOutputOfRequestedSize) {
  omni::FramePool input_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  omni::FramePool output_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  const int in_slot = input_pool.acquire();
  const int out_slot = output_pool.acquire();
  fill_gradient(input_pool.at(in_slot));

  omni::ErpProjector projector;
  projector.set_rig(make_rig());
  projector.project(input_pool.at(in_slot), output_pool.at(out_slot),
                    make_params());

  const omni::Frame& out = output_pool.at(out_slot);
  EXPECT_EQ(out.width, 1920);
  EXPECT_EQ(out.height, 960);
  EXPECT_NE(out.data, nullptr);
}

TEST(ErpProjector, OutputIsNotBlank) {
  omni::FramePool input_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  omni::FramePool output_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  const int in_slot = input_pool.acquire();
  const int out_slot = output_pool.acquire();
  fill_gradient(input_pool.at(in_slot));

  omni::ErpProjector projector;
  projector.set_rig(make_rig());
  projector.project(input_pool.at(in_slot), output_pool.at(out_slot),
                    make_params());

  const cv::Mat view(960, 1920, CV_8UC3, output_pool.at(out_slot).data,
                     output_pool.at(out_slot).stride);
  EXPECT_GT(cv::countNonZero(view.reshape(1)), 0);
}

TEST(ErpProjector, MapsAreRebuiltOnlyWhenParamsChange) {
  omni::FramePool input_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  omni::FramePool output_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  const int in_slot = input_pool.acquire();
  const int out_slot = output_pool.acquire();
  fill_gradient(input_pool.at(in_slot));

  omni::ErpProjector projector;
  projector.set_rig(make_rig());
  const omni::ProjectionParams params = make_params();

  projector.project(input_pool.at(in_slot), output_pool.at(out_slot), params);
  EXPECT_EQ(projector.map_rebuilds(), 1u);

  projector.project(input_pool.at(in_slot), output_pool.at(out_slot), params);
  EXPECT_EQ(projector.map_rebuilds(), 1u);

  omni::ProjectionParams changed = params;
  changed.yaw_deg = 15.0;
  changed.type = omni::ProjectionType::DynamicErp;
  projector.project(input_pool.at(in_slot), output_pool.at(out_slot), changed);
  EXPECT_EQ(projector.map_rebuilds(), 2u);
}

TEST(ErpProjector, DistortionMapIsAvailableAfterProjection) {
  omni::FramePool input_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  omni::FramePool output_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  const int in_slot = input_pool.acquire();
  const int out_slot = output_pool.acquire();
  fill_gradient(input_pool.at(in_slot));

  omni::ErpProjector projector;
  projector.set_rig(make_rig());
  projector.project(input_pool.at(in_slot), output_pool.at(out_slot),
                    make_params());

  const cv::Mat& heat = projector.distortion();
  EXPECT_EQ(heat.rows, 960);
  EXPECT_EQ(heat.cols, 1920);
}

TEST(ErpProjector, RejectsMismatchedInputSize) {
  omni::FramePool input_pool(2, 640, 320, omni::PixelFormat::BGR24);
  omni::FramePool output_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  const int in_slot = input_pool.acquire();
  const int out_slot = output_pool.acquire();

  omni::ErpProjector projector;
  projector.set_rig(make_rig());
  projector.project(input_pool.at(in_slot), output_pool.at(out_slot),
                    make_params());
  // A mismatched input must not crash; the output stays untouched.
  EXPECT_EQ(projector.map_rebuilds(), 0u);
}

TEST(ErpProjector, RearHalfSamplesRightHalf) {
  omni::FramePool input_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  omni::FramePool output_pool(2, 1920, 960, omni::PixelFormat::BGR24);
  const int in_slot = input_pool.acquire();
  const int out_slot = output_pool.acquire();
  // Front = left half = red, rear = right half = blue (BGR).
  fill_halves(input_pool.at(in_slot), cv::Vec3b(0, 0, 255),
              cv::Vec3b(255, 0, 0));

  omni::ErpProjector projector;
  projector.set_rig(make_rig());
  projector.project(input_pool.at(in_slot), output_pool.at(out_slot),
                    make_params());

  const cv::Mat view(960, 1920, CV_8UC3, output_pool.at(out_slot).data,
                     output_pool.at(out_slot).stride);

  // ERP center (lon=0) is the front lens axis -> pure front (red):
  // high red channel (BGR index 2), low blue channel (BGR index 0).
  const cv::Vec3b center = view.at<cv::Vec3b>(480, 960);
  EXPECT_GT(center[2], 200);
  EXPECT_LT(center[0], 50);

  // Rear lens axis (lon=180) is the ERP left edge x=0 -> pure rear (blue):
  // high blue channel (BGR index 0), low red channel (BGR index 2).
  const cv::Vec3b rear = view.at<cv::Vec3b>(480, 0);
  EXPECT_GT(rear[0], 200);
  EXPECT_LT(rear[2], 50);
}
