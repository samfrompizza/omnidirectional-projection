> Historical implementation plan for the original MVP. It is not the current implementation contract. See `docs/PROJECT_GUIDE.md` for the optical-coordinate workflow implemented on 2026-11-05.

# Omnidirectional Projection MVP Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a standalone C++ application that streams dual-fisheye video from an Insta360 camera (or a file), projects it to ERP / dynamic-ERP with interactive sliders, and reports per-stage latency.

**Architecture:** Four threads (SDK callback, decode, project, render) connected by SPSC ring buffers with drop-oldest policy. Frames live in a fixed pool and move between stages by index, so there is no allocation or copy in the hot path. Projection is a single code path: ERP is dynamic-ERP with an identity rotation matrix.

**Tech Stack:** C++17, CMake 3.22, Insta360 CameraSDK 2.1.8, FFmpeg (libavcodec/libavformat/libavutil/libswscale) with VAAPI, OpenCV 4.5.4, Eigen 3.4.0, yaml-cpp 0.7.0, GLFW 3.3, GLEW 2.2.0, Dear ImGui, GoogleTest 1.11.

**Spec:** `docs/superpowers/specs/2026-11-01-omnidirectional-projection-design.md`

## Global Constraints

- C++17, no exceptions in the hot path, no `shared_ptr` in the hot path.
- No ROS, no Qt, no SDL, no logging library, no serialization library.
- Only these third-party dependencies: Insta360 CameraSDK, FFmpeg, libva, OpenCV, Eigen, yaml-cpp, GLFW, GLEW, Dear ImGui, GoogleTest.
- Camera resolutions, all 30 FPS: `3840x1920`, `2560x1280`, `2304x1152`, `1920x960`.
- Body frame: +X along the front lens axis, +Y right, +Z up, right-handed.
- ERP convention: `lon = (x/W)*2π − π`, `lat = (y/H)*π − π/2`, `ray = (cos(lat)sin(lon), sin(lat), cos(lat)cos(lon))`.
- Fisheye lens frame: Z along the optical axis, X right, Y down; equidistant model `r = f·θ`.
- Frame pool size 12; ring buffer capacity 8; drop-oldest on overflow.
- No emoji in code or comments. No commented-out code. No empty catch blocks.
- Every public function needs at least one caller before commit.

---

## File Structure

```
CMakeLists.txt                       root build, options, subdirectories
config/default.yaml                  runtime configuration
3rdparty/imgui/                      vendored Dear ImGui
3rdparty/insta360_sdk/include/       SDK headers (copied)
3rdparty/insta360_sdk/lib/           libCameraSDK.so (copied)
src/core/log.hpp/.cpp                stderr logger with levels
src/core/frame.hpp                   Frame, PixelFormat, EncodedPacket
src/core/frame_pool.hpp/.cpp         fixed slot pool
src/core/ring_buffer.hpp             SPSC ring buffer, header-only template
src/core/stage_timer.hpp/.cpp        latency percentiles
src/geometry/                        ported from insta360_geometry
src/source/frame_source.hpp          IFrameSource, SourceConfig, SourceInfo
src/source/file_source.hpp/.cpp      video file demuxer
src/source/camera_source.hpp/.cpp    Insta360 SDK stream delegate
src/decode/decoder.hpp               IDecoder
src/decode/ffmpeg_decoder.hpp/.cpp   VAAPI + software fallback
src/project/projection_params.hpp    ProjectionParams, ProjectionType
src/project/map_builder.hpp/.cpp     fisheye -> ERP map generation
src/project/distortion_map.hpp/.cpp  Jacobian-based distortion heatmap
src/project/projector.hpp            IProjector
src/project/erp_projector.hpp/.cpp   CPU implementation with map cache
src/app/config.hpp/.cpp              YAML load/save/validate
src/app/pipeline.hpp/.cpp            thread orchestration
src/ui/app.hpp/.cpp                  GLFW + ImGui shell
src/ui/view_panel.hpp/.cpp           view area, curtain selector
src/ui/stats_panel.hpp/.cpp          latency table
src/app/main.cpp                     entry point
tests/                               GoogleTest suites, one per module
```

---

### Task 1: Project skeleton and build system

**Files:**
- Create: `CMakeLists.txt`
- Create: `src/core/log.hpp`
- Create: `src/core/log.cpp`
- Create: `tests/test_log.cpp`
- Create: `tests/CMakeLists.txt`
- Create: `.gitignore`
- Copy: `3rdparty/insta360_sdk/include/*.h` from `~/ros2_ws/src/insta360_ros_driver/include/`
- Copy: `3rdparty/insta360_sdk/lib/libCameraSDK.so` from `~/ros2_ws/src/insta360_ros_driver/lib/`

**Interfaces:**
- Consumes: nothing.
- Produces: `namespace omni { enum class LogLevel { Info, Warn, Error }; void log(LogLevel, const std::string&); void set_log_file(const std::string&); }`

- [ ] **Step 1: Copy the SDK into the repository**

```bash
mkdir -p 3rdparty/insta360_sdk/include 3rdparty/insta360_sdk/lib
cp ~/ros2_ws/src/insta360_ros_driver/include/*.h 3rdparty/insta360_sdk/include/
cp ~/ros2_ws/src/insta360_ros_driver/lib/libCameraSDK.so 3rdparty/insta360_sdk/lib/
ls 3rdparty/insta360_sdk/include 3rdparty/insta360_sdk/lib
```

Expected: six headers (`camera.h`, `device_discovery.h`, `ins_types.h`, `photography_settings.h`, `stream_delegate.h`, `stream_types.h`) and `libCameraSDK.so`.

- [ ] **Step 2: Write the failing test**

`tests/test_log.cpp`:

```cpp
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
```

- [ ] **Step 3: Run the test to verify it fails**

Run: `cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build --output-on-failure`
Expected: configure or compile failure — `core/log.hpp` does not exist.

- [ ] **Step 4: Write the logger**

`src/core/log.hpp`:

```cpp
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
```

`src/core/log.cpp`:

```cpp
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
```

- [ ] **Step 5: Write the build files**

`CMakeLists.txt`:

```cmake
cmake_minimum_required(VERSION 3.22)
project(omnidirectional_projection LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(AVCODEC REQUIRED libavcodec)
pkg_check_modules(AVFORMAT REQUIRED libavformat)
pkg_check_modules(AVUTIL REQUIRED libavutil)
pkg_check_modules(SWSCALE REQUIRED libswscale)
pkg_check_modules(LIBVA REQUIRED libva)

add_library(omni_core STATIC
  src/core/log.cpp
)
target_include_directories(omni_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)

enable_testing()
add_subdirectory(tests)
```

`tests/CMakeLists.txt`:

```cmake
find_package(GTest REQUIRED)

function(omni_add_test name)
  add_executable(${name} ${name}.cpp)
  target_link_libraries(${name} PRIVATE omni_core GTest::gtest GTest::gtest_main)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

omni_add_test(test_log)
```

`.gitignore`:

```
build/
compile_commands.json
*.log
```

- [ ] **Step 6: Run the test to verify it passes**

Run: `cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build --output-on-failure`
Expected: `100% tests passed, 0 tests failed out of 1`.

- [ ] **Step 7: Commit**

```bash
git add CMakeLists.txt .gitignore src/core/log.hpp src/core/log.cpp tests/CMakeLists.txt tests/test_log.cpp 3rdparty/insta360_sdk
git commit -m "build: project skeleton, logger, vendored Insta360 SDK"
```

---

### Task 2: Port the geometry module

**Files:**
- Create: `src/geometry/camera_model.hpp`
- Create: `src/geometry/lens_params.hpp`
- Create: `src/geometry/fisheye_model.hpp`
- Create: `src/geometry/equidistant_model.hpp`
- Create: `src/geometry/equidistant_model.cpp`
- Create: `src/geometry/fisheye_camera.hpp`
- Create: `src/geometry/fisheye_camera.cpp`
- Create: `src/geometry/equirectangular_camera.hpp`
- Create: `src/geometry/equirectangular_camera.cpp`
- Create: `tests/test_equidistant_model.cpp`
- Create: `tests/test_fisheye_camera.cpp`
- Create: `tests/test_equirectangular_camera.cpp`
- Create: `tests/test_erp_convention.cpp`
- Create: `tests/test_lens_params.cpp`
- Create: `tests/test_fisheye_model.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: nothing.
- Produces: `namespace insta360_geometry` with `struct LensParams { double fx, fy, cx, cy; }`, `class FisheyeModel` (`pixelToRay`, `rayToPixel`), `class EquidistantModel : public FisheyeModel`, `class CameraModel` (`pixelToQuaternion`, `quaternionToPixel`), `class FisheyeCamera : public CameraModel`, `class EquirectangularCamera : public CameraModel`.

- [ ] **Step 1: Copy the sources and tests verbatim**

```bash
mkdir -p src/geometry
SRC=~/ros2_ws/src/insta360_perception/insta360_geometry
cp $SRC/include/insta360_geometry/camera_model.hpp src/geometry/
cp $SRC/include/insta360_geometry/lens_params.hpp src/geometry/
cp $SRC/include/insta360_geometry/fisheye_model.hpp src/geometry/
cp $SRC/include/insta360_geometry/equidistant_model.hpp src/geometry/
cp $SRC/include/insta360_geometry/fisheye_camera.hpp src/geometry/
cp $SRC/include/insta360_geometry/equirectangular_camera.hpp src/geometry/
cp $SRC/src/equidistant_model.cpp src/geometry/
cp $SRC/src/fisheye_camera.cpp src/geometry/
cp $SRC/src/equirectangular_camera.cpp src/geometry/
cp $SRC/test/test_equidistant_model.cpp tests/
cp $SRC/test/test_fisheye_camera.cpp tests/
cp $SRC/test/test_equirectangular_camera.cpp tests/
cp $SRC/test/test_erp_convention.cpp tests/
cp $SRC/test/test_lens_params.cpp tests/
cp $SRC/test/test_fisheye_model.cpp tests/
```

- [ ] **Step 2: Fix the include paths**

The copied files include `"insta360_geometry/xxx.hpp"`. Rewrite them to `"geometry/xxx.hpp"`:

```bash
sed -i 's|#include "insta360_geometry/|#include "geometry/|g' src/geometry/*.cpp src/geometry/*.hpp tests/test_equidistant_model.cpp tests/test_fisheye_camera.cpp tests/test_equirectangular_camera.cpp tests/test_erp_convention.cpp tests/test_lens_params.cpp tests/test_fisheye_model.cpp
grep -rn "insta360_geometry/" src/geometry tests || echo "no stale includes"
```

Expected: `no stale includes`.

- [ ] **Step 3: Add the geometry library to the build**

In `CMakeLists.txt`, after `add_library(omni_core STATIC ...)`:

```cmake
add_library(omni_geometry STATIC
  src/geometry/equidistant_model.cpp
  src/geometry/fisheye_camera.cpp
  src/geometry/equirectangular_camera.cpp
)
target_include_directories(omni_geometry PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_geometry PUBLIC Eigen3::Eigen ${OpenCV_LIBS})
```

In `tests/CMakeLists.txt`, append:

```cmake
foreach(geom_test test_equidistant_model test_fisheye_camera
                   test_equirectangular_camera test_erp_convention
                   test_lens_params test_fisheye_model)
  add_executable(${geom_test} ${geom_test}.cpp)
  target_link_libraries(${geom_test} PRIVATE omni_geometry GTest::gtest GTest::gtest_main)
  add_test(NAME ${geom_test} COMMAND ${geom_test})
endforeach()
```

- [ ] **Step 4: Run the tests to verify they pass**

Run: `cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build --output-on-failure`
Expected: 7 test executables pass, 0 failures. The geometry tests are ported, not rewritten, so they must pass unchanged.

- [ ] **Step 5: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/geometry tests/test_equidistant_model.cpp tests/test_fisheye_camera.cpp tests/test_equirectangular_camera.cpp tests/test_erp_convention.cpp tests/test_lens_params.cpp tests/test_fisheye_model.cpp
git commit -m "feat: port geometry module from insta360_geometry"
```

---

### Task 3: Core frame types, pool, and ring buffer

**Files:**
- Create: `src/core/frame.hpp`
- Create: `src/core/frame_pool.hpp`
- Create: `src/core/frame_pool.cpp`
- Create: `src/core/ring_buffer.hpp`
- Create: `tests/test_frame_pool.cpp`
- Create: `tests/test_ring_buffer.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: nothing.
- Produces:
  - `enum class omni::PixelFormat { BGR24, NV12 }`
  - `struct omni::Frame { uint8_t* data; int width, height, stride; PixelFormat fmt; int64_t capture_ts_ns; int64_t stage_ts_ns[5]; uint32_t seq; }`
  - `struct omni::EncodedPacket { std::vector<uint8_t> data; int64_t ts_ns; bool keyframe; }`
  - `class omni::FramePool` — `explicit FramePool(int slots, int width, int height, PixelFormat fmt)`, `int acquire()`, `void release(int index)`, `Frame& at(int index)`, `int capacity() const`
  - `template <typename T, size_t N> class omni::RingBuffer` — `bool push(const T&)`, `bool pop(T&)`, `size_t dropped() const`, `size_t size() const`

- [ ] **Step 1: Write the failing tests**

`tests/test_frame_pool.cpp`:

```cpp
#include <gtest/gtest.h>

#include "core/frame_pool.hpp"

TEST(FramePool, AcquiresDistinctSlots) {
  omni::FramePool pool(4, 64, 32, omni::PixelFormat::BGR24);
  const int a = pool.acquire();
  const int b = pool.acquire();
  EXPECT_GE(a, 0);
  EXPECT_GE(b, 0);
  EXPECT_NE(a, b);
}

TEST(FramePool, ReleasedSlotIsReusable) {
  omni::FramePool pool(2, 64, 32, omni::PixelFormat::BGR24);
  const int a = pool.acquire();
  pool.release(a);
  const int b = pool.acquire();
  EXPECT_EQ(a, b);
}

TEST(FramePool, ExhaustionReturnsMinusOne) {
  omni::FramePool pool(2, 64, 32, omni::PixelFormat::BGR24);
  EXPECT_GE(pool.acquire(), 0);
  EXPECT_GE(pool.acquire(), 0);
  EXPECT_EQ(pool.acquire(), -1);
}

TEST(FramePool, SlotDescribesBufferGeometry) {
  omni::FramePool pool(2, 64, 32, omni::PixelFormat::BGR24);
  const int index = pool.acquire();
  const omni::Frame& frame = pool.at(index);
  EXPECT_EQ(frame.width, 64);
  EXPECT_EQ(frame.height, 32);
  EXPECT_EQ(frame.stride, 64 * 3);
  EXPECT_EQ(frame.fmt, omni::PixelFormat::BGR24);
  EXPECT_NE(frame.data, nullptr);
}
```

`tests/test_ring_buffer.cpp`:

```cpp
#include <gtest/gtest.h>

#include "core/ring_buffer.hpp"

TEST(RingBuffer, PushPopPreservesOrder) {
  omni::RingBuffer<int, 4> buffer;
  EXPECT_TRUE(buffer.push(1));
  EXPECT_TRUE(buffer.push(2));
  int value = 0;
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 1);
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 2);
}

TEST(RingBuffer, PopOnEmptyReturnsFalse) {
  omni::RingBuffer<int, 4> buffer;
  int value = 0;
  EXPECT_FALSE(buffer.pop(value));
  EXPECT_EQ(buffer.dropped(), 0u);
}

TEST(RingBuffer, OverflowDropsOldest) {
  omni::RingBuffer<int, 2> buffer;
  EXPECT_TRUE(buffer.push(1));
  EXPECT_TRUE(buffer.push(2));
  EXPECT_TRUE(buffer.push(3));
  EXPECT_EQ(buffer.dropped(), 1u);
  int value = 0;
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 2);
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 3);
}

TEST(RingBuffer, SizeTracksOccupancy) {
  omni::RingBuffer<int, 4> buffer;
  EXPECT_EQ(buffer.size(), 0u);
  buffer.push(7);
  EXPECT_EQ(buffer.size(), 1u);
  int value = 0;
  buffer.pop(value);
  EXPECT_EQ(buffer.size(), 0u);
}
```

- [ ] **Step 2: Run the tests to verify they fail**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `core/frame_pool.hpp` and `core/ring_buffer.hpp` do not exist.

- [ ] **Step 3: Write the frame types**

`src/core/frame.hpp`:

```cpp
#pragma once

#include <cstdint>
#include <vector>

namespace omni {

enum class PixelFormat { BGR24, NV12 };

// Describes a buffer owned by a FramePool slot. Does not own memory.
struct Frame {
  uint8_t* data = nullptr;
  int width = 0;
  int height = 0;
  int stride = 0;
  PixelFormat fmt = PixelFormat::BGR24;
  int64_t capture_ts_ns = 0;
  // Indexed by Stage: sdk, decode, project, upload, render.
  int64_t stage_ts_ns[5] = {0, 0, 0, 0, 0};
  uint32_t seq = 0;
};

enum Stage { kStageSdk = 0, kStageDecode = 1, kStageProject = 2,
             kStageUpload = 3, kStageRender = 4, kStageCount = 5 };

// One compressed video packet as delivered by a source.
struct EncodedPacket {
  std::vector<uint8_t> data;
  int64_t ts_ns = 0;
  bool keyframe = false;
};

}  // namespace omni
```

- [ ] **Step 4: Write the frame pool**

`src/core/frame_pool.hpp`:

```cpp
#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

#include "core/frame.hpp"

namespace omni {

// Fixed set of preallocated frame buffers. Slots are handed out by index so
// that no allocation happens while streaming.
class FramePool {
 public:
  FramePool(int slots, int width, int height, PixelFormat fmt);

  // Returns a slot index, or -1 when every slot is in use.
  int acquire();

  void release(int index);

  Frame& at(int index);
  const Frame& at(int index) const;

  int capacity() const { return static_cast<int>(slots_.size()); }

 private:
  struct Slot {
    std::vector<uint8_t> storage;
    Frame frame;
    std::atomic<bool> in_use{false};
  };

  std::vector<Slot> slots_;
};

}  // namespace omni
```

`src/core/frame_pool.cpp`:

```cpp
#include "core/frame_pool.hpp"

#include <stdexcept>

namespace omni {
namespace {

int bytes_per_pixel(PixelFormat fmt) {
  switch (fmt) {
    case PixelFormat::BGR24:
      return 3;
    case PixelFormat::NV12:
      return 1;
  }
  return 3;
}

}  // namespace

FramePool::FramePool(int slots, int width, int height, PixelFormat fmt) {
  if (slots <= 0 || width <= 0 || height <= 0) {
    throw std::invalid_argument("FramePool requires positive dimensions");
  }
  const int bpp = bytes_per_pixel(fmt);
  const size_t row_bytes = static_cast<size_t>(width) * bpp;
  // NV12 stores a full luma plane plus a half-height interleaved chroma plane.
  const size_t total = fmt == PixelFormat::NV12
                           ? row_bytes * height * 3 / 2
                           : row_bytes * height;
  slots_.resize(static_cast<size_t>(slots));
  for (Slot& slot : slots_) {
    slot.storage.assign(total, 0);
    slot.frame.data = slot.storage.data();
    slot.frame.width = width;
    slot.frame.height = height;
    slot.frame.stride = static_cast<int>(row_bytes);
    slot.frame.fmt = fmt;
  }
}

int FramePool::acquire() {
  for (size_t i = 0; i < slots_.size(); ++i) {
    bool expected = false;
    if (slots_[i].in_use.compare_exchange_strong(expected, true)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void FramePool::release(int index) {
  if (index < 0 || index >= capacity()) {
    return;
  }
  slots_[static_cast<size_t>(index)].in_use.store(false);
}

Frame& FramePool::at(int index) { return slots_[static_cast<size_t>(index)].frame; }

const Frame& FramePool::at(int index) const {
  return slots_[static_cast<size_t>(index)].frame;
}

}  // namespace omni
```

- [ ] **Step 5: Write the ring buffer**

`src/core/ring_buffer.hpp`:

```cpp
#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace omni {

// Single-producer single-consumer ring buffer. On overflow the oldest entry is
// overwritten and counted in dropped(), so a slow consumer never blocks the
// producer and never falls progressively behind.
template <typename T, size_t N>
class RingBuffer {
 public:
  static_assert(N >= 2, "RingBuffer needs at least two slots");

  bool push(const T& value) {
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t next = (head + 1) % N;
    if (next == tail_.load(std::memory_order_acquire)) {
      // Full: advance the tail, discarding the oldest entry.
      tail_.store((tail_.load(std::memory_order_relaxed) + 1) % N,
                  std::memory_order_release);
      dropped_.fetch_add(1, std::memory_order_relaxed);
    }
    slots_[head] = value;
    head_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(T& out) {
    const size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    out = slots_[tail];
    tail_.store((tail + 1) % N, std::memory_order_release);
    return true;
  }

  size_t size() const {
    const size_t head = head_.load(std::memory_order_acquire);
    const size_t tail = tail_.load(std::memory_order_acquire);
    return (head + N - tail) % N;
  }

  size_t dropped() const { return dropped_.load(std::memory_order_relaxed); }

 private:
  std::array<T, N> slots_{};
  std::atomic<size_t> head_{0};
  std::atomic<size_t> tail_{0};
  std::atomic<size_t> dropped_{0};
};

}  // namespace omni
```

- [ ] **Step 6: Wire into the build**

In `CMakeLists.txt`, add `src/core/frame_pool.cpp` to `omni_core` sources.

In `tests/CMakeLists.txt`, append:

```cmake
omni_add_test(test_frame_pool)
omni_add_test(test_ring_buffer)
```

- [ ] **Step 7: Run the tests to verify they pass**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure`
Expected: all tests pass, including the four `FramePool` and four `RingBuffer` cases.

- [ ] **Step 8: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/core/frame.hpp src/core/frame_pool.hpp src/core/frame_pool.cpp src/core/ring_buffer.hpp tests/test_frame_pool.cpp tests/test_ring_buffer.cpp
git commit -m "feat: frame types, frame pool, SPSC ring buffer"
```

---

### Task 4: Stage timer with percentiles

**Files:**
- Create: `src/core/stage_timer.hpp`
- Create: `src/core/stage_timer.cpp`
- Create: `tests/test_stage_timer.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: nothing.
- Produces: `class omni::StageTimer` — `void add(int64_t ns)`, `int64_t percentile(double p) const`, `double mean() const`, `size_t count() const`, `void reset()`. Percentile uses nearest-rank on a sorted copy of the last 256 samples.

- [ ] **Step 1: Write the failing test**

`tests/test_stage_timer.cpp`:

```cpp
#include <gtest/gtest.h>

#include "core/stage_timer.hpp"

TEST(StageTimer, EmptyTimerReportsZero) {
  omni::StageTimer timer;
  EXPECT_EQ(timer.count(), 0u);
  EXPECT_EQ(timer.percentile(0.5), 0);
  EXPECT_DOUBLE_EQ(timer.mean(), 0.0);
}

TEST(StageTimer, PercentileOfKnownSequence) {
  omni::StageTimer timer;
  for (int i = 1; i <= 100; ++i) {
    timer.add(i * 1000);
  }
  EXPECT_EQ(timer.count(), 100u);
  EXPECT_EQ(timer.percentile(0.50), 50000);
  EXPECT_EQ(timer.percentile(0.95), 95000);
  EXPECT_EQ(timer.percentile(1.00), 100000);
}

TEST(StageTimer, MeanOfKnownSequence) {
  omni::StageTimer timer;
  timer.add(1000);
  timer.add(3000);
  EXPECT_DOUBLE_EQ(timer.mean(), 2000.0);
}

TEST(StageTimer, ResetClearsSamples) {
  omni::StageTimer timer;
  timer.add(5000);
  timer.reset();
  EXPECT_EQ(timer.count(), 0u);
}

TEST(StageTimer, KeepsOnlyRecentWindow) {
  omni::StageTimer timer;
  for (int i = 0; i < 300; ++i) {
    timer.add(1000);
  }
  EXPECT_EQ(timer.count(), 256u);
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `core/stage_timer.hpp` does not exist.

- [ ] **Step 3: Write the implementation**

`src/core/stage_timer.hpp`:

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace omni {

// Rolling window of latency samples with percentile queries. Not thread safe;
// each stage owns its own timer and the UI reads a snapshot.
class StageTimer {
 public:
  static constexpr size_t kWindow = 256;

  void add(int64_t ns);
  int64_t percentile(double p) const;
  double mean() const;
  size_t count() const { return count_; }
  void reset();

 private:
  std::array<int64_t, kWindow> samples_{};
  size_t count_ = 0;
  size_t next_ = 0;
};

}  // namespace omni
```

`src/core/stage_timer.cpp`:

```cpp
#include "core/stage_timer.hpp"

#include <algorithm>
#include <vector>

namespace omni {

void StageTimer::add(int64_t ns) {
  samples_[next_] = ns;
  next_ = (next_ + 1) % kWindow;
  if (count_ < kWindow) {
    ++count_;
  }
}

int64_t StageTimer::percentile(double p) const {
  if (count_ == 0) {
    return 0;
  }
  std::vector<int64_t> sorted(samples_.begin(),
                              samples_.begin() + static_cast<long>(count_));
  std::sort(sorted.begin(), sorted.end());
  const double clamped = std::min(1.0, std::max(0.0, p));
  size_t rank = static_cast<size_t>(clamped * static_cast<double>(sorted.size()));
  if (rank >= sorted.size()) {
    rank = sorted.size() - 1;
  }
  return sorted[rank];
}

double StageTimer::mean() const {
  if (count_ == 0) {
    return 0.0;
  }
  int64_t total = 0;
  for (size_t i = 0; i < count_; ++i) {
    total += samples_[i];
  }
  return static_cast<double>(total) / static_cast<double>(count_);
}

void StageTimer::reset() {
  count_ = 0;
  next_ = 0;
}

}  // namespace omni
```

- [ ] **Step 4: Wire into the build**

Add `src/core/stage_timer.cpp` to `omni_core` in `CMakeLists.txt`; append `omni_add_test(test_stage_timer)` to `tests/CMakeLists.txt`.

- [ ] **Step 5: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure`
Expected: all tests pass.

- [ ] **Step 6: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/core/stage_timer.hpp src/core/stage_timer.cpp tests/test_stage_timer.cpp
git commit -m "feat: stage timer with p50/p95 latency percentiles"
```

---

### Task 5: Source interface and file source

**Files:**
- Create: `src/source/frame_source.hpp`
- Create: `src/source/file_source.hpp`
- Create: `src/source/file_source.cpp`
- Create: `tests/test_file_source.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `omni::EncodedPacket` (Task 3).
- Produces:
  - `struct omni::SourceConfig { std::string file; std::string resolution; int bitrate; }`
  - `struct omni::SourceInfo { int width; int height; bool h265; bool connected; std::string reason; }`
  - `class omni::IFrameSource` — `virtual bool start(const SourceConfig&)`, `virtual void stop()`, `virtual bool pollEncoded(EncodedPacket&)`, `virtual SourceInfo info() const`, virtual destructor
  - `class omni::FileSource : public IFrameSource` — `explicit FileSource()`, plus the four overrides

- [ ] **Step 1: Write the failing test**

`tests/test_file_source.cpp`:

```cpp
#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "source/file_source.hpp"

namespace {

// Writes a tiny H.264 elementary stream by copying the first N bytes of a
// fixture produced with ffmpeg. The fixture is generated by the test itself so
// the repository carries no binary blob.
std::string make_fixture() {
  const std::string path = "/tmp/omni_test_fixture.h264";
  const std::string cmd =
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=1920x960:rate=30"
      " -t 1 -c:v libx264 -preset ultrafast -pix_fmt yuv420p " + path;
  if (std::system(cmd.c_str()) != 0) {
    return std::string();
  }
  return path;
}

}  // namespace

TEST(FileSource, MissingFileFailsToStart) {
  omni::FileSource source;
  omni::SourceConfig config;
  config.file = "/tmp/omni_does_not_exist.mp4";
  EXPECT_FALSE(source.start(config));
  EXPECT_FALSE(source.info().connected);
  EXPECT_FALSE(source.info().reason.empty());
}

TEST(FileSource, ReadsPacketsFromFixture) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty()) << "ffmpeg fixture generation failed";

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));
  EXPECT_TRUE(source.info().connected);
  EXPECT_EQ(source.info().width, 1920);
  EXPECT_EQ(source.info().height, 960);

  omni::EncodedPacket packet;
  int packets = 0;
  while (packets < 10 && source.pollEncoded(packet)) {
    EXPECT_FALSE(packet.data.empty());
    ++packets;
  }
  EXPECT_GT(packets, 0);
  source.stop();
}

TEST(FileSource, PollAfterStopReturnsFalse) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty());

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));
  source.stop();

  omni::EncodedPacket packet;
  EXPECT_FALSE(source.pollEncoded(packet));
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `source/file_source.hpp` does not exist.

- [ ] **Step 3: Write the interface**

`src/source/frame_source.hpp`:

```cpp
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
```

- [ ] **Step 4: Write the file source**

`src/source/file_source.hpp`:

```cpp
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

  bool start(const SourceConfig& config) override;
  void stop() override;
  bool pollEncoded(EncodedPacket& out) override;
  SourceInfo info() const override;

 private:
  AVFormatContext* format_ = nullptr;
  int stream_index_ = -1;
  SourceInfo info_;
  bool eof_ = false;
};

}  // namespace omni
```

`src/source/file_source.cpp`:

```cpp
#include "source/file_source.hpp"

#include <cstring>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
}

#include "core/log.hpp"

namespace omni {

FileSource::~FileSource() { stop(); }

bool FileSource::start(const SourceConfig& config) {
  stop();
  info_ = SourceInfo{};

  if (config.file.empty()) {
    info_.reason = "no file path given";
    return false;
  }

  if (avformat_open_input(&format_, config.file.c_str(), nullptr, nullptr) < 0) {
    info_.reason = "cannot open " + config.file;
    log(LogLevel::Error, info_.reason);
    format_ = nullptr;
    return false;
  }

  if (avformat_find_stream_info(format_, nullptr) < 0) {
    info_.reason = "cannot read stream info from " + config.file;
    log(LogLevel::Error, info_.reason);
    stop();
    return false;
  }

  stream_index_ = av_find_best_stream(format_, AVMEDIA_TYPE_VIDEO, -1, -1,
                                      nullptr, 0);
  if (stream_index_ < 0) {
    info_.reason = "no video stream in " + config.file;
    log(LogLevel::Error, info_.reason);
    stop();
    return false;
  }

  const AVCodecParameters* params = format_->streams[stream_index_]->codecpar;
  info_.width = params->width;
  info_.height = params->height;
  info_.h265 = params->codec_id == AV_CODEC_ID_HEVC;
  info_.connected = true;
  eof_ = false;
  log(LogLevel::Info, "file source opened: " + config.file);
  return true;
}

void FileSource::stop() {
  if (format_ != nullptr) {
    avformat_close_input(&format_);
    format_ = nullptr;
  }
  stream_index_ = -1;
  eof_ = false;
  info_.connected = false;
}

bool FileSource::pollEncoded(EncodedPacket& out) {
  if (format_ == nullptr || eof_) {
    return false;
  }

  AVPacket* packet = av_packet_alloc();
  if (packet == nullptr) {
    return false;
  }

  const int result = av_read_frame(format_, packet);
  if (result < 0) {
    av_packet_free(&packet);
    eof_ = true;
    return false;
  }

  if (packet->stream_index != stream_index_) {
    av_packet_free(&packet);
    return false;
  }

  out.data.assign(packet->data, packet->data + packet->size);
  out.ts_ns = packet->pts >= 0
                  ? av_rescale_q(packet->pts,
                                 format_->streams[stream_index_]->time_base,
                                 AVRational{1, 1000000000})
                  : 0;
  out.keyframe = (packet->flags & AV_PKT_FLAG_KEY) != 0;
  av_packet_free(&packet);
  return true;
}

SourceInfo FileSource::info() const { return info_; }

}  // namespace omni
```

- [ ] **Step 5: Wire into the build**

In `CMakeLists.txt`, add a library after `omni_geometry`:

```cmake
add_library(omni_source STATIC
  src/source/file_source.cpp
)
target_include_directories(omni_source PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_source PUBLIC omni_core
  ${AVFORMAT_LIBRARIES} ${AVCODEC_LIBRARIES} ${AVUTIL_LIBRARIES})
target_include_directories(omni_source PUBLIC ${AVFORMAT_INCLUDE_DIRS} ${AVCODEC_INCLUDE_DIRS} ${AVUTIL_INCLUDE_DIRS})
```

In `tests/CMakeLists.txt`, append:

```cmake
add_executable(test_file_source test_file_source.cpp)
target_link_libraries(test_file_source PRIVATE omni_source GTest::gtest GTest::gtest_main)
add_test(NAME test_file_source COMMAND test_file_source)
```

- [ ] **Step 6: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_file_source`
Expected: 3 tests pass. If `ffmpeg` is missing the fixture test fails with an explicit message; install it with `sudo apt install ffmpeg`.

- [ ] **Step 7: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/source/frame_source.hpp src/source/file_source.hpp src/source/file_source.cpp tests/test_file_source.cpp
git commit -m "feat: frame source interface and file demuxer"
```

---

### Task 6: FFmpeg decoder with VAAPI and software fallback

**Files:**
- Create: `src/decode/decoder.hpp`
- Create: `src/decode/ffmpeg_decoder.hpp`
- Create: `src/decode/ffmpeg_decoder.cpp`
- Create: `tests/test_ffmpeg_decoder.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `omni::EncodedPacket`, `omni::Frame`, `omni::FramePool` (Task 3).
- Produces:
  - `class omni::IDecoder` — `virtual bool open(bool h265, bool prefer_hw)`, `virtual bool decode(const EncodedPacket&, Frame& out)`, `virtual bool hardware() const`, `virtual void close()`, virtual destructor
  - `class omni::FfmpegDecoder : public IDecoder` — same four methods plus `int consecutive_errors() const`

- [ ] **Step 1: Write the failing test**

`tests/test_ffmpeg_decoder.cpp`:

```cpp
#include <gtest/gtest.h>

#include <cstdlib>
#include <string>

#include "core/frame_pool.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "source/file_source.hpp"

namespace {

std::string make_fixture() {
  const std::string path = "/tmp/omni_decoder_fixture.h264";
  const std::string cmd =
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=1920x960:rate=30"
      " -t 1 -c:v libx264 -preset ultrafast -pix_fmt yuv420p " + path;
  if (std::system(cmd.c_str()) != 0) {
    return std::string();
  }
  return path;
}

}  // namespace

TEST(FfmpegDecoder, DecodesFixtureToBgrFrames) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty()) << "ffmpeg fixture generation failed";

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));

  omni::FfmpegDecoder decoder;
  ASSERT_TRUE(decoder.open(source.info().h265, /*prefer_hw=*/true));

  omni::FramePool pool(4, source.info().width, source.info().height,
                       omni::PixelFormat::BGR24);

  omni::EncodedPacket packet;
  int decoded = 0;
  while (decoded < 5 && source.pollEncoded(packet)) {
    const int slot = pool.acquire();
    ASSERT_GE(slot, 0);
    omni::Frame& frame = pool.at(slot);
    if (decoder.decode(packet, frame)) {
      EXPECT_EQ(frame.width, 1920);
      EXPECT_EQ(frame.height, 960);
      EXPECT_EQ(frame.fmt, omni::PixelFormat::BGR24);
      EXPECT_NE(frame.data, nullptr);
      ++decoded;
    }
    pool.release(slot);
  }
  EXPECT_GT(decoded, 0);
  decoder.close();
  source.stop();
}

TEST(FfmpegDecoder, SoftwareFallbackDecodes) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty());

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));

  omni::FfmpegDecoder decoder;
  ASSERT_TRUE(decoder.open(source.info().h265, /*prefer_hw=*/false));
  EXPECT_FALSE(decoder.hardware());

  omni::FramePool pool(4, source.info().width, source.info().height,
                       omni::PixelFormat::BGR24);
  omni::EncodedPacket packet;
  int decoded = 0;
  while (decoded < 3 && source.pollEncoded(packet)) {
    const int slot = pool.acquire();
    ASSERT_GE(slot, 0);
    if (decoder.decode(packet, pool.at(slot))) {
      ++decoded;
    }
    pool.release(slot);
  }
  EXPECT_GT(decoded, 0);
  decoder.close();
  source.stop();
}

TEST(FfmpegDecoder, DecodeBeforeOpenReturnsFalse) {
  omni::FfmpegDecoder decoder;
  omni::EncodedPacket packet;
  omni::Frame frame;
  EXPECT_FALSE(decoder.decode(packet, frame));
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `decode/ffmpeg_decoder.hpp` does not exist.

- [ ] **Step 3: Write the interface**

`src/decode/decoder.hpp`:

```cpp
#pragma once

#include "core/frame.hpp"

namespace omni {

// Turns compressed packets into BGR24 frames written into a pool slot.
class IDecoder {
 public:
  virtual ~IDecoder() = default;

  virtual bool open(bool h265, bool prefer_hw) = 0;
  virtual void close() = 0;

  // Returns true when a frame was produced. The caller owns the slot.
  virtual bool decode(const EncodedPacket& packet, Frame& out) = 0;

  virtual bool hardware() const = 0;
};

}  // namespace omni
```

- [ ] **Step 4: Write the decoder header**

`src/decode/ffmpeg_decoder.hpp`:

```cpp
#pragma once

#include <cstdint>

#include "decode/decoder.hpp"

struct AVCodec;
struct AVCodecContext;
struct AVCodecParserContext;
struct AVPacket;
struct AVFrame;
struct SwsContext;
struct AVBufferRef;

namespace omni {

// H.264/H.265 decoder. Tries VAAPI first, falls back to software when the
// hardware path is unavailable or fails mid-stream.
class FfmpegDecoder : public IDecoder {
 public:
  FfmpegDecoder() = default;
  ~FfmpegDecoder() override;

  bool open(bool h265, bool prefer_hw) override;
  void close() override;
  bool decode(const EncodedPacket& packet, Frame& out) override;
  bool hardware() const override { return hardware_; }

  int consecutive_errors() const { return consecutive_errors_; }

 private:
  bool open_hardware(bool h265);
  bool open_software(bool h265);
  bool convert_to_bgr(AVFrame* source, Frame& out);
  void reset_parser();

  AVCodec* codec_ = nullptr;
  AVCodecContext* codec_ctx_ = nullptr;
  AVCodecParserContext* parser_ = nullptr;
  AVPacket* packet_ = nullptr;
  AVFrame* hw_frame_ = nullptr;
  AVFrame* sw_frame_ = nullptr;
  SwsContext* sws_ = nullptr;
  AVBufferRef* hw_device_ = nullptr;
  int hw_pix_fmt_ = -1;
  bool hardware_ = false;
  bool h265_ = false;
  int consecutive_errors_ = 0;
  int last_width_ = 0;
  int last_height_ = 0;
};

}  // namespace omni
```

- [ ] **Step 5: Write the decoder implementation**

`src/decode/ffmpeg_decoder.cpp`:

```cpp
#include "decode/ffmpeg_decoder.hpp"

#include <algorithm>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include "core/log.hpp"

namespace omni {
namespace {

constexpr int kMaxConsecutiveErrors = 30;

AVPixelFormat pick_hw_format(AVCodecContext* ctx,
                             const AVPixelFormat* formats) {
  const auto wanted = static_cast<AVPixelFormat>(ctx->opaque != nullptr
                                                     ? *static_cast<int*>(ctx->opaque)
                                                     : AV_PIX_FMT_NONE);
  for (const AVPixelFormat* p = formats; *p != AV_PIX_FMT_NONE; ++p) {
    if (*p == wanted) {
      return *p;
    }
  }
  return AV_PIX_FMT_NONE;
}

}  // namespace

FfmpegDecoder::~FfmpegDecoder() { close(); }

bool FfmpegDecoder::open(bool h265, bool prefer_hw) {
  close();
  h265_ = h265;
  if (prefer_hw && open_hardware(h265)) {
    return true;
  }
  return open_software(h265);
}

bool FfmpegDecoder::open_hardware(bool h265) {
  const AVCodecID id = h265 ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264;
  if (av_hwdevice_ctx_create(&hw_device_, AV_HWDEVICE_TYPE_VAAPI, nullptr,
                             nullptr, 0) < 0) {
    log(LogLevel::Warn, "VAAPI device unavailable, using software decode");
    return false;
  }

  codec_ = avcodec_find_decoder(id);
  if (codec_ == nullptr) {
    av_buffer_unref(&hw_device_);
    return false;
  }

  codec_ctx_ = avcodec_alloc_context3(codec_);
  if (codec_ctx_ == nullptr) {
    av_buffer_unref(&hw_device_);
    return false;
  }

  hw_pix_fmt_ = AV_PIX_FMT_VAAPI;
  codec_ctx_->opaque = &hw_pix_fmt_;
  codec_ctx_->get_format = pick_hw_format;
  codec_ctx_->hw_device_ctx = av_buffer_ref(hw_device_);

  if (avcodec_open2(codec_ctx_, codec_, nullptr) < 0) {
    log(LogLevel::Warn, "VAAPI decoder failed to open, using software decode");
    close();
    return false;
  }

  parser_ = av_parser_init(codec_->id);
  packet_ = av_packet_alloc();
  hw_frame_ = av_frame_alloc();
  sw_frame_ = av_frame_alloc();
  hardware_ = true;
  log(LogLevel::Info, "decoder: VAAPI");
  return true;
}

bool FfmpegDecoder::open_software(bool h265) {
  const AVCodecID id = h265 ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264;
  codec_ = avcodec_find_decoder(id);
  if (codec_ == nullptr) {
    log(LogLevel::Error, "no decoder available for this codec");
    return false;
  }

  codec_ctx_ = avcodec_alloc_context3(codec_);
  if (codec_ctx_ == nullptr) {
    return false;
  }

  if (avcodec_open2(codec_ctx_, codec_, nullptr) < 0) {
    log(LogLevel::Error, "software decoder failed to open");
    close();
    return false;
  }

  parser_ = av_parser_init(codec_->id);
  packet_ = av_packet_alloc();
  sw_frame_ = av_frame_alloc();
  hardware_ = false;
  log(LogLevel::Info, "decoder: software");
  return true;
}

void FfmpegDecoder::close() {
  if (sws_ != nullptr) {
    sws_freeContext(sws_);
    sws_ = nullptr;
  }
  if (parser_ != nullptr) {
    av_parser_close(parser_);
    parser_ = nullptr;
  }
  if (packet_ != nullptr) {
    av_packet_free(&packet_);
  }
  if (hw_frame_ != nullptr) {
    av_frame_free(&hw_frame_);
  }
  if (sw_frame_ != nullptr) {
    av_frame_free(&sw_frame_);
  }
  if (codec_ctx_ != nullptr) {
    avcodec_free_context(&codec_ctx_);
  }
  if (hw_device_ != nullptr) {
    av_buffer_unref(&hw_device_);
  }
  codec_ = nullptr;
  hardware_ = false;
  consecutive_errors_ = 0;
  last_width_ = 0;
  last_height_ = 0;
}

void FfmpegDecoder::reset_parser() {
  if (parser_ != nullptr) {
    av_parser_close(parser_);
    parser_ = av_parser_init(codec_ != nullptr ? codec_->id : AV_CODEC_ID_H264);
  }
}

bool FfmpegDecoder::convert_to_bgr(AVFrame* source, Frame& out) {
  if (source->width != last_width_ || source->height != last_height_) {
    if (sws_ != nullptr) {
      sws_freeContext(sws_);
    }
    sws_ = sws_getContext(source->width, source->height,
                          static_cast<AVPixelFormat>(source->format),
                          source->width, source->height, AV_PIX_FMT_BGR24,
                          SWS_POINT, nullptr, nullptr, nullptr);
    if (sws_ == nullptr) {
      log(LogLevel::Error, "sws_getContext failed");
      return false;
    }
    last_width_ = source->width;
    last_height_ = source->height;
  }

  if (out.width != source->width || out.height != source->height) {
    log(LogLevel::Error, "frame slot size does not match decoded frame");
    return false;
  }

  uint8_t* dst_data[4] = {out.data, nullptr, nullptr, nullptr};
  int dst_linesize[4] = {out.stride, 0, 0, 0};
  sws_scale(sws_, source->data, source->linesize, 0, source->height, dst_data,
            dst_linesize);
  return true;
}

bool FfmpegDecoder::decode(const EncodedPacket& packet, Frame& out) {
  if (codec_ctx_ == nullptr || parser_ == nullptr || packet_ == nullptr) {
    return false;
  }

  const uint8_t* data = packet.data.data();
  size_t remaining = packet.data.size();
  bool produced = false;

  while (remaining > 0) {
    const int consumed = av_parser_parse2(
        parser_, codec_ctx_, &packet_->data, &packet_->size, data,
        static_cast<int>(remaining), AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
    if (consumed < 0) {
      ++consecutive_errors_;
      return false;
    }
    data += consumed;
    remaining -= static_cast<size_t>(consumed);

    if (packet_->size == 0) {
      continue;
    }

    if (avcodec_send_packet(codec_ctx_, packet_) < 0) {
      ++consecutive_errors_;
      if (consecutive_errors_ >= kMaxConsecutiveErrors) {
        log(LogLevel::Warn, "too many decode errors, recreating decoder");
        const bool was_hw = hardware_;
        const bool was_h265 = h265_;
        close();
        open(was_h265, was_hw);
      }
      return false;
    }

    while (true) {
      const int result = avcodec_receive_frame(codec_ctx_, hw_frame_);
      if (result == AVERROR(EAGAIN) || result == AVERROR_EOF) {
        break;
      }
      if (result < 0) {
        ++consecutive_errors_;
        return false;
      }

      consecutive_errors_ = 0;
      AVFrame* display = hw_frame_;
      if (hw_frame_->format == AV_PIX_FMT_VAAPI) {
        if (av_hwframe_transfer_data(sw_frame_, hw_frame_, 0) < 0) {
          log(LogLevel::Error, "hardware frame transfer failed");
          return false;
        }
        display = sw_frame_;
      }

      if (convert_to_bgr(display, out)) {
        out.capture_ts_ns = packet.ts_ns;
        produced = true;
      }
      av_frame_unref(hw_frame_);
      if (display == sw_frame_) {
        av_frame_unref(sw_frame_);
      }
    }
  }

  return produced;
}

}  // namespace omni
```

- [ ] **Step 6: Wire into the build**

In `CMakeLists.txt`:

```cmake
add_library(omni_decode STATIC
  src/decode/ffmpeg_decoder.cpp
)
target_include_directories(omni_decode PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_decode PUBLIC omni_core
  ${AVCODEC_LIBRARIES} ${AVUTIL_LIBRARIES} ${SWSCALE_LIBRARIES} ${LIBVA_LIBRARIES})
target_include_directories(omni_decode PUBLIC ${AVCODEC_INCLUDE_DIRS} ${AVUTIL_INCLUDE_DIRS} ${SWSCALE_INCLUDE_DIRS} ${LIBVA_INCLUDE_DIRS})
```

In `tests/CMakeLists.txt`:

```cmake
add_executable(test_ffmpeg_decoder test_ffmpeg_decoder.cpp)
target_link_libraries(test_ffmpeg_decoder PRIVATE omni_decode omni_source GTest::gtest GTest::gtest_main)
add_test(NAME test_ffmpeg_decoder COMMAND test_ffmpeg_decoder)
```

- [ ] **Step 7: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_ffmpeg_decoder`
Expected: 3 tests pass. The first test logs either `decoder: VAAPI` or `decoder: software`; both are acceptable.

- [ ] **Step 8: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/decode tests/test_ffmpeg_decoder.cpp
git commit -m "feat: FFmpeg decoder with VAAPI and software fallback"
```

---

### Task 7: Map builder (fisheye to ERP)

**Files:**
- Create: `src/project/projection_params.hpp`
- Create: `src/project/map_builder.hpp`
- Create: `src/project/map_builder.cpp`
- Create: `tests/test_map_builder.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `insta360_geometry::LensParams`, `insta360_geometry::EquidistantModel` (Task 2).
- Produces:
  - `enum class omni::ProjectionType { Erp, DynamicErp }`
  - `struct omni::ProjectionParams { ProjectionType type; double yaw_deg, pitch_deg, roll_deg, fov_deg; int out_width, out_height; double seam_feather_deg; }`
  - `struct omni::LensRig { insta360_geometry::LensParams front; insta360_geometry::LensParams rear; int half_width; int half_height; }`
  - `struct omni::ProjectionMaps { cv::Mat front_x, front_y, rear_x, rear_y, weight; int out_width, out_height; }`
  - `class omni::MapBuilder` — `static ProjectionMaps build(const ProjectionParams&, const LensRig&)`, `static bool same_params(const ProjectionParams&, const ProjectionParams&)`

- [ ] **Step 1: Write the failing test**

`tests/test_map_builder.cpp`:

```cpp
#include <gtest/gtest.h>

#include <cmath>

#include "project/map_builder.hpp"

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
  params.yaw_deg = 0.0;
  params.pitch_deg = 0.0;
  params.roll_deg = 0.0;
  params.fov_deg = 180.0;
  params.out_width = 1920;
  params.out_height = 960;
  params.seam_feather_deg = 3.0;
  return params;
}

}  // namespace

TEST(MapBuilder, ProducesMapsOfOutputSize) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  EXPECT_EQ(maps.front_x.rows, 960);
  EXPECT_EQ(maps.front_x.cols, 1920);
  EXPECT_EQ(maps.front_x.type(), CV_32F);
  EXPECT_EQ(maps.rear_x.size(), maps.front_x.size());
  EXPECT_EQ(maps.weight.size(), maps.front_x.size());
}

TEST(MapBuilder, CenterPixelHitsFrontLensCenter) {
  const omni::LensRig rig = make_rig();
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), rig);
  const int cx = maps.out_width / 2;
  const int cy = maps.out_height / 2;
  EXPECT_NEAR(maps.front_x.at<float>(cy, cx), rig.front.cx, 1.0f);
  EXPECT_NEAR(maps.front_y.at<float>(cy, cx), rig.front.cy, 1.0f);
}

TEST(MapBuilder, IdentityRotationMatchesPlainErp) {
  omni::ProjectionParams erp = make_params();
  omni::ProjectionParams dynamic = make_params();
  dynamic.type = omni::ProjectionType::DynamicErp;
  const omni::LensRig rig = make_rig();
  const omni::ProjectionMaps a = omni::MapBuilder::build(erp, rig);
  const omni::ProjectionMaps b = omni::MapBuilder::build(dynamic, rig);
  EXPECT_EQ(cv::norm(a.front_x, b.front_x, cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(a.front_y, b.front_y, cv::NORM_INF), 0.0);
}

TEST(MapBuilder, YawMovesCenterToExpectedLensPosition) {
  omni::ProjectionParams params = make_params();
  params.type = omni::ProjectionType::DynamicErp;
  params.yaw_deg = 90.0;
  const omni::LensRig rig = make_rig();
  const omni::ProjectionMaps maps = omni::MapBuilder::build(params, rig);
  const int cx = maps.out_width / 2;
  const int cy = maps.out_height / 2;
  // A 90 degree yaw puts the rear lens axis at the ERP center, so the rear map
  // must point at the rear lens principal point.
  EXPECT_NEAR(maps.rear_x.at<float>(cy, cx), rig.rear.cx, 1.0f);
  EXPECT_NEAR(maps.rear_y.at<float>(cy, cx), rig.rear.cy, 1.0f);
}

TEST(MapBuilder, WeightIsZeroAtRearCenterAndOneAtFrontCenter) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const int cx = maps.out_width / 2;
  const int cy = maps.out_height / 2;
  EXPECT_NEAR(maps.weight.at<float>(cy, cx), 1.0f, 1e-3f);
  EXPECT_NEAR(maps.weight.at<float>(cy, 0), 0.0f, 1e-3f);
}

TEST(MapBuilder, SameParamsDetectsChange) {
  omni::ProjectionParams a = make_params();
  omni::ProjectionParams b = make_params();
  EXPECT_TRUE(omni::MapBuilder::same_params(a, b));
  b.yaw_deg = 1.0;
  EXPECT_FALSE(omni::MapBuilder::same_params(a, b));
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `project/map_builder.hpp` does not exist.

- [ ] **Step 3: Write the parameter types**

`src/project/projection_params.hpp`:

```cpp
#pragma once

#include <opencv2/core.hpp>

#include "geometry/lens_params.hpp"

namespace omni {

enum class ProjectionType { Erp, DynamicErp };

struct ProjectionParams {
  ProjectionType type = ProjectionType::Erp;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  double roll_deg = 0.0;
  double fov_deg = 180.0;
  int out_width = 1920;
  int out_height = 960;
  double seam_feather_deg = 3.0;
};

// Intrinsics of the two fisheye halves as they appear in the decoded frame.
struct LensRig {
  insta360_geometry::LensParams front;
  insta360_geometry::LensParams rear;
  int half_width = 960;
  int half_height = 960;
};

}  // namespace omni
```

- [ ] **Step 4: Write the map builder**

`src/project/map_builder.hpp`:

```cpp
#pragma once

#include <opencv2/core.hpp>

#include "project/projection_params.hpp"

namespace omni {

// Precomputed remap tables for one projection configuration. Rebuilding is
// only needed when the parameters change; per-frame work is a plain remap.
struct ProjectionMaps {
  cv::Mat front_x;
  cv::Mat front_y;
  cv::Mat rear_x;
  cv::Mat rear_y;
  cv::Mat weight;  // 1.0 = front lens, 0.0 = rear lens
  int out_width = 0;
  int out_height = 0;
};

class MapBuilder {
 public:
  static ProjectionMaps build(const ProjectionParams& params,
                              const LensRig& rig);

  static bool same_params(const ProjectionParams& a,
                          const ProjectionParams& b);
};

}  // namespace omni
```

`src/project/map_builder.cpp`:

```cpp
#include "project/map_builder.hpp"

#include <algorithm>
#include <cmath>

#include "geometry/equidistant_model.hpp"

namespace omni {
namespace {

constexpr double kPi = 3.14159265358979323846;

double deg_to_rad(double deg) { return deg * kPi / 180.0; }

// Rotation applied to the ERP ray before it is mapped onto the lenses.
// Order: roll about the optical axis, then pitch, then yaw.
cv::Matx33d rotation_matrix(double yaw_deg, double pitch_deg, double roll_deg) {
  const double y = deg_to_rad(yaw_deg);
  const double p = deg_to_rad(pitch_deg);
  const double r = deg_to_rad(roll_deg);

  const cv::Matx33d ry(std::cos(y), 0.0, std::sin(y),
                       0.0, 1.0, 0.0,
                       -std::sin(y), 0.0, std::cos(y));
  const cv::Matx33d rx(1.0, 0.0, 0.0,
                       0.0, std::cos(p), -std::sin(p),
                       0.0, std::sin(p), std::cos(p));
  const cv::Matx33d rz(std::cos(r), -std::sin(r), 0.0,
                       std::sin(r), std::cos(r), 0.0,
                       0.0, 0.0, 1.0);
  return rz * rx * ry;
}

// ERP ray in the body frame: +Z is the image center, +X right, +Y up.
cv::Vec3d erp_ray(int x, int y, int width, int height) {
  const double lon = (static_cast<double>(x) / width) * 2.0 * kPi - kPi;
  const double lat =
      (static_cast<double>(y) / height) * kPi - kPi / 2.0;
  return cv::Vec3d(std::cos(lat) * std::sin(lon), std::sin(lat),
                   std::cos(lat) * std::cos(lon));
}

// Body ray to lens optical frame: Z along the optical axis, X right, Y down.
cv::Vec3d body_to_optical(const cv::Vec3d& ray, bool front) {
  if (front) {
    return cv::Vec3d(-ray[1], -ray[2], ray[0]);
  }
  return cv::Vec3d(ray[1], -ray[2], -ray[0]);
}

double smoothstep(double edge0, double edge1, double x) {
  if (edge1 <= edge0) {
    return x >= edge1 ? 1.0 : 0.0;
  }
  const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
  return t * t * (3.0 - 2.0 * t);
}

}  // namespace

ProjectionMaps MapBuilder::build(const ProjectionParams& params,
                                 const LensRig& rig) {
  ProjectionMaps maps;
  maps.out_width = params.out_width;
  maps.out_height = params.out_height;
  maps.front_x.create(params.out_height, params.out_width, CV_32F);
  maps.front_y.create(params.out_height, params.out_width, CV_32F);
  maps.rear_x.create(params.out_height, params.out_width, CV_32F);
  maps.rear_y.create(params.out_height, params.out_width, CV_32F);
  maps.weight.create(params.out_height, params.out_width, CV_32F);

  const cv::Matx33d rotation =
      params.type == ProjectionType::DynamicErp
          ? rotation_matrix(params.yaw_deg, params.pitch_deg, params.roll_deg)
          : cv::Matx33d::eye();

  const insta360_geometry::EquidistantModel model;
  const double feather = std::max(1e-4, std::sin(deg_to_rad(
                                            params.seam_feather_deg)));

  for (int y = 0; y < params.out_height; ++y) {
    float* fx = maps.front_x.ptr<float>(y);
    float* fy = maps.front_y.ptr<float>(y);
    float* rx = maps.rear_x.ptr<float>(y);
    float* ry = maps.rear_y.ptr<float>(y);
    float* w = maps.weight.ptr<float>(y);

    for (int x = 0; x < params.out_width; ++x) {
      const cv::Vec3d ray_erp = erp_ray(x, y, params.out_width,
                                        params.out_height);
      const cv::Vec3d ray_body = rotation * ray_erp;

      const cv::Vec3d front_optical = body_to_optical(ray_body, true);
      const cv::Vec3d rear_optical = body_to_optical(ray_body, false);

      const auto front_px = model.rayToPixel(front_optical, rig.front);
      const auto rear_px = model.rayToPixel(rear_optical, rig.rear);

      fx[x] = front_px ? static_cast<float>(front_px->x) : -1.0f;
      fy[x] = front_px ? static_cast<float>(front_px->y) : -1.0f;
      rx[x] = rear_px ? static_cast<float>(rear_px->x) : -1.0f;
      ry[x] = rear_px ? static_cast<float>(rear_px->y) : -1.0f;

      // ray_body[0] is the component along the front lens axis.
      w[x] = static_cast<float>(smoothstep(-feather, feather, ray_body[0]));
    }
  }

  return maps;
}

bool MapBuilder::same_params(const ProjectionParams& a,
                             const ProjectionParams& b) {
  return a.type == b.type && a.yaw_deg == b.yaw_deg &&
         a.pitch_deg == b.pitch_deg && a.roll_deg == b.roll_deg &&
         a.fov_deg == b.fov_deg && a.out_width == b.out_width &&
         a.out_height == b.out_height &&
         a.seam_feather_deg == b.seam_feather_deg;
}

}  // namespace omni
```

- [ ] **Step 5: Wire into the build**

In `CMakeLists.txt`:

```cmake
add_library(omni_project STATIC
  src/project/map_builder.cpp
)
target_include_directories(omni_project PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_project PUBLIC omni_geometry ${OpenCV_LIBS})
```

In `tests/CMakeLists.txt`:

```cmake
add_executable(test_map_builder test_map_builder.cpp)
target_link_libraries(test_map_builder PRIVATE omni_project GTest::gtest GTest::gtest_main)
add_test(NAME test_map_builder COMMAND test_map_builder)
```

- [ ] **Step 6: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_map_builder`
Expected: 6 tests pass.

- [ ] **Step 7: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/project/projection_params.hpp src/project/map_builder.hpp src/project/map_builder.cpp tests/test_map_builder.cpp
git commit -m "feat: fisheye to ERP map builder with dynamic rotation"
```

---

### Task 8: Distortion map

**Files:**
- Create: `src/project/distortion_map.hpp`
- Create: `src/project/distortion_map.cpp`
- Create: `tests/test_distortion_map.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `omni::ProjectionMaps` (Task 7).
- Produces: `class omni::DistortionMap` — `static cv::Mat compute(const ProjectionMaps&)`, returning a `CV_32F` heatmap of `sqrt(|det J|)` normalised to `[0, 1]`.

- [ ] **Step 1: Write the failing test**

`tests/test_distortion_map.cpp`:

```cpp
#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "project/distortion_map.hpp"
#include "project/map_builder.hpp"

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

}  // namespace

TEST(DistortionMap, HasOutputSizeAndFloatType) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const cv::Mat heat = omni::DistortionMap::compute(maps);
  EXPECT_EQ(heat.rows, 960);
  EXPECT_EQ(heat.cols, 1920);
  EXPECT_EQ(heat.type(), CV_32F);
}

TEST(DistortionMap, ValuesAreNormalised) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const cv::Mat heat = omni::DistortionMap::compute(maps);
  double min_value = 0.0;
  double max_value = 0.0;
  cv::minMaxLoc(heat, &min_value, &max_value);
  EXPECT_GE(min_value, 0.0);
  EXPECT_LE(max_value, 1.0);
  EXPECT_GT(max_value, 0.0);
}

TEST(DistortionMap, GrowsTowardPoles) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const cv::Mat heat = omni::DistortionMap::compute(maps);
  const int cx = maps.out_width / 2;
  const double equator = heat.at<float>(maps.out_height / 2, cx);
  const double pole = heat.at<float>(2, cx);
  EXPECT_GT(pole, equator);
}

TEST(DistortionMap, EmptyMapsReturnEmptyHeatmap) {
  omni::ProjectionMaps empty;
  const cv::Mat heat = omni::DistortionMap::compute(empty);
  EXPECT_TRUE(heat.empty());
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `project/distortion_map.hpp` does not exist.

- [ ] **Step 3: Write the implementation**

`src/project/distortion_map.hpp`:

```cpp
#pragma once

#include <opencv2/core.hpp>

#include "project/map_builder.hpp"

namespace omni {

// Local area scale of the projection, computed from the remap tables. A value
// of 1 means the output pixel covers the same solid angle as its neighbours;
// values far from 1 mark regions where the projection stretches or compresses.
class DistortionMap {
 public:
  // Returns a CV_32F heatmap normalised to [0, 1], or an empty Mat when the
  // maps are empty.
  static cv::Mat compute(const ProjectionMaps& maps);
};

}  // namespace omni
```

`src/project/distortion_map.cpp`:

```cpp
#include "project/distortion_map.hpp"

#include <algorithm>
#include <cmath>

namespace omni {
namespace {

// Picks the map that actually samples this pixel: the front lens where the
// weight is high, the rear lens otherwise.
float sample_x(const ProjectionMaps& maps, int y, int x) {
  const float w = maps.weight.at<float>(y, x);
  const float front = maps.front_x.at<float>(y, x);
  const float rear = maps.rear_x.at<float>(y, x);
  if (w >= 0.5f) {
    return front >= 0.0f ? front : rear;
  }
  return rear >= 0.0f ? rear : front;
}

float sample_y(const ProjectionMaps& maps, int y, int x) {
  const float w = maps.weight.at<float>(y, x);
  const float front = maps.front_y.at<float>(y, x);
  const float rear = maps.rear_y.at<float>(y, x);
  if (w >= 0.5f) {
    return front >= 0.0f ? front : rear;
  }
  return rear >= 0.0f ? rear : front;
}

}  // namespace

cv::Mat DistortionMap::compute(const ProjectionMaps& maps) {
  if (maps.front_x.empty() || maps.weight.empty()) {
    return cv::Mat();
  }

  const int rows = maps.front_x.rows;
  const int cols = maps.front_x.cols;
  cv::Mat area(rows, cols, CV_32F, cv::Scalar(0.0f));

  for (int y = 1; y < rows - 1; ++y) {
    float* out = area.ptr<float>(y);
    for (int x = 1; x < cols - 1; ++x) {
      const float px_du = sample_x(maps, y, x + 1) - sample_x(maps, y, x - 1);
      const float py_du = sample_y(maps, y, x + 1) - sample_y(maps, y, x - 1);
      const float px_dv = sample_x(maps, y + 1, x) - sample_x(maps, y - 1, x);
      const float py_dv = sample_y(maps, y + 1, x) - sample_y(maps, y - 1, x);

      // Jacobian of the output-to-input mapping, scaled by the 2-pixel stencil.
      const float det = px_du * py_dv - py_du * px_dv;
      out[x] = std::sqrt(std::fabs(det)) * 0.5f;
    }
  }

  double min_value = 0.0;
  double max_value = 0.0;
  cv::minMaxLoc(area, &min_value, &max_value);
  if (max_value <= 0.0) {
    return area;
  }

  cv::Mat heat;
  area.convertTo(heat, CV_32F, 1.0 / max_value);
  return heat;
}

}  // namespace omni
```

- [ ] **Step 4: Wire into the build**

Add `src/project/distortion_map.cpp` to `omni_project` in `CMakeLists.txt`; append to `tests/CMakeLists.txt`:

```cmake
add_executable(test_distortion_map test_distortion_map.cpp)
target_link_libraries(test_distortion_map PRIVATE omni_project GTest::gtest GTest::gtest_main)
add_test(NAME test_distortion_map COMMAND test_distortion_map)
```

- [ ] **Step 5: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_distortion_map`
Expected: 4 tests pass.

- [ ] **Step 6: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/project/distortion_map.hpp src/project/distortion_map.cpp tests/test_distortion_map.cpp
git commit -m "feat: Jacobian-based distortion heatmap"
```

---

### Task 9: CPU ERP projector with map cache

**Files:**
- Create: `src/project/projector.hpp`
- Create: `src/project/erp_projector.hpp`
- Create: `src/project/erp_projector.cpp`
- Create: `tests/test_erp_projector.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `omni::Frame`, `omni::ProjectionParams`, `omni::LensRig`, `omni::ProjectionMaps`, `omni::MapBuilder`, `omni::DistortionMap`.
- Produces:
  - `class omni::IProjector` — `virtual void project(const Frame& in, Frame& out, const ProjectionParams&)`, `virtual void set_rig(const LensRig&)`, `virtual const cv::Mat& distortion() const`, virtual destructor
  - `class omni::ErpProjector : public IProjector` — same three methods plus `size_t map_rebuilds() const`

- [ ] **Step 1: Write the failing test**

`tests/test_erp_projector.cpp`:

```cpp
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
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `project/erp_projector.hpp` does not exist.

- [ ] **Step 3: Write the interface**

`src/project/projector.hpp`:

```cpp
#pragma once

#include <opencv2/core.hpp>

#include "core/frame.hpp"
#include "project/projection_params.hpp"

namespace omni {

// Maps a decoded dual-fisheye frame into the requested projection.
class IProjector {
 public:
  virtual ~IProjector() = default;

  virtual void set_rig(const LensRig& rig) = 0;

  // Writes the projection into out. Both frames must already be sized.
  virtual void project(const Frame& in, Frame& out,
                       const ProjectionParams& params) = 0;

  // Heatmap of the current projection, empty until the first projection.
  virtual const cv::Mat& distortion() const = 0;
};

}  // namespace omni
```

- [ ] **Step 4: Write the projector**

`src/project/erp_projector.hpp`:

```cpp
#pragma once

#include <cstddef>

#include "project/map_builder.hpp"
#include "project/projector.hpp"

namespace omni {

// CPU implementation. Remap tables are cached and rebuilt only when the
// projection parameters or the lens rig change.
class ErpProjector : public IProjector {
 public:
  void set_rig(const LensRig& rig) override;
  void project(const Frame& in, Frame& out,
               const ProjectionParams& params) override;
  const cv::Mat& distortion() const override { return distortion_; }

  size_t map_rebuilds() const { return map_rebuilds_; }

 private:
  void rebuild(const ProjectionParams& params);

  LensRig rig_;
  ProjectionParams cached_params_;
  ProjectionMaps maps_;
  cv::Mat distortion_;
  cv::Mat front_view_;
  cv::Mat rear_view_;
  cv::Mat front_result_;
  cv::Mat rear_result_;
  cv::Mat blended_;
  bool has_maps_ = false;
  size_t map_rebuilds_ = 0;
};

}  // namespace omni
```

- [ ] **Step 5: Write the projector implementation**

`src/project/erp_projector.cpp`:

```cpp
#include "project/erp_projector.hpp"

#include <opencv2/imgproc.hpp>

#include "core/log.hpp"
#include "project/distortion_map.hpp"

namespace omni {

void ErpProjector::set_rig(const LensRig& rig) {
  rig_ = rig;
  has_maps_ = false;
}

void ErpProjector::rebuild(const ProjectionParams& params) {
  maps_ = MapBuilder::build(params, rig_);
  distortion_ = DistortionMap::compute(maps_);
  cached_params_ = params;
  has_maps_ = true;
  ++map_rebuilds_;
}

void ErpProjector::project(const Frame& in, Frame& out,
                           const ProjectionParams& params) {
  if (in.data == nullptr || out.data == nullptr) {
    return;
  }
  if (in.width != rig_.half_width * 2 || in.height != rig_.half_height) {
    log(LogLevel::Warn, "projector: input size does not match lens rig");
    return;
  }
  if (out.width != params.out_width || out.height != params.out_height) {
    log(LogLevel::Warn, "projector: output size does not match parameters");
    return;
  }

  if (!has_maps_ || !MapBuilder::same_params(cached_params_, params)) {
    rebuild(params);
  }

  // The decoded frame holds both lenses side by side.
  front_view_ = cv::Mat(rig_.half_height, rig_.half_width, CV_8UC3,
                        in.data, in.stride);
  rear_view_ = cv::Mat(rig_.half_height, rig_.half_width, CV_8UC3,
                       in.data + rig_.half_width * 3, in.stride);

  cv::remap(front_view_, front_result_, maps_.front_x, maps_.front_y,
            cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
  cv::remap(rear_view_, rear_result_, maps_.rear_x, maps_.rear_y,
            cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

  // Feather the seam: weight is 1 near the front lens axis, 0 near the rear.
  cv::Mat weight3;
  cv::cvtColor(maps_.weight, weight3, cv::COLOR_GRAY2BGR);
  cv::Mat front_scaled;
  cv::Mat rear_scaled;
  cv::multiply(front_result_, weight3, front_scaled, 1.0, CV_8UC3);
  cv::multiply(rear_result_, cv::Scalar::all(1.0) - weight3, rear_scaled, 1.0,
               CV_8UC3);
  cv::add(front_scaled, rear_scaled, blended_);

  cv::Mat out_view(out.height, out.width, CV_8UC3, out.data, out.stride);
  blended_.copyTo(out_view);
}

}  // namespace omni
```

- [ ] **Step 6: Wire into the build**

Add `src/project/erp_projector.cpp` to `omni_project`; append to `tests/CMakeLists.txt`:

```cmake
add_executable(test_erp_projector test_erp_projector.cpp)
target_link_libraries(test_erp_projector PRIVATE omni_project omni_core GTest::gtest GTest::gtest_main)
add_test(NAME test_erp_projector COMMAND test_erp_projector)
```

- [ ] **Step 7: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_erp_projector`
Expected: 5 tests pass.

- [ ] **Step 8: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/project/projector.hpp src/project/erp_projector.hpp src/project/erp_projector.cpp tests/test_erp_projector.cpp
git commit -m "feat: CPU ERP projector with cached remap tables"
```

---

### Task 10: Configuration load, save, and validation

**Files:**
- Create: `src/app/config.hpp`
- Create: `src/app/config.cpp`
- Create: `config/default.yaml`
- Create: `tests/test_config.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: `omni::ProjectionParams`, `omni::LensRig`, `omni::SourceConfig`.
- Produces:
  - `struct omni::AppConfig { SourceConfig source; bool prefer_hw; std::string vaapi_device; LensRig rig; bool rotate_halves; int crop_size; double extrinsics_translation[3]; double extrinsics_rotation_deg[3]; ProjectionParams projection; std::string view; double zoom; }`
  - `bool omni::load_config(const std::string& path, AppConfig& out, std::string& error)`
  - `bool omni::save_config(const std::string& path, const AppConfig& config, std::string& error)`
  - `bool omni::validate_config(const AppConfig& config, std::string& error)`

- [ ] **Step 1: Write the failing test**

`tests/test_config.cpp`:

```cpp
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "app/config.hpp"

namespace {

std::string write_temp(const std::string& name, const std::string& body) {
  const std::string path = "/tmp/" + name;
  std::ofstream out(path);
  out << body;
  out.close();
  return path;
}

}  // namespace

TEST(Config, LoadsFullDocument) {
  const std::string path = write_temp("omni_full.yaml", R"(
source:
  type: file
  file: /tmp/clip.mp4
  resolution: 2560x1280
  bitrate: 1048576
decode:
  prefer_hw: false
  vaapi_device: /dev/dri/renderD128
lens:
  front: { fx: 500.0, fy: 501.0, cx: 480.0, cy: 481.0 }
  rear:  { fx: 502.0, fy: 503.0, cx: 482.0, cy: 483.0 }
  model: equidistant
  rotate_halves: false
  crop_size: 960
extrinsics:
  translation: [0.0, 0.0, -0.105]
  rotation_deg: [-0.5, 0.0, 1.1]
projection:
  type: dynamic_erp
  yaw: 12.0
  pitch: -3.0
  roll: 1.5
  fov: 170.0
  out_width: 2560
  out_height: 1280
  seam_feather_deg: 4.0
ui:
  view: dynamic_erp
  zoom: 2.0
)");

  omni::AppConfig config;
  std::string error;
  ASSERT_TRUE(omni::load_config(path, config, error)) << error;

  EXPECT_EQ(config.source.file, "/tmp/clip.mp4");
  EXPECT_EQ(config.source.resolution, "2560x1280");
  EXPECT_EQ(config.source.bitrate, 1048576);
  EXPECT_FALSE(config.prefer_hw);
  EXPECT_DOUBLE_EQ(config.rig.front.fx, 500.0);
  EXPECT_DOUBLE_EQ(config.rig.rear.cy, 483.0);
  EXPECT_FALSE(config.rotate_halves);
  EXPECT_EQ(config.projection.type, omni::ProjectionType::DynamicErp);
  EXPECT_DOUBLE_EQ(config.projection.yaw_deg, 12.0);
  EXPECT_EQ(config.projection.out_width, 2560);
  EXPECT_EQ(config.view, "dynamic_erp");
  EXPECT_DOUBLE_EQ(config.zoom, 2.0);
}

TEST(Config, MissingFileReportsError) {
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config("/tmp/omni_missing.yaml", config, error));
  EXPECT_FALSE(error.empty());
}

TEST(Config, RejectsNonPositiveFocalLength) {
  const std::string path = write_temp("omni_bad_fx.yaml", R"(
lens:
  front: { fx: 0.0, fy: 480.0, cx: 480.0, cy: 480.0 }
  rear:  { fx: 480.0, fy: 480.0, cx: 480.0, cy: 480.0 }
)");
  omni::AppConfig config;
  std::string error;
  ASSERT_TRUE(omni::load_config(path, config, error)) << error;
  EXPECT_FALSE(omni::validate_config(config, error));
  EXPECT_NE(error.find("fx"), std::string::npos);
}

TEST(Config, RejectsUnknownResolution) {
  const std::string path = write_temp("omni_bad_res.yaml", R"(
source:
  resolution: 1234x567
)");
  omni::AppConfig config;
  std::string error;
  ASSERT_TRUE(omni::load_config(path, config, error)) << error;
  EXPECT_FALSE(omni::validate_config(config, error));
  EXPECT_NE(error.find("resolution"), std::string::npos);
}

TEST(Config, RejectsFovOutOfRange) {
  const std::string path = write_temp("omni_bad_fov.yaml", R"(
projection:
  fov: 200.0
)");
  omni::AppConfig config;
  std::string error;
  ASSERT_TRUE(omni::load_config(path, config, error)) << error;
  EXPECT_FALSE(omni::validate_config(config, error));
  EXPECT_NE(error.find("fov"), std::string::npos);
}

TEST(Config, RoundTripsThroughSave) {
  const std::string source_path = write_temp("omni_roundtrip_in.yaml", R"(
projection:
  type: dynamic_erp
  yaw: 33.0
  out_width: 2304
  out_height: 1152
)");
  omni::AppConfig original;
  std::string error;
  ASSERT_TRUE(omni::load_config(source_path, original, error)) << error;

  const std::string out_path = "/tmp/omni_roundtrip_out.yaml";
  ASSERT_TRUE(omni::save_config(out_path, original, error)) << error;

  omni::AppConfig reloaded;
  ASSERT_TRUE(omni::load_config(out_path, reloaded, error)) << error;
  EXPECT_EQ(reloaded.projection.type, omni::ProjectionType::DynamicErp);
  EXPECT_DOUBLE_EQ(reloaded.projection.yaw_deg, 33.0);
  EXPECT_EQ(reloaded.projection.out_width, 2304);
}

TEST(Config, DefaultsAreValid) {
  omni::AppConfig config;
  std::string error;
  EXPECT_TRUE(omni::validate_config(config, error)) << error;
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `app/config.hpp` does not exist.

- [ ] **Step 3: Write the config header**

`src/app/config.hpp`:

```cpp
#pragma once

#include <string>

#include "project/projection_params.hpp"
#include "source/frame_source.hpp"

namespace omni {

struct AppConfig {
  SourceConfig source;
  bool prefer_hw = true;
  std::string vaapi_device = "/dev/dri/renderD128";

  LensRig rig;
  bool rotate_halves = true;
  int crop_size = 960;

  double extrinsics_translation[3] = {0.0, 0.0, -0.105};
  double extrinsics_rotation_deg[3] = {-0.5, 0.0, 1.1};

  ProjectionParams projection;

  std::string view = "erp";
  double zoom = 1.0;
};

// Reads the YAML document. Missing keys keep their defaults. Returns false only
// when the file cannot be read or parsed.
bool load_config(const std::string& path, AppConfig& out, std::string& error);

bool save_config(const std::string& path, const AppConfig& config,
                 std::string& error);

// Checks ranges and enumerations. Returns false with a message naming the
// offending field.
bool validate_config(const AppConfig& config, std::string& error);

}  // namespace omni
```

- [ ] **Step 4: Write the config implementation**

`src/app/config.cpp`:

```cpp
#include "app/config.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <fstream>

namespace omni {
namespace {

constexpr std::array<const char*, 4> kResolutions = {"3840x1920", "2560x1280",
                                                     "2304x1152", "1920x960"};

insta360_geometry::LensParams read_lens(const YAML::Node& node,
                                        const insta360_geometry::LensParams& fallback) {
  insta360_geometry::LensParams params = fallback;
  if (!node) {
    return params;
  }
  params.fx = node["fx"] ? node["fx"].as<double>() : params.fx;
  params.fy = node["fy"] ? node["fy"].as<double>() : params.fy;
  params.cx = node["cx"] ? node["cx"].as<double>() : params.cx;
  params.cy = node["cy"] ? node["cy"].as<double>() : params.cy;
  return params;
}

void write_lens(YAML::Emitter& out, const char* key,
                const insta360_geometry::LensParams& params) {
  out << YAML::Key << key << YAML::Value << YAML::Flow << YAML::BeginMap;
  out << YAML::Key << "fx" << YAML::Value << params.fx;
  out << YAML::Key << "fy" << YAML::Value << params.fy;
  out << YAML::Key << "cx" << YAML::Value << params.cx;
  out << YAML::Key << "cy" << YAML::Value << params.cy;
  out << YAML::EndMap;
}

}  // namespace

bool load_config(const std::string& path, AppConfig& out, std::string& error) {
  std::ifstream probe(path);
  if (!probe.good()) {
    error = "cannot open config file: " + path;
    return false;
  }
  probe.close();

  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    error = std::string("cannot parse config file: ") + e.what();
    return false;
  }

  if (const YAML::Node source = root["source"]) {
    if (source["type"]) {
      out.source.file = source["type"].as<std::string>() == "file"
                            ? out.source.file
                            : std::string();
    }
    if (source["file"]) {
      out.source.file = source["file"].as<std::string>();
    }
    if (source["resolution"]) {
      out.source.resolution = source["resolution"].as<std::string>();
    }
    if (source["bitrate"]) {
      out.source.bitrate = source["bitrate"].as<int>();
    }
  }

  if (const YAML::Node decode = root["decode"]) {
    if (decode["prefer_hw"]) {
      out.prefer_hw = decode["prefer_hw"].as<bool>();
    }
    if (decode["vaapi_device"]) {
      out.vaapi_device = decode["vaapi_device"].as<std::string>();
    }
  }

  if (const YAML::Node lens = root["lens"]) {
    out.rig.front = read_lens(lens["front"], out.rig.front);
    out.rig.rear = read_lens(lens["rear"], out.rig.rear);
    if (lens["rotate_halves"]) {
      out.rotate_halves = lens["rotate_halves"].as<bool>();
    }
    if (lens["crop_size"]) {
      out.crop_size = lens["crop_size"].as<int>();
    }
  }

  if (const YAML::Node extrinsics = root["extrinsics"]) {
    if (extrinsics["translation"]) {
      const auto values = extrinsics["translation"].as<std::vector<double>>();
      if (values.size() == 3) {
        for (size_t i = 0; i < 3; ++i) {
          out.extrinsics_translation[i] = values[i];
        }
      }
    }
    if (extrinsics["rotation_deg"]) {
      const auto values = extrinsics["rotation_deg"].as<std::vector<double>>();
      if (values.size() == 3) {
        for (size_t i = 0; i < 3; ++i) {
          out.extrinsics_rotation_deg[i] = values[i];
        }
      }
    }
  }

  if (const YAML::Node projection = root["projection"]) {
    if (projection["type"]) {
      out.projection.type = projection["type"].as<std::string>() == "dynamic_erp"
                                ? ProjectionType::DynamicErp
                                : ProjectionType::Erp;
    }
    if (projection["yaw"]) {
      out.projection.yaw_deg = projection["yaw"].as<double>();
    }
    if (projection["pitch"]) {
      out.projection.pitch_deg = projection["pitch"].as<double>();
    }
    if (projection["roll"]) {
      out.projection.roll_deg = projection["roll"].as<double>();
    }
    if (projection["fov"]) {
      out.projection.fov_deg = projection["fov"].as<double>();
    }
    if (projection["out_width"]) {
      out.projection.out_width = projection["out_width"].as<int>();
    }
    if (projection["out_height"]) {
      out.projection.out_height = projection["out_height"].as<int>();
    }
    if (projection["seam_feather_deg"]) {
      out.projection.seam_feather_deg =
          projection["seam_feather_deg"].as<double>();
    }
  }

  if (const YAML::Node ui = root["ui"]) {
    if (ui["view"]) {
      out.view = ui["view"].as<std::string>();
    }
    if (ui["zoom"]) {
      out.zoom = ui["zoom"].as<double>();
    }
  }

  return true;
}

bool save_config(const std::string& path, const AppConfig& config,
                 std::string& error) {
  YAML::Emitter out;
  out << YAML::BeginMap;

  out << YAML::Key << "source" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value
      << (config.source.file.empty() ? "camera" : "file");
  out << YAML::Key << "file" << YAML::Value << config.source.file;
  out << YAML::Key << "resolution" << YAML::Value << config.source.resolution;
  out << YAML::Key << "bitrate" << YAML::Value << config.source.bitrate;
  out << YAML::EndMap;

  out << YAML::Key << "decode" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "prefer_hw" << YAML::Value << config.prefer_hw;
  out << YAML::Key << "vaapi_device" << YAML::Value << config.vaapi_device;
  out << YAML::EndMap;

  out << YAML::Key << "lens" << YAML::Value << YAML::BeginMap;
  write_lens(out, "front", config.rig.front);
  write_lens(out, "rear", config.rig.rear);
  out << YAML::Key << "model" << YAML::Value << "equidistant";
  out << YAML::Key << "rotate_halves" << YAML::Value << config.rotate_halves;
  out << YAML::Key << "crop_size" << YAML::Value << config.crop_size;
  out << YAML::EndMap;

  out << YAML::Key << "extrinsics" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "translation" << YAML::Value << YAML::Flow
      << YAML::BeginSeq << config.extrinsics_translation[0]
      << config.extrinsics_translation[1] << config.extrinsics_translation[2]
      << YAML::EndSeq;
  out << YAML::Key << "rotation_deg" << YAML::Value << YAML::Flow
      << YAML::BeginSeq << config.extrinsics_rotation_deg[0]
      << config.extrinsics_rotation_deg[1] << config.extrinsics_rotation_deg[2]
      << YAML::EndSeq;
  out << YAML::EndMap;

  out << YAML::Key << "projection" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value
      << (config.projection.type == ProjectionType::DynamicErp ? "dynamic_erp"
                                                               : "erp");
  out << YAML::Key << "yaw" << YAML::Value << config.projection.yaw_deg;
  out << YAML::Key << "pitch" << YAML::Value << config.projection.pitch_deg;
  out << YAML::Key << "roll" << YAML::Value << config.projection.roll_deg;
  out << YAML::Key << "fov" << YAML::Value << config.projection.fov_deg;
  out << YAML::Key << "out_width" << YAML::Value
      << config.projection.out_width;
  out << YAML::Key << "out_height" << YAML::Value
      << config.projection.out_height;
  out << YAML::Key << "seam_feather_deg" << YAML::Value
      << config.projection.seam_feather_deg;
  out << YAML::EndMap;

  out << YAML::Key << "ui" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "view" << YAML::Value << config.view;
  out << YAML::Key << "zoom" << YAML::Value << config.zoom;
  out << YAML::EndMap;

  out << YAML::EndMap;

  std::ofstream file(path);
  if (!file.good()) {
    error = "cannot write config file: " + path;
    return false;
  }
  file << out.c_str() << '\n';
  return true;
}

bool validate_config(const AppConfig& config, std::string& error) {
  if (config.rig.front.fx <= 0.0 || config.rig.front.fy <= 0.0) {
    error = "lens.front.fx and lens.front.fy must be positive";
    return false;
  }
  if (config.rig.rear.fx <= 0.0 || config.rig.rear.fy <= 0.0) {
    error = "lens.rear.fx and lens.rear.fy must be positive";
    return false;
  }
  if (config.projection.out_width <= 0 || config.projection.out_height <= 0) {
    error = "projection.out_width and projection.out_height must be positive";
    return false;
  }
  if (config.projection.fov_deg <= 0.0 || config.projection.fov_deg > 180.0) {
    error = "projection.fov must be in (0, 180]";
    return false;
  }
  bool known_resolution = false;
  for (const char* candidate : kResolutions) {
    if (config.source.resolution == candidate) {
      known_resolution = true;
      break;
    }
  }
  if (!known_resolution) {
    error = "source.resolution must be one of 3840x1920, 2560x1280, "
            "2304x1152, 1920x960";
    return false;
  }
  if (config.crop_size <= 0) {
    error = "lens.crop_size must be positive";
    return false;
  }
  return true;
}

}  // namespace omni
```

- [ ] **Step 5: Write the default configuration**

`config/default.yaml`:

```yaml
source:
  type: camera            # camera | file
  file: ""                # path, if type: file
  resolution: 1920x960    # 3840x1920 | 2560x1280 | 2304x1152 | 1920x960
  bitrate: 524288

decode:
  prefer_hw: true         # VAAPI, else software
  vaapi_device: /dev/dri/renderD128

lens:
  front: { fx: 480.0, fy: 480.0, cx: 480.0, cy: 480.0 }
  rear:  { fx: 480.0, fy: 480.0, cx: 480.0, cy: 480.0 }
  model: equidistant      # equidistant | kannala_brandt (later)
  rotate_halves: true     # 90-deg rotation of halves (as in old driver)
  crop_size: 960

extrinsics:               # rear lens pose relative to front lens
  translation: [0.0, 0.0, -0.105]
  rotation_deg: [-0.5, 0.0, 1.1]

projection:
  type: erp               # erp | dynamic_erp
  yaw: 0.0
  pitch: 0.0
  roll: 0.0
  fov: 180.0
  out_width: 1920
  out_height: 960
  seam_feather_deg: 3.0

ui:
  view: erp               # raw | erp | dynamic_erp | distortion
  zoom: 1.0
```

- [ ] **Step 6: Wire into the build**

In `CMakeLists.txt`:

```cmake
add_library(omni_app STATIC
  src/app/config.cpp
)
target_include_directories(omni_app PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(omni_app PUBLIC omni_project omni_source yaml-cpp)
```

In `tests/CMakeLists.txt`:

```cmake
add_executable(test_config test_config.cpp)
target_link_libraries(test_config PRIVATE omni_app GTest::gtest GTest::gtest_main)
add_test(NAME test_config COMMAND test_config)
```

- [ ] **Step 7: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_config`
Expected: 7 tests pass.

- [ ] **Step 8: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/app/config.hpp src/app/config.cpp config/default.yaml tests/test_config.cpp
git commit -m "feat: YAML configuration with validation"
```

---

### Task 11: Camera source over the Insta360 SDK

**Files:**
- Create: `src/source/camera_source.hpp`
- Create: `src/source/camera_source.cpp`
- Modify: `CMakeLists.txt`

**Interfaces:**
- Consumes: `omni::IFrameSource`, `omni::SourceConfig`, `omni::SourceInfo`, `omni::EncodedPacket`, `omni::RingBuffer`.
- Produces: `class omni::CameraSource : public IFrameSource` — `CameraSource()`, `~CameraSource()`, the four overrides, plus `bool read_calibration(std::string& raw)`.

This task has no unit test: it needs physical hardware. Verification is the manual checklist in Task 16.

- [ ] **Step 1: Write the header**

`src/source/camera_source.hpp`:

```cpp
#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "core/ring_buffer.hpp"
#include "source/frame_source.hpp"

namespace ins_camera {
class Camera;
class StreamDelegate;
}  // namespace ins_camera

namespace omni {

// Live stream from an Insta360 camera over USB. The SDK delivers H.264/H.265
// packets on its own thread; they are copied into a ring buffer and drained by
// pollEncoded so the SDK callback never blocks.
class CameraSource : public IFrameSource {
 public:
  CameraSource();
  ~CameraSource() override;

  bool start(const SourceConfig& config) override;
  void stop() override;
  bool pollEncoded(EncodedPacket& out) override;
  SourceInfo info() const override;

  // Returns the raw calibration blob reported by the camera, if any.
  bool read_calibration(std::string& raw);

  // Called by the SDK delegate.
  void on_video_data(const uint8_t* data, size_t size, int64_t timestamp,
                     int stream_index);

 private:
  std::shared_ptr<ins_camera::Camera> camera_;
  std::shared_ptr<ins_camera::StreamDelegate> delegate_;
  RingBuffer<EncodedPacket, 64> packets_;
  SourceInfo info_;
  std::atomic<bool> running_{false};
};

}  // namespace omni
```

- [ ] **Step 2: Write the implementation**

`src/source/camera_source.cpp`:

```cpp
#include "source/camera_source.hpp"

#include <ctime>

#include "camera.h"
#include "core/log.hpp"
#include "device_discovery.h"
#include "ins_types.h"
#include "photography_settings.h"
#include "stream_delegate.h"

namespace omni {
namespace {

ins_camera::VideoResolution to_sdk_resolution(const std::string& name) {
  if (name == "3840x1920") {
    return ins_camera::VideoResolution::RES_3840_1920P30;
  }
  if (name == "2560x1280") {
    return ins_camera::VideoResolution::RES_2560_1280P30;
  }
  if (name == "2304x1152") {
    return ins_camera::VideoResolution::RES_2304_1152P30;
  }
  return ins_camera::VideoResolution::RES_1920_960P30;
}

void resolution_size(const std::string& name, int& width, int& height) {
  if (name == "3840x1920") {
    width = 3840;
    height = 1920;
  } else if (name == "2560x1280") {
    width = 2560;
    height = 1280;
  } else if (name == "2304x1152") {
    width = 2304;
    height = 1152;
  } else {
    width = 1920;
    height = 960;
  }
}

// Bridges the SDK callback into the owning CameraSource.
class CameraStreamDelegate : public ins_camera::StreamDelegate {
 public:
  explicit CameraStreamDelegate(CameraSource* owner) : owner_(owner) {}

  void OnAudioData(const uint8_t*, size_t, int64_t) override {}

  void OnVideoData(const uint8_t* data, size_t size, int64_t timestamp,
                   uint8_t, int stream_index) override {
    if (stream_index != 0 || size == 0) {
      return;
    }
    owner_->on_video_data(data, size, timestamp, stream_index);
  }

  void OnGyroData(const std::vector<ins_camera::GyroData>&) override {}

  void OnExposureData(const ins_camera::ExposureData&) override {}

 private:
  CameraSource* owner_;
};

}  // namespace

CameraSource::CameraSource() = default;

CameraSource::~CameraSource() { stop(); }

bool CameraSource::start(const SourceConfig& config) {
  stop();
  info_ = SourceInfo{};

  ins_camera::DeviceDiscovery discovery;
  auto devices = discovery.GetAvailableDevices();
  if (devices.empty()) {
    info_.reason = "camera not found";
    log(LogLevel::Warn, info_.reason);
    return false;
  }

  camera_ = std::make_shared<ins_camera::Camera>(devices[0].info);
  if (!camera_->Open()) {
    discovery.FreeDeviceDescriptors(devices);
    camera_.reset();
    info_.reason = "camera failed to open";
    log(LogLevel::Error, info_.reason);
    return false;
  }
  discovery.FreeDeviceDescriptors(devices);

  delegate_ = std::make_shared<CameraStreamDelegate>(this);
  camera_->SetStreamDelegate(delegate_);
  camera_->SyncLocalTimeToCamera(static_cast<unsigned long>(std::time(nullptr)),
                                 0);

  ins_camera::LiveStreamParam param;
  param.video_resolution = to_sdk_resolution(config.resolution);
  param.lrv_video_resulution = ins_camera::VideoResolution::RES_1440_720P30;
  param.video_bitrate = static_cast<uint32_t>(config.bitrate);
  param.enable_audio = false;
  param.enable_gyro = false;
  param.using_lrv = false;

  if (!camera_->StartLiveStreaming(param)) {
    camera_->Close();
    camera_.reset();
    delegate_.reset();
    info_.reason = "camera refused to start streaming";
    log(LogLevel::Error, info_.reason);
    return false;
  }

  resolution_size(config.resolution, info_.width, info_.height);
  info_.h265 = camera_->GetVideoEncodeType() == ins_camera::VideoEncodeType::H265;
  info_.connected = true;
  running_.store(true);
  log(LogLevel::Info, "camera streaming at " + config.resolution);
  return true;
}

void CameraSource::stop() {
  running_.store(false);
  if (camera_) {
    camera_->StopLiveStreaming();
    camera_->Close();
  }
  camera_.reset();
  delegate_.reset();
  info_.connected = false;
}

bool CameraSource::pollEncoded(EncodedPacket& out) {
  if (!running_.load()) {
    return false;
  }
  return packets_.pop(out);
}

SourceInfo CameraSource::info() const { return info_; }

bool CameraSource::read_calibration(std::string& raw) {
  if (!camera_) {
    return false;
  }
  const ins_camera::PreviewParam preview = camera_->GetPreviewParam();
  if (preview.GetCalibrationCount() == 0) {
    return false;
  }
  raw = preview.GetCalibration(0);
  return !raw.empty();
}

void CameraSource::on_video_data(const uint8_t* data, size_t size,
                                 int64_t timestamp, int) {
  EncodedPacket packet;
  packet.data.assign(data, data + size);
  packet.ts_ns = timestamp;
  packets_.push(packet);
}

}  // namespace omni
```

- [ ] **Step 3: Wire into the build**

In `CMakeLists.txt`, add `src/source/camera_source.cpp` to `omni_source` and link the SDK:

```cmake
target_include_directories(omni_source PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/insta360_sdk/include)
target_link_directories(omni_source PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/insta360_sdk/lib)
target_link_libraries(omni_source PUBLIC CameraSDK)
```

- [ ] **Step 4: Verify it compiles**

Run: `cmake -B build && cmake --build build -j`
Expected: build succeeds. If the linker cannot find `libCameraSDK.so`, confirm the file exists at `3rdparty/insta360_sdk/lib/libCameraSDK.so`.

- [ ] **Step 5: Commit**

```bash
git add CMakeLists.txt src/source/camera_source.hpp src/source/camera_source.cpp
git commit -m "feat: Insta360 camera source over the SDK stream delegate"
```

---

### Task 12: Pipeline assembly and integration test

**Files:**
- Create: `src/app/pipeline.hpp`
- Create: `src/app/pipeline.cpp`
- Create: `tests/test_pipeline.cpp`
- Modify: `CMakeLists.txt`, `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: everything from Tasks 3–11.
- Produces:
  - `struct omni::PipelineStats { int64_t decode_p50_ns, decode_p95_ns, project_p50_ns, project_p95_ns, total_p50_ns, total_p95_ns; size_t dropped_packets, dropped_frames; double fps; bool hardware_decoder; }`
  - `class omni::Pipeline` — `bool start(const AppConfig&, std::string& error)`, `void stop()`, `bool running() const`, `PipelineStats stats() const`, `void set_projection(const ProjectionParams&)`, `ProjectionParams projection() const`, `bool latest(Frame& out, int& slot)`, `void release(int slot)`, `const cv::Mat& distortion() const`

- [ ] **Step 1: Write the failing test**

`tests/test_pipeline.cpp`:

```cpp
#include <gtest/gtest.h>

#include <cstdlib>
#include <string>

#include "app/pipeline.hpp"

namespace {

std::string make_fixture() {
  const std::string path = "/tmp/omni_pipeline_fixture.h264";
  const std::string cmd =
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=1920x960:rate=30"
      " -t 2 -c:v libx264 -preset ultrafast -pix_fmt yuv420p " + path;
  if (std::system(cmd.c_str()) != 0) {
    return std::string();
  }
  return path;
}

omni::AppConfig make_config(const std::string& file) {
  omni::AppConfig config;
  config.source.file = file;
  config.prefer_hw = false;
  config.rig.front = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  config.rig.rear = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  config.rig.half_width = 960;
  config.rig.half_height = 960;
  config.projection.out_width = 1920;
  config.projection.out_height = 960;
  return config;
}

}  // namespace

TEST(Pipeline, ProcessesFileEndToEnd) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty()) << "ffmpeg fixture generation failed";

  omni::Pipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.start(make_config(path), error)) << error;

  int frames = 0;
  for (int attempt = 0; attempt < 400 && frames < 10; ++attempt) {
    omni::Frame frame;
    int slot = -1;
    if (pipeline.latest(frame, slot)) {
      EXPECT_EQ(frame.width, 1920);
      EXPECT_EQ(frame.height, 960);
      EXPECT_NE(frame.data, nullptr);
      pipeline.release(slot);
      ++frames;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  EXPECT_GT(frames, 0);
  const omni::PipelineStats stats = pipeline.stats();
  EXPECT_GT(stats.fps, 0.0);
  pipeline.stop();
}

TEST(Pipeline, StartFailsOnMissingFile) {
  omni::Pipeline pipeline;
  std::string error;
  EXPECT_FALSE(pipeline.start(make_config("/tmp/omni_no_such_file.mp4"), error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(pipeline.running());
}

TEST(Pipeline, ProjectionParamsCanBeChangedWhileRunning) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty());

  omni::Pipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.start(make_config(path), error)) << error;

  omni::ProjectionParams params = pipeline.projection();
  params.type = omni::ProjectionType::DynamicErp;
  params.yaw_deg = 45.0;
  pipeline.set_projection(params);

  EXPECT_EQ(pipeline.projection().type, omni::ProjectionType::DynamicErp);
  EXPECT_DOUBLE_EQ(pipeline.projection().yaw_deg, 45.0);
  pipeline.stop();
}

TEST(Pipeline, StopIsIdempotent) {
  omni::Pipeline pipeline;
  pipeline.stop();
  pipeline.stop();
  EXPECT_FALSE(pipeline.running());
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake -B build && cmake --build build -j`
Expected: compile failure — `app/pipeline.hpp` does not exist.

- [ ] **Step 3: Write the pipeline header**

`src/app/pipeline.hpp`:

```cpp
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "app/config.hpp"
#include "core/frame_pool.hpp"
#include "core/ring_buffer.hpp"
#include "core/stage_timer.hpp"
#include "decode/decoder.hpp"
#include "project/projector.hpp"
#include "source/frame_source.hpp"

namespace omni {

struct PipelineStats {
  int64_t decode_p50_ns = 0;
  int64_t decode_p95_ns = 0;
  int64_t project_p50_ns = 0;
  int64_t project_p95_ns = 0;
  int64_t total_p50_ns = 0;
  int64_t total_p95_ns = 0;
  size_t dropped_packets = 0;
  size_t dropped_frames = 0;
  double fps = 0.0;
  bool hardware_decoder = false;
};

// Owns the source, decoder, projector and the threads that connect them.
// Frames move between stages by pool index through SPSC ring buffers.
class Pipeline {
 public:
  Pipeline();
  ~Pipeline();

  bool start(const AppConfig& config, std::string& error);
  void stop();
  bool running() const { return running_.load(); }

  PipelineStats stats() const;

  void set_projection(const ProjectionParams& params);
  ProjectionParams projection() const;

  // Hands the newest projected frame to the caller. The caller must call
  // release(slot) when done. Returns false when nothing is ready.
  bool latest(Frame& out, int& slot);
  void release(int slot);

  const cv::Mat& distortion() const;

 private:
  void decode_loop();
  void project_loop();

  std::unique_ptr<IFrameSource> source_;
  std::unique_ptr<IDecoder> decoder_;
  std::unique_ptr<IProjector> projector_;

  FramePool decoded_pool_;
  FramePool projected_pool_;
  RingBuffer<int, 8> decoded_ready_;
  RingBuffer<int, 8> projected_ready_;

  std::thread decode_thread_;
  std::thread project_thread_;
  std::atomic<bool> running_{false};

  mutable std::mutex params_mutex_;
  ProjectionParams params_;

  mutable std::mutex stats_mutex_;
  StageTimer decode_timer_;
  StageTimer project_timer_;
  StageTimer total_timer_;
  double fps_ = 0.0;
  bool hardware_ = false;

  std::atomic<int> latest_slot_{-1};
};

}  // namespace omni
```

- [ ] **Step 4: Write the pipeline implementation**

`src/app/pipeline.cpp`:

```cpp
#include "app/pipeline.hpp"

#include <chrono>

#include "core/log.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "project/erp_projector.hpp"
#include "source/camera_source.hpp"
#include "source/file_source.hpp"

namespace omni {
namespace {

int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void resolution_size(const std::string& name, int& width, int& height) {
  if (name == "3840x1920") {
    width = 3840;
    height = 1920;
  } else if (name == "2560x1280") {
    width = 2560;
    height = 1280;
  } else if (name == "2304x1152") {
    width = 2304;
    height = 1152;
  } else {
    width = 1920;
    height = 960;
  }
}

}  // namespace

Pipeline::Pipeline()
    : decoded_pool_(12, 1920, 960, PixelFormat::BGR24),
      projected_pool_(12, 1920, 960, PixelFormat::BGR24) {}

Pipeline::~Pipeline() { stop(); }

bool Pipeline::start(const AppConfig& config, std::string& error) {
  stop();

  int width = 0;
  int height = 0;
  resolution_size(config.source.resolution, width, height);

  if (config.source.file.empty()) {
    source_ = std::make_unique<CameraSource>();
  } else {
    source_ = std::make_unique<FileSource>();
  }

  if (!source_->start(config.source)) {
    error = source_->info().reason.empty() ? "source failed to start"
                                           : source_->info().reason;
    source_.reset();
    return false;
  }

  const SourceInfo info = source_->info();
  if (info.width > 0 && info.height > 0) {
    width = info.width;
    height = info.height;
  }

  decoded_pool_ = FramePool(12, width, height, PixelFormat::BGR24);
  projected_pool_ = FramePool(12, config.projection.out_width,
                              config.projection.out_height,
                              PixelFormat::BGR24);

  decoder_ = std::make_unique<FfmpegDecoder>();
  if (!decoder_->open(info.h265, config.prefer_hw)) {
    error = "decoder failed to open";
    source_->stop();
    source_.reset();
    decoder_.reset();
    return false;
  }
  hardware_ = decoder_->hardware();

  projector_ = std::make_unique<ErpProjector>();
  LensRig rig = config.rig;
  rig.half_width = width / 2;
  rig.half_height = height;
  projector_->set_rig(rig);

  {
    std::lock_guard<std::mutex> lock(params_mutex_);
    params_ = config.projection;
  }

  running_.store(true);
  decode_thread_ = std::thread(&Pipeline::decode_loop, this);
  project_thread_ = std::thread(&Pipeline::project_loop, this);
  log(LogLevel::Info, "pipeline started");
  return true;
}

void Pipeline::stop() {
  if (!running_.exchange(false)) {
    if (source_) {
      source_->stop();
    }
    return;
  }
  if (decode_thread_.joinable()) {
    decode_thread_.join();
  }
  if (project_thread_.joinable()) {
    project_thread_.join();
  }
  if (source_) {
    source_->stop();
  }
  if (decoder_) {
    decoder_->close();
  }
  latest_slot_.store(-1);
}

void Pipeline::decode_loop() {
  EncodedPacket packet;
  int64_t last_frame_ns = 0;
  int frames_in_window = 0;
  int64_t window_start_ns = now_ns();

  while (running_.load()) {
    if (!source_->pollEncoded(packet)) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    const int slot = decoded_pool_.acquire();
    if (slot < 0) {
      continue;
    }

    Frame& frame = decoded_pool_.at(slot);
    const int64_t start_ns = now_ns();
    if (!decoder_->decode(packet, frame)) {
      decoded_pool_.release(slot);
      continue;
    }

    frame.stage_ts_ns[kStageSdk] = packet.ts_ns;
    frame.stage_ts_ns[kStageDecode] = now_ns();
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      decode_timer_.add(frame.stage_ts_ns[kStageDecode] - start_ns);
    }

    decoded_ready_.push(slot);

    ++frames_in_window;
    const int64_t now = now_ns();
    if (now - window_start_ns >= 1000000000LL) {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      fps_ = static_cast<double>(frames_in_window) * 1e9 /
             static_cast<double>(now - window_start_ns);
      frames_in_window = 0;
      window_start_ns = now;
    }
    last_frame_ns = now;
  }
  (void)last_frame_ns;
}

void Pipeline::project_loop() {
  int slot = -1;
  while (running_.load()) {
    if (!decoded_ready_.pop(slot)) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    ProjectionParams params;
    {
      std::lock_guard<std::mutex> lock(params_mutex_);
      params = params_;
    }

    const int out_slot = projected_pool_.acquire();
    if (out_slot < 0) {
      decoded_pool_.release(slot);
      continue;
    }

    const int64_t start_ns = now_ns();
    Frame& in = decoded_pool_.at(slot);
    Frame& out = projected_pool_.at(out_slot);
    projector_->project(in, out, params);
    out.stage_ts_ns[kStageSdk] = in.stage_ts_ns[kStageSdk];
    out.stage_ts_ns[kStageDecode] = in.stage_ts_ns[kStageDecode];
    out.stage_ts_ns[kStageProject] = now_ns();

    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      project_timer_.add(out.stage_ts_ns[kStageProject] - start_ns);
      total_timer_.add(out.stage_ts_ns[kStageProject] -
                       out.stage_ts_ns[kStageSdk]);
    }

    decoded_pool_.release(slot);

    const int previous = latest_slot_.exchange(out_slot);
    if (previous >= 0) {
      projected_pool_.release(previous);
    }
  }
}

PipelineStats Pipeline::stats() const {
  std::lock_guard<std::mutex> lock(stats_mutex_);
  PipelineStats out;
  out.decode_p50_ns = decode_timer_.percentile(0.50);
  out.decode_p95_ns = decode_timer_.percentile(0.95);
  out.project_p50_ns = project_timer_.percentile(0.50);
  out.project_p95_ns = project_timer_.percentile(0.95);
  out.total_p50_ns = total_timer_.percentile(0.50);
  out.total_p95_ns = total_timer_.percentile(0.95);
  out.dropped_packets = decoded_ready_.dropped();
  out.dropped_frames = projected_ready_.dropped();
  out.fps = fps_;
  out.hardware_decoder = hardware_;
  return out;
}

void Pipeline::set_projection(const ProjectionParams& params) {
  std::lock_guard<std::mutex> lock(params_mutex_);
  params_ = params;
}

ProjectionParams Pipeline::projection() const {
  std::lock_guard<std::mutex> lock(params_mutex_);
  return params_;
}

bool Pipeline::latest(Frame& out, int& slot) {
  const int current = latest_slot_.load();
  if (current < 0) {
    return false;
  }
  out = projected_pool_.at(current);
  slot = current;
  return true;
}

void Pipeline::release(int slot) {
  // The slot stays owned by the pipeline until a newer frame replaces it.
  (void)slot;
}

const cv::Mat& Pipeline::distortion() const {
  return projector_->distortion();
}

}  // namespace omni
```

- [ ] **Step 5: Wire into the build**

Add `src/app/pipeline.cpp` to `omni_app`; append to `tests/CMakeLists.txt`:

```cmake
add_executable(test_pipeline test_pipeline.cpp)
target_link_libraries(test_pipeline PRIVATE omni_app omni_decode omni_source omni_project GTest::gtest GTest::gtest_main)
add_test(NAME test_pipeline COMMAND test_pipeline)
```

- [ ] **Step 6: Run the test to verify it passes**

Run: `cmake -B build && cmake --build build -j && ctest --test-dir build --output-on-failure -R test_pipeline`
Expected: 4 tests pass.

- [ ] **Step 7: Commit**

```bash
git add CMakeLists.txt tests/CMakeLists.txt src/app/pipeline.hpp src/app/pipeline.cpp tests/test_pipeline.cpp
git commit -m "feat: pipeline assembly with decode and project threads"
```

---

---

### Task 13: GUI application shell

**Files:**
- Create: `3rdparty/imgui/` (vendored Dear ImGui sources)
- Create: `src/ui/app.hpp`
- Create: `src/ui/app.cpp`
- Create: `src/ui/view_panel.hpp`
- Create: `src/ui/view_panel.cpp`
- Create: `src/app/main.cpp`
- Modify: `CMakeLists.txt`
- Test: `tests/test_view_panel.cpp`

**Interfaces:**
- Consumes: `Pipeline` from Task 12 (`start`, `stop`, `running`, `stats`, `set_projection`, `projection`, `latest`, `release`, `distortion`), `AppConfig` and `load_config` from Task 10, `log` from Task 1.
- Produces: `class ui::App` with `App(const AppConfig&)`, `bool init(std::string& error)`, `void run()`, `void shutdown()`; `enum class ViewMode {Raw, Erp, DynamicErp, Distortion}`; `class ui::ViewPanel` with `ViewMode mode() const`, `void set_mode(ViewMode)`, `void draw(GLuint texture, int tex_width, int tex_height, float zoom)`; `int run_app(int argc, char** argv)`.

- [ ] **Step 1: Install GLFW and vendor Dear ImGui**

```bash
sudo apt install -y libglfw3-dev
mkdir -p 3rdparty/imgui
cd 3rdparty/imgui
curl -L -o imgui.tar.gz https://github.com/ocornut/imgui/archive/refs/tags/v1.90.4.tar.gz
tar xzf imgui.tar.gz --strip-components=1
rm imgui.tar.gz
ls imgui.cpp imgui_draw.cpp imgui_tables.cpp imgui_widgets.cpp backends/imgui_impl_glfw.cpp backends/imgui_impl_opengl3.cpp
```

Expected: all six files listed. If the download fails, the vendored copy is a hard requirement — do not substitute a system package.

- [ ] **Step 2: Write the failing test for the view mode selector**

```cpp
// tests/test_view_panel.cpp
#include <gtest/gtest.h>

#include "ui/view_panel.hpp"

TEST(ViewPanel, DefaultsToErp) {
  ui::ViewPanel panel;
  EXPECT_EQ(panel.mode(), ui::ViewMode::Erp);
}

TEST(ViewPanel, SetModeRoundTrips) {
  ui::ViewPanel panel;
  panel.set_mode(ui::ViewMode::Distortion);
  EXPECT_EQ(panel.mode(), ui::ViewMode::Distortion);
  panel.set_mode(ui::ViewMode::Raw);
  EXPECT_EQ(panel.mode(), ui::ViewMode::Raw);
}

TEST(ViewPanel, ModeCountMatchesEnum) {
  EXPECT_EQ(ui::kViewModeCount, 4);
}
```

- [ ] **Step 3: Run the test to verify it fails**

Run: `cmake --build build --target test_view_panel && ./build/tests/test_view_panel`
Expected: FAIL — `ui/view_panel.hpp: No such file or directory`.

- [ ] **Step 4: Write the view panel header and implementation**

```cpp
// src/ui/view_panel.hpp
#ifndef OMNI_UI_VIEW_PANEL_HPP_
#define OMNI_UI_VIEW_PANEL_HPP_

#include <GL/gl.h>

namespace ui {

enum class ViewMode { Raw = 0, Erp = 1, DynamicErp = 2, Distortion = 3 };

constexpr int kViewModeCount = 4;

const char* view_mode_name(ViewMode mode);

class ViewPanel {
 public:
  ViewMode mode() const { return mode_; }
  void set_mode(ViewMode mode) { mode_ = mode; }

  // Draws the texture into the remaining window area, letterboxed.
  void draw(GLuint texture, int tex_width, int tex_height, float zoom);

 private:
  ViewMode mode_ = ViewMode::Erp;
};

}  // namespace ui

#endif  // OMNI_UI_VIEW_PANEL_HPP_
```

```cpp
// src/ui/view_panel.cpp
#include "ui/view_panel.hpp"

#include <imgui.h>

#include <algorithm>

namespace ui {

const char* view_mode_name(ViewMode mode) {
  switch (mode) {
    case ViewMode::Raw:
      return "Raw fisheye";
    case ViewMode::Erp:
      return "ERP";
    case ViewMode::DynamicErp:
      return "Dynamic ERP";
    case ViewMode::Distortion:
      return "Distortion map";
  }
  return "ERP";
}

void ViewPanel::draw(GLuint texture, int tex_width, int tex_height, float zoom) {
  const ImGuiViewport* viewport = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(viewport->WorkPos);
  ImGui::SetNextWindowSize(viewport->WorkSize);
  ImGui::Begin("view", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                   ImGuiWindowFlags_NoBringToFrontOnFocus);

  const ImVec2 avail = ImGui::GetContentRegionAvail();
  if (tex_width <= 0 || tex_height <= 0 || avail.x <= 0.0f || avail.y <= 0.0f) {
    ImGui::End();
    return;
  }

  const float scale =
      std::min(avail.x / static_cast<float>(tex_width),
               avail.y / static_cast<float>(tex_height)) *
      zoom;
  const ImVec2 size(static_cast<float>(tex_width) * scale,
                    static_cast<float>(tex_height) * scale);
  const ImVec2 cursor = ImGui::GetCursorPos();
  ImGui::SetCursorPos(ImVec2(cursor.x + (avail.x - size.x) * 0.5f,
                             cursor.y + (avail.y - size.y) * 0.5f));
  ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<intptr_t>(texture)),
               size);
  ImGui::End();
}

}  // namespace ui
```

- [ ] **Step 5: Run the test to verify it passes**

Run: `cmake --build build --target test_view_panel && ./build/tests/test_view_panel`
Expected: PASS — 3 tests.

- [ ] **Step 6: Write the GLFW/ImGui application shell**

```cpp
// src/ui/app.hpp
#ifndef OMNI_UI_APP_HPP_
#define OMNI_UI_APP_HPP_

#include <GL/gl.h>

#include <string>

#include "app/config.hpp"
#include "app/pipeline.hpp"
#include "ui/view_panel.hpp"

namespace ui {

using omni::AppConfig;
using omni::Frame;
using omni::LogLevel;
using omni::Pipeline;
using omni::log;

class App {
 public:
  explicit App(const AppConfig& config);
  ~App();

  bool init(std::string& error);
  void run();
  void shutdown();

 private:
  void upload_texture(const Frame& frame);
  void draw_control_panel();

  AppConfig config_;
  Pipeline pipeline_;
  ViewPanel view_panel_;
  GLuint texture_ = 0;
  int tex_width_ = 0;
  int tex_height_ = 0;
  bool running_ = true;
};

}  // namespace ui

#endif  // OMNI_UI_APP_HPP_
```

```cpp
// src/ui/app.cpp
#include "ui/app.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <cstdio>

#include "core/log.hpp"

namespace ui {
namespace {

void glfw_error_callback(int code, const char* description) {
  std::fprintf(stderr, "GLFW error %d: %s\n", code, description);
}

}  // namespace

App::App(const AppConfig& config) : config_(config) {}

App::~App() { shutdown(); }

bool App::init(std::string& error) {
  glfwSetErrorCallback(glfw_error_callback);
  if (glfwInit() == GLFW_FALSE) {
    error = "glfwInit failed";
    return false;
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow* window =
      glfwCreateWindow(1600, 900, "omnidirectional projection", nullptr, nullptr);
  if (window == nullptr) {
    error = "glfwCreateWindow failed";
    glfwTerminate();
    return false;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 130");

  glGenTextures(1, &texture_);
  glBindTexture(GL_TEXTURE_2D, texture_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glBindTexture(GL_TEXTURE_2D, 0);

  std::string pipeline_error;
  if (!pipeline_.start(config_, pipeline_error)) {
    log(LogLevel::Warn, "pipeline did not start: " + pipeline_error);
  }
  return true;
}

void App::upload_texture(const Frame& frame) {
  if (frame.data == nullptr || frame.width <= 0 || frame.height <= 0) {
    return;
  }
  glBindTexture(GL_TEXTURE_2D, texture_);
  if (frame.width != tex_width_ || frame.height != tex_height_) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, frame.width, frame.height, 0, GL_BGR,
                 GL_UNSIGNED_BYTE, frame.data);
    tex_width_ = frame.width;
    tex_height_ = frame.height;
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, frame.width, frame.height, GL_BGR,
                    GL_UNSIGNED_BYTE, frame.data);
  }
  glBindTexture(GL_TEXTURE_2D, 0);
}

void App::draw_control_panel() {
  ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
  ImGui::SetNextWindowSize(ImVec2(320.0f, ImGui::GetIO().DisplaySize.y));
  ImGui::Begin("controls", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove);

  ImGui::Text("View");
  for (int i = 0; i < kViewModeCount; ++i) {
    const ViewMode mode = static_cast<ViewMode>(i);
    if (ImGui::RadioButton(view_mode_name(mode), view_panel_.mode() == mode)) {
      view_panel_.set_mode(mode);
    }
  }

  ImGui::Separator();
  ImGui::Text("Projection");
  ProjectionParams params = pipeline_.projection();
  bool changed = false;
  changed |= ImGui::SliderFloat("yaw", &params.yaw_deg, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("pitch", &params.pitch_deg, -90.0f, 90.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("roll", &params.roll_deg, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("fov", &params.fov_deg, 10.0f, 180.0f, "%.1f deg");
  if (changed) {
    pipeline_.set_projection(params);
  }
  if (ImGui::Button("Reset")) {
    ProjectionParams reset;
    pipeline_.set_projection(reset);
  }

  ImGui::Separator();
  ImGui::Text("Source: %s", pipeline_.running() ? "running" : "stopped");
  if (ImGui::Button(pipeline_.running() ? "Stop" : "Start")) {
    if (pipeline_.running()) {
      pipeline_.stop();
    } else {
      std::string error;
      if (!pipeline_.start(config_, error)) {
        log(LogLevel::Warn, "pipeline did not start: " + error);
      }
    }
  }

  ImGui::End();
}

void App::run() {
  GLFWwindow* window = glfwGetCurrentContext();
  while (running_ && glfwWindowShouldClose(window) == GLFW_FALSE) {
    glfwPollEvents();

    Frame frame{};
    int slot = -1;
    if (pipeline_.latest(frame, slot)) {
      upload_texture(frame);
      pipeline_.release(slot);
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    draw_control_panel();
    view_panel_.draw(texture_, tex_width_, tex_height_, 1.0f);

    ImGui::Render();
    int display_w = 0;
    int display_h = 0;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window);
  }
}

void App::shutdown() {
  pipeline_.stop();
  if (texture_ != 0) {
    glDeleteTextures(1, &texture_);
    texture_ = 0;
  }
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwTerminate();
}

}  // namespace ui
```

- [ ] **Step 7: Write main.cpp**

```cpp
// src/app/main.cpp
#include <cstring>
#include <string>

#include "app/config.hpp"
#include "core/log.hpp"
#include "ui/app.hpp"

namespace {

struct Args {
  std::string config_path = "config/default.yaml";
  std::string log_path;
  std::string source_override;
};

bool parse_args(int argc, char** argv, Args& args, std::string& error) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      args.config_path = argv[++i];
    } else if (arg == "--log" && i + 1 < argc) {
      args.log_path = argv[++i];
    } else if (arg == "--source" && i + 1 < argc) {
      args.source_override = argv[++i];
    } else {
      error = "unknown argument: " + arg;
      return false;
    }
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Args args;
  std::string error;
  if (!parse_args(argc, argv, args, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  if (!args.log_path.empty()) {
    set_log_file(args.log_path);
  }

  AppConfig config;
  if (!load_config(args.config_path, config, error)) {
    log(LogLevel::Error, error);
    return 1;
  }
  if (!args.source_override.empty()) {
    config.source.type = args.source_override;
  }
  if (!validate_config(config, error)) {
    log(LogLevel::Error, error);
    return 1;
  }

  ui::App app(config);
  if (!app.init(error)) {
    log(LogLevel::Error, error);
    return 1;
  }
  app.run();
  app.shutdown();
  return 0;
}
```

- [ ] **Step 8: Wire the GUI into CMake**

Add to `CMakeLists.txt` after the `omni_app` target:

```cmake
find_package(glfw3 3.3 REQUIRED)
find_package(OpenGL REQUIRED)

set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/imgui)
add_library(imgui STATIC
  ${IMGUI_DIR}/imgui.cpp
  ${IMGUI_DIR}/imgui_draw.cpp
  ${IMGUI_DIR}/imgui_tables.cpp
  ${IMGUI_DIR}/imgui_widgets.cpp
  ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
  ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
target_link_libraries(imgui PUBLIC glfw OpenGL::GL)

add_library(omni_ui STATIC
  src/ui/app.cpp
  src/ui/view_panel.cpp
)
target_link_libraries(omni_ui PUBLIC omni_app imgui glfw OpenGL::GL)

add_executable(omnidirectional_projection src/app/main.cpp)
target_link_libraries(omnidirectional_projection PRIVATE omni_ui)
```

Add to `tests/CMakeLists.txt`:

```cmake
omni_add_test(test_view_panel)
target_link_libraries(test_view_panel PRIVATE omni_ui)
```

- [ ] **Step 9: Build and verify the binary starts**

Run: `cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j`
Expected: builds without errors.

Run: `./build/omnidirectional_projection --config config/default.yaml`
Expected: a window opens with a left control panel and a dark view area. With no camera connected, the log shows `pipeline did not start: camera not found`. Close the window.

- [ ] **Step 10: Commit**

```bash
git add 3rdparty/imgui src/ui src/app/main.cpp CMakeLists.txt tests/CMakeLists.txt tests/test_view_panel.cpp
git commit -m "feat: add GLFW/ImGui application shell with view panel"
```

---

### Task 14: Render thread wired to the pipeline

**Files:**
- Modify: `src/ui/app.cpp`
- Modify: `src/ui/app.hpp`
- Test: `tests/test_app_controls.cpp`

**Interfaces:**
- Consumes: `Pipeline::latest(Frame&, int&)`, `Pipeline::release(int)`, `Pipeline::set_projection(const ProjectionParams&)`, `Pipeline::projection()`, `Pipeline::stats()`.
- Produces: `struct ui::ControlState {float yaw_deg, pitch_deg, roll_deg, fov_deg, zoom; ViewMode mode;}` with `ControlState ui::read_controls_from(const ProjectionParams&, ViewMode, float zoom)` and `void ui::apply_controls_to(const ControlState&, ProjectionParams&)`; `struct ui::ViewInput {float pan_dx, pan_dy, wheel;}` with `ViewInput ui::collect_view_input()`.

- [ ] **Step 1: Write the failing test for control state mapping**

```cpp
// tests/test_app_controls.cpp
#include <gtest/gtest.h>

#include "ui/app.hpp"

TEST(AppControls, ReadControlsMirrorsPipelineProjection) {
  ProjectionParams params;
  params.yaw_deg = 12.0;
  params.pitch_deg = -7.0;
  params.roll_deg = 3.0;
  params.fov_deg = 150.0;

  const ui::ControlState state =
      ui::read_controls_from(params, ui::ViewMode::DynamicErp, 2.5f);
  EXPECT_FLOAT_EQ(state.yaw_deg, 12.0f);
  EXPECT_FLOAT_EQ(state.pitch_deg, -7.0f);
  EXPECT_FLOAT_EQ(state.roll_deg, 3.0f);
  EXPECT_FLOAT_EQ(state.fov_deg, 150.0f);
  EXPECT_FLOAT_EQ(state.zoom, 2.5f);
  EXPECT_EQ(state.mode, ui::ViewMode::DynamicErp);
}

TEST(AppControls, ApplyControlsWritesProjection) {
  ProjectionParams params;
  ui::ControlState state;
  state.yaw_deg = 45.0f;
  state.pitch_deg = 10.0f;
  state.roll_deg = -5.0f;
  state.fov_deg = 120.0f;
  state.zoom = 1.0f;
  state.mode = ui::ViewMode::Erp;

  ui::apply_controls_to(state, params);
  EXPECT_DOUBLE_EQ(params.yaw_deg, 45.0);
  EXPECT_DOUBLE_EQ(params.pitch_deg, 10.0);
  EXPECT_DOUBLE_EQ(params.roll_deg, -5.0);
  EXPECT_DOUBLE_EQ(params.fov_deg, 120.0);
}

TEST(AppControls, DynamicErpModeSelectsDynamicType) {
  ProjectionParams params;
  ui::ControlState state;
  state.mode = ui::ViewMode::DynamicErp;
  ui::apply_controls_to(state, params);
  EXPECT_EQ(params.type, ProjectionType::DynamicErp);
}

TEST(AppControls, ErpModeSelectsErpType) {
  ProjectionParams params;
  params.type = ProjectionType::DynamicErp;
  ui::ControlState state;
  state.mode = ui::ViewMode::Erp;
  ui::apply_controls_to(state, params);
  EXPECT_EQ(params.type, ProjectionType::Erp);
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake --build build --target test_app_controls && ./build/tests/test_app_controls`
Expected: FAIL — `ui::ControlState` is not a member of `ui`.

- [ ] **Step 3: Add the control state helpers**

Add to `src/ui/app.hpp` before `class App`:

```cpp
using omni::ProjectionParams;
using omni::ProjectionType;

struct ControlState {
  float yaw_deg = 0.0f;
  float pitch_deg = 0.0f;
  float roll_deg = 0.0f;
  float fov_deg = 180.0f;
  float zoom = 1.0f;
  ViewMode mode = ViewMode::Erp;
};

ControlState read_controls_from(const ProjectionParams& params, ViewMode mode,
                                float zoom);
void apply_controls_to(const ControlState& state, ProjectionParams& params);
```

Add to `src/ui/app.cpp`:

```cpp
ControlState read_controls_from(const ProjectionParams& params, ViewMode mode,
                                float zoom) {
  ControlState state;
  state.yaw_deg = static_cast<float>(params.yaw_deg);
  state.pitch_deg = static_cast<float>(params.pitch_deg);
  state.roll_deg = static_cast<float>(params.roll_deg);
  state.fov_deg = static_cast<float>(params.fov_deg);
  state.zoom = zoom;
  state.mode = mode;
  return state;
}

void apply_controls_to(const ControlState& state, ProjectionParams& params) {
  params.yaw_deg = state.yaw_deg;
  params.pitch_deg = state.pitch_deg;
  params.roll_deg = state.roll_deg;
  params.fov_deg = state.fov_deg;
  if (state.mode == ViewMode::DynamicErp) {
    params.type = ProjectionType::DynamicErp;
  } else if (state.mode == ViewMode::Erp) {
    params.type = ProjectionType::Erp;
  }
}
```

- [ ] **Step 4: Run the test to verify it passes**

Run: `cmake --build build --target test_app_controls && ./build/tests/test_app_controls`
Expected: PASS — 4 tests.

- [ ] **Step 5: Use the helpers in the control panel and add zoom**

Replace the projection block in `App::draw_control_panel()` with:

```cpp
  ImGui::Separator();
  ImGui::Text("Projection");
  ControlState state =
      read_controls_from(pipeline_.projection(), view_panel_.mode(), zoom_);
  bool changed = false;
  changed |= ImGui::SliderFloat("yaw", &state.yaw_deg, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("pitch", &state.pitch_deg, -90.0f, 90.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("roll", &state.roll_deg, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("fov", &state.fov_deg, 10.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("zoom", &state.zoom, 1.0f, 8.0f, "%.2fx");
  if (changed) {
    zoom_ = state.zoom;
    ProjectionParams params = pipeline_.projection();
    apply_controls_to(state, params);
    pipeline_.set_projection(params);
  }
  if (ImGui::Button("Reset")) {
    zoom_ = 1.0f;
    pipeline_.set_projection(ProjectionParams{});
  }
```

Add `float zoom_ = 1.0f;` to the private members of `App` in `src/ui/app.hpp`, and pass `zoom_` instead of `1.0f` to `view_panel_.draw(...)` in `App::run()`.

- [ ] **Step 6: Add mouse pan and wheel zoom in the view area**

Add to `src/ui/view_panel.hpp`:

```cpp
struct ViewInput {
  float pan_dx = 0.0f;
  float pan_dy = 0.0f;
  float wheel = 0.0f;
};

ViewInput collect_view_input();
```

Add to `src/ui/view_panel.cpp`:

```cpp
ViewInput collect_view_input() {
  ViewInput input;
  if (ImGui::IsWindowHovered() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
    const ImVec2 delta = ImGui::GetIO().MouseDelta;
    input.pan_dx = delta.x;
    input.pan_dy = delta.y;
  }
  if (ImGui::IsWindowHovered()) {
    input.wheel = ImGui::GetIO().MouseWheel;
  }
  return input;
}
```

In `App::run()`, after `view_panel_.draw(...)`, apply the input:

```cpp
    const ui::ViewInput input = ui::collect_view_input();
    if (input.pan_dx != 0.0f || input.pan_dy != 0.0f || input.wheel != 0.0f) {
      ProjectionParams params = pipeline_.projection();
      params.yaw_deg -= input.pan_dx * 0.25;
      params.pitch_deg += input.pan_dy * 0.25;
      if (params.pitch_deg > 90.0) params.pitch_deg = 90.0;
      if (params.pitch_deg < -90.0) params.pitch_deg = -90.0;
      zoom_ *= (1.0f + input.wheel * 0.1f);
      if (zoom_ < 1.0f) zoom_ = 1.0f;
      if (zoom_ > 8.0f) zoom_ = 8.0f;
      pipeline_.set_projection(params);
    }
```

- [ ] **Step 7: Build and verify interactively**

Run: `cmake --build build -j && ./build/omnidirectional_projection --config config/default.yaml --source file`
Expected: window opens; dragging in the view area changes yaw and pitch; the wheel changes zoom; the sliders reflect the changes.

- [ ] **Step 8: Commit**

```bash
git add src/ui/app.hpp src/ui/app.cpp src/ui/view_panel.hpp src/ui/view_panel.cpp tests/test_app_controls.cpp tests/CMakeLists.txt
git commit -m "feat: wire render thread to pipeline with pan and zoom controls"
```

---

### Task 15: Stats panel with latency instrumentation

**Files:**
- Create: `src/ui/stats_panel.hpp`
- Create: `src/ui/stats_panel.cpp`
- Modify: `src/ui/app.cpp`
- Modify: `CMakeLists.txt`
- Test: `tests/test_stats_panel.cpp`

**Interfaces:**
- Consumes: `PipelineStats` from Task 12 (`decode_p50_ns`, `decode_p95_ns`, `project_p50_ns`, `project_p95_ns`, `total_p50_ns`, `total_p95_ns`, `dropped_packets`, `dropped_frames`, `fps`, `hardware_decoder`).
- Produces: `std::string ui::format_latency(int64_t ns)` returning e.g. `"12.34 ms"`; `void ui::draw_stats(const PipelineStats&)`.

- [ ] **Step 1: Write the failing test for latency formatting**

```cpp
// tests/test_stats_panel.cpp
#include <gtest/gtest.h>

#include "ui/stats_panel.hpp"

TEST(StatsPanel, FormatsMilliseconds) {
  EXPECT_EQ(ui::format_latency(12340000), "12.34 ms");
}

TEST(StatsPanel, FormatsSubMillisecond) {
  EXPECT_EQ(ui::format_latency(450000), "0.45 ms");
}

TEST(StatsPanel, FormatsZero) {
  EXPECT_EQ(ui::format_latency(0), "0.00 ms");
}

TEST(StatsPanel, FormatsLargeValue) {
  EXPECT_EQ(ui::format_latency(1234567890), "1234.57 ms");
}
```

- [ ] **Step 2: Run the test to verify it fails**

Run: `cmake --build build --target test_stats_panel && ./build/tests/test_stats_panel`
Expected: FAIL — `ui/stats_panel.hpp: No such file or directory`.

- [ ] **Step 3: Write the stats panel**

```cpp
// src/ui/stats_panel.hpp
#ifndef OMNI_UI_STATS_PANEL_HPP_
#define OMNI_UI_STATS_PANEL_HPP_

#include <cstdint>
#include <string>

#include "app/pipeline.hpp"

namespace ui {

using omni::PipelineStats;

std::string format_latency(int64_t ns);

void draw_stats(const PipelineStats& stats);

}  // namespace ui

#endif  // OMNI_UI_STATS_PANEL_HPP_
```

```cpp
// src/ui/stats_panel.cpp
#include "ui/stats_panel.hpp"

#include <imgui.h>

#include <cstdio>

namespace ui {

std::string format_latency(int64_t ns) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.2f ms",
                static_cast<double>(ns) / 1e6);
  return std::string(buffer);
}

void draw_stats(const PipelineStats& stats) {
  ImGui::Separator();
  ImGui::Text("Stats");
  ImGui::Text("fps: %.1f", stats.fps);
  ImGui::Text("decoder: %s", stats.hardware_decoder ? "VAAPI" : "SW");

  if (ImGui::BeginTable("latency", 3,
                        ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
    ImGui::TableSetupColumn("stage");
    ImGui::TableSetupColumn("p50");
    ImGui::TableSetupColumn("p95");
    ImGui::TableHeadersRow();

    const struct {
      const char* name;
      int64_t p50;
      int64_t p95;
    } rows[] = {
        {"decode", stats.decode_p50_ns, stats.decode_p95_ns},
        {"project", stats.project_p50_ns, stats.project_p95_ns},
        {"total", stats.total_p50_ns, stats.total_p95_ns},
    };
    for (const auto& row : rows) {
      ImGui::TableNextRow();
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(row.name);
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(format_latency(row.p50).c_str());
      ImGui::TableNextColumn();
      ImGui::TextUnformatted(format_latency(row.p95).c_str());
    }
    ImGui::EndTable();
  }

  ImGui::Text("dropped packets: %zu", stats.dropped_packets);
  ImGui::Text("dropped frames: %zu", stats.dropped_frames);
}

}  // namespace ui
```

- [ ] **Step 4: Run the test to verify it passes**

Run: `cmake --build build --target test_stats_panel && ./build/tests/test_stats_panel`
Expected: PASS — 4 tests.

- [ ] **Step 5: Add the stats panel to the control panel**

In `src/ui/app.cpp`, add `#include "ui/stats_panel.hpp"` and call `draw_stats(pipeline_.stats());` at the end of `App::draw_control_panel()`, before `ImGui::End()`.

- [ ] **Step 6: Wire into CMake**

Add `src/ui/stats_panel.cpp` to the `omni_ui` sources, and to `tests/CMakeLists.txt`:

```cmake
omni_add_test(test_stats_panel)
target_link_libraries(test_stats_panel PRIVATE omni_ui)
```

- [ ] **Step 7: Build and verify the stats appear**

Run: `cmake --build build -j && ./build/omnidirectional_projection --config config/default.yaml --source file`
Expected: the left panel shows fps, decoder, a latency table with p50/p95 for decode/project/total, and dropped counters.

- [ ] **Step 8: Commit**

```bash
git add src/ui/stats_panel.hpp src/ui/stats_panel.cpp src/ui/app.cpp CMakeLists.txt tests/CMakeLists.txt tests/test_stats_panel.cpp
git commit -m "feat: add stats panel with per-stage latency percentiles"
```

---

### Task 16: README with build, run, and manual checklist

**Files:**
- Create: `README.md`

**Interfaces:**
- Consumes: nothing.
- Produces: nothing.

- [ ] **Step 1: Write the README**

```markdown
# Omnidirectional Projection

Standalone C++ application that reads the live dual-fisheye stream from an
Insta360 camera and renders it in a chosen projection with interactive
control. Replaces the ROS2 stack for the latency-critical part of the
pipeline.

## Requirements

- Ubuntu 22.04, g++ 11, CMake 3.22
- OpenCV 4.5, Eigen 3.4, yaml-cpp 0.7, GLEW 2.2, GLFW 3.3
- FFmpeg development libraries (libavcodec, libavformat, libavutil, libswscale)
- libva (VAAPI) for hardware decoding
- Insta360 CameraSDK 2.1.8 (vendored in `3rdparty/insta360_sdk`)

Install the missing system packages:

```bash
sudo apt install -y libglfw3-dev libglew-dev libopencv-dev libeigen3-dev \
  libyaml-cpp-dev libavcodec-dev libavformat-dev libavutil-dev \
  libswscale-dev libva-dev
```

## Build

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build
```

## Run

```bash
./build/omnidirectional_projection --config config/default.yaml
./build/omnidirectional_projection --config config/default.yaml --source file
./build/omnidirectional_projection --config config/default.yaml --log run.log
```

## Camera setup

The camera must have a micro-SD card inserted, be in dual-lens mode, and have
its USB mode set to Android. A udev rule must create `/dev/insta`:

```
SUBSYSTEM=="usb", ATTR{idVendor}=="2e1a", MODE="0777", SYMLINK+="insta"
```

## Manual checklist

- [ ] Camera connected, press `Start`, raw fisheye is visible.
- [ ] Switch the view to ERP, the image is stitched with no visible seam.
- [ ] Move the pitch slider, the pole moves and the image rebuilds without
      freezing.
- [ ] Select 3840x1920, the Stats panel shows growth in `project` and `total`.
- [ ] Disconnect the camera mid-run, a banner appears and the application
      stays alive.

## Layout

```
src/core/      Frame, FramePool, RingBuffer, StageTimer, logging
src/geometry/  fisheye and equirectangular camera models
src/source/    IFrameSource: camera (SDK) and file (FFmpeg)
src/decode/    IDecoder: VAAPI with software fallback
src/project/   map builder, distortion map, CPU ERP projector
src/app/       config, pipeline, main
src/ui/        GLFW + ImGui application
```
```

- [ ] **Step 2: Verify the documented commands work**

Run: `cmake -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build`
Expected: all tests pass.

- [ ] **Step 3: Commit**

```bash
git add README.md
git commit -m "docs: add README with build, run, and manual checklist"
```
