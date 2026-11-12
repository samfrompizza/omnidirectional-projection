#pragma once
#include <cstddef>
#include <cstdint>

// C-compatible boundary: never exchange STL/OpenCV allocations with MediaSDK's
// private dependencies. Every buffer remains owned by its allocating module.
struct OmniMediaCamera {
  const char *name;
  int codec;
  const char *const *calibration;
  size_t calibration_count;
  uint32_t src_width, src_height, dst_width, dst_height;
  int32_t offset_x, offset_y;
};
struct OmniMediaGyro {
  int64_t timestamp;
  double ax, ay, az, gx, gy, gz;
};
using OmniMediaPixels = void (*)(void *, const uint8_t *, size_t, int, int,
                                 int64_t);
struct OmniMediaApi {
  void *(*create)(char *, size_t);
  void (*destroy)(void *);
  bool (*configure)(void *, const OmniMediaCamera *, int, int, char *, size_t);
  bool (*start)(void *, char *, size_t);
  void (*stop)(void *);
  void (*video)(void *, const uint8_t *, size_t, int64_t, uint8_t, int);
  void (*gyro)(void *, const OmniMediaGyro *, size_t);
  void (*exposure)(void *, double, double);
  bool (*latest)(void *, void *, OmniMediaPixels, char *, size_t);
};
using OmniMediaGetApi = const OmniMediaApi *(*)();
