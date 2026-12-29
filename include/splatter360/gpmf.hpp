#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string_view>
namespace s360::gps {
inline uint16_t u16(const uint8_t *p) { return uint16_t(p[0] << 8 | p[1]); }
inline int32_t i32(const uint8_t *p) {
  return int32_t(uint32_t(u16(p)) << 16 | u16(p + 2));
}
struct Sample {
  std::array<double, 9> value;
  std::array<int32_t, 9> raw;
  int index, count;
  std::string_view altitude;
};
// Scope scales and type declarations to the enclosing GPMF stream.
// Only the documented MAX2 GPS9 layout is accepted. Never guess a scale.
struct Motion {
  std::string_view key, axes;
  const uint8_t *data;
  int count, size, scale;
  int64_t stamp, total;
};
template <class Emit, class MotionFn>
void parse(const uint8_t *p, size_t length, Emit &emit, MotionFn &motion,
           bool gps, int level = 0) {
  if (level > 8)
    throw std::runtime_error("Excessive GPMF nesting");
  int32_t scale[9]{};
  std::string_view type, altitude, axes;
  int divisor = 0;
  int64_t stamp = -1, total = -1;
  while (length) {
    if (length < 8)
      throw std::runtime_error("Truncated GPMF header");
    std::string_view key(reinterpret_cast<const char *>(p), 4);
    if (!p[0] && !p[1] && !p[2] && !p[3])
      return;
    int kind = p[4], size = p[5], n = u16(p + 6);
    size_t bytes = size * n, padded = (bytes + 3) & ~size_t(3);
    if (padded > length - 8)
      throw std::runtime_error("Truncated GPMF payload");
    auto data = p + 8;
    if (!kind)
      parse(data, bytes, emit, motion, gps, level + 1);
    else if (key == "ORIN" && bytes == 3)
      axes = {reinterpret_cast<const char *>(data), bytes};
    else if (key == "STMP" && bytes == 8)
      stamp = (uint64_t(uint32_t(i32(data))) << 32) | uint32_t(i32(data + 4));
    else if (key == "TSMP" && bytes == 4)
      total = uint32_t(i32(data));
    else if (key == "SCAL" && kind == 's' && bytes == 2)
      divisor = int16_t(u16(data));
    else if (!gps && (key == "ACCL" || key == "GYRO" || key == "MAGN" ||
                      key == "GRAV" || key == "IORI" || key == "CORI")) {
      if (kind != 's' || (size != 6 && size != 8) || divisor <= 0)
        throw std::runtime_error("Unsupported MAX2 motion layout");
      motion(Motion{key, axes, data, n, size, divisor, stamp, total});
    } else if (key == "SCAL" && kind == 'l' && size == 4 && n == 9)
      for (int k = 0; k < 9; k++)
        scale[k] = i32(data + 4 * k);
    else if (key == "TYPE")
      type = {reinterpret_cast<const char *>(data), bytes};
    else if (key == "GPSA")
      altitude = {reinterpret_cast<const char *>(data), bytes};
    else if (gps && key == "GPS9") {
      if (size != 32 || kind != '?' || type != "lllllllSS")
        throw std::runtime_error("Unsupported GPS9 layout");
      for (int j = 0; j < n; j++) {
        Sample s{};
        s.index = j;
        s.count = n;
        s.altitude = altitude;
        for (int k = 0; k < 9; k++) {
          if (scale[k] <= 0)
            throw std::runtime_error("Missing GPS9 scale");
          auto q = data + 32 * j;
          s.raw[k] = k < 7 ? i32(q + 4 * k) : u16(q + 28 + 2 * (k - 7));
          s.value[k] = double(s.raw[k]) / scale[k];
        }
        emit(s);
      }
    }
    length -= 8 + padded;
    p += 8 + padded;
  }
}
template <class Emit> void parse(const uint8_t *p, size_t length, Emit &emit) {
  auto skip = [](const Motion &) {};
  parse(p, length, emit, skip, true);
}
} // namespace s360::gps
