#include "splatter360/gpmf.hpp"
#include <vector>
#include "splatter360/motion.hpp"
using namespace s360::gps;
int main() {
  s360::MotionPrior prior;
  if (prior.weight(0) != 1)
    return 10;
  for (int j = 0; j < 20; j++)
    prior.addGyro(j * .001, .25);
  float rotation = prior.weight(0);
  prior.addSpeed(0, 7., 2., 0);
  prior.addSpeed(0, 7., 20., 3);
  if (rotation >= 1 || prior.weight(0) != rotation)
    return 11;
  prior.addSpeed(0, 7., 2., 3);
  if (prior.weight(0) >= rotation || prior.weight(1) != 1)
    return 12;

  std::vector<uint8_t> v;
  auto tag = [&](const char *s, int kind, int size, int count) {
    v.insert(v.end(), s, s + 4);
    for (int x : {kind, size, 0, count})
      v.push_back(uint8_t(x));
  };
  auto word = [&](uint32_t x) {
    for (int k = 24; k >= 0; k -= 8)
      v.push_back(uint8_t(x >> k));
  };
  tag("STRM", 0, 1, 136);
  tag("TYPE", 'c', 9, 1);
  for (char c : std::string_view("lllllllSS"))
    v.push_back(c);
  v.insert(v.end(), 3, 0);
  tag("SCAL", 'l', 4, 9);
  for (int x : {10000000, 10000000, 1000, 1000, 100, 1, 1000, 100, 1})
    word(x);
  tag("GPS9", '?', 32, 2);
  for (int j = 0; j < 2; j++)
    for (int x : {320000000, -970000000, 101000, 1000, 200, 9000, 100 + j * 100,
                  100 << 16 | 3})
      word(x);
  // An IMU-only pass must ignore GPS even in a mixed packet.
  tag("STRM", 0, 1, 28);
  tag("SCAL", 's', 2, 1);
  word(417u << 16);
  tag("ACCL", 's', 6, 1);
  word(1);
  word(2);
  int count = 0;
  int motion = 0;
  auto imu = [&](Motion m) {
    if (m.key == "ACCL" && m.size == 6 && m.scale == 417 && m.count == 1)
      motion++;
  };
  auto reject = [&](Sample) { count++; };
  parse(v.data(), v.size(), reject, imu, false);
  if (motion != 1 || count)
    return 4;
  auto emit = [&](Sample s) {
    if (s.index == count && s.value[1] == -97 && s.value[7] == 1 &&
        s.value[8] == 3)
      count++;
  };
  parse(v.data(), v.size(), emit);
  if (count != 2)
    return 1;
  try {
    parse(v.data(), v.size() - 1, emit);
    return 2;
  } catch (const std::runtime_error &) {
  }
  v[28] = 0;
  try {
    parse(v.data(), v.size(), emit);
    return 3;
  } catch (const std::runtime_error &) {
  }
}
