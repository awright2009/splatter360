// Independent inverse fixture. Encode each component of the unit direction
// as a monochrome strip, then sample it through the production projection.
#include "splatter360/projection.hpp"
#include <vector>
#include <algorithm>
using namespace s360;
int main() {
  constexpr int pitch = 5904;
  std::vector<uint8_t> strip[2];
  for (auto &p : strip)
    p.resize(pitch * 1920);
  int blended = 0;
  for (int k = 0; k < 3; ++k) {
    for (int x = 0; x < 5888; ++x) {
      int cell = x < 1984 ? 0 : x < 3904 ? 1 : 2;
      int u = x - (x < 992 ? 0 : x < 4896 ? 64 : 128) - 1920 * cell;
      float a = tanf(((u + .5f) / 1920 - .5f) * pi / 2);
      for (int y = 0; y < 1920; ++y) {
        float b = tanf(((y + .5f) / 1920 - .5f) * pi / 2);
        float inv = 120 / sqrtf(1 + a * a + b * b);
        const float xyz[6][3] = {{-1, b, a},  {a, b, 1},    {1, b, -a},
                                 {-b, 1, -a}, {-b, -a, -1}, {-b, -1, a}};
        for (int row = 0; row < 2; ++row)
          strip[row][y * pitch + x] = byte(128 + inv * xyz[row * 3 + cell][k]);
      }
    }
    for (int view = -1; view < 12; ++view) {
      Rig r = rig(view, 12, 257);
      for (int y = 0; y < r.height; ++y)
        for (int x = 0; x < r.width; ++x) {
          auto d = direction(r, x, y);
          auto q = project(d);
          if (q.weight > 0) {
            ++blended;
            if (fabsf(q.second - q.x - 64) > .001f || q.weight > 1)
              return 2;
          }
          float value = plane(strip[q.row].data(), pitch, 1, q, false);
          float expected = 128 + 120 *
                                     (k == 0   ? d.x
                                      : k == 1 ? d.y
                                               : d.z) /
                                     sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
          if (!(fabsf(value - expected) < 1.1f))
            return 1;
        }
    }
  }
  return blended > 1000 ? 0 : 3;
}