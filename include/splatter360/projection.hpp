#pragma once
#include <cmath>
#include <cstdint>
#ifdef __CUDACC__
#define BOTH __host__ __device__
#else
#define BOTH
#endif
namespace s360 {
struct Source {
  const uint8_t *y, *u, *v;
  int sy, su, sv, step;
};
struct Rig {
  int width, height, view;
  float cy, sy, cp, sp, invF;
};
struct Ray {
  float x, y, z;
};
struct UV {
  int row;
  float x, y, second, weight;
};
constexpr float pi = 3.14159265358979323846f;
inline Rig rig(int view, int n, int w) {
  float yaw = (n == 6 && view >= 4) ? 0.f : (view % 4) * pi * .5f;
  float pitch = view < 0    ? 0.f
                : n == 12   ? (view / 4 - 1) * pi * .25f
                : view < 4  ? 0.f
                : view == 4 ? pi * .5f
                            : -pi * .5f;
  return {w,           view < 0 ? w / 2 : w,
          view,        cosf(yaw),
          sinf(yaw),   cosf(pitch),
          sinf(pitch), 2 * tanf(50 * pi / 180) / w};
}
BOTH inline Ray direction(Rig r, int col, int line) {
  if (r.view < 0) {
    float a = ((col + .5f) / r.width - .5f) * 2 * pi,
          b = ((line + .5f) / r.height - .5f) * pi;
    return {sinf(a) * cosf(b), sinf(b), cosf(a) * cosf(b)};
  }
  float x = (col + .5f - .5f * r.width) * r.invF,
        y = (line + .5f - .5f * r.height) * r.invF;
  float z = r.cp + r.sp * y;
  return {x * r.cy + z * r.sy, y * r.cp - r.sp, z * r.cy - x * r.sy};
}
// H24-5888-v2. Measured duplicate bands at 992 and 4896 on both strips.
constexpr int face = 1920, overlap = 64, packed = 3 * face + 2 * overlap;
BOTH inline UV project(Ray d) {
  float x = d.x, y = d.y, z = d.z, ax = fabsf(x), ay = fabsf(y), az = fabsf(z);
  float a, b, major;
  int row, cell;
  if (az >= ax && az >= ay) {
    major = az;
    cell = 1;
    row = z < 0;
    a = row ? -y : x;
    b = row ? -x : y;
  } else if (ax >= ay) {
    major = ax;
    cell = x < 0 ? 0 : 2;
    row = 0;
    a = x < 0 ? z : -z;
    b = y;
  } else {
    major = ay;
    cell = y > 0 ? 0 : 2;
    row = 1;
    a = y > 0 ? -z : z;
    b = -x;
  }
  float u = (.5f + 2 / pi * atanf(a / major)) * face,
        v = (.5f + 2 / pi * atanf(b / major)) * face;
  float base = cell * face + (cell ? overlap : 0) + u - .5f, first = base,
        w = 0;
  if (cell != 1) {
    float t = (u - face * .5f) / overlap + .5f;
    if (t >= 1)
      first += overlap;
    else if (t > 0)
      w = t * t * (3 - 2 * t);
  }
  return {row, first, v - .5f, base + overlap, w};
}
BOTH inline float interp(const uint8_t *p, int stride, int step, int width,
                         int height, float x, float y) {
  x = fminf(fmaxf(x, 0.f), float(width - 1));
  y = fminf(fmaxf(y, 0.f), float(height - 1));
  int i = int(x), j = int(y), dx = i + 1 < width ? step : 0,
      dy = j + 1 < height ? stride : 0;
  p += j * stride + i * step;
  float a = p[0] + (x - i) * (p[dx] - p[0]),
        b = p[dy] + (x - i) * (p[dy + dx] - p[dy]);
  return a + (y - j) * (b - a);
}
BOTH inline float plane(const uint8_t *p, int stride, int step, UV q,
                        bool chroma) {
  float scale = chroma ? .5f : 1.f, y = chroma ? (q.y - .5f) * .5f : q.y;
  int width = chroma ? packed / 2 : packed, height = chroma ? face / 2 : face;
  float a = interp(p, stride, step, width, height, q.x * scale, y);
  if (q.weight == 0)
    return a;
  float b = interp(p, stride, step, width, height, q.second * scale, y);
  return a + q.weight * (b - a);
}
BOTH inline uint8_t byte(float f) {
  return uint8_t(fminf(fmaxf(f + .5f, 0.f), 255.f));
}
BOTH inline void sample(Source a, Source b, Rig r, int x, int y, uint8_t *dst) {
  auto p = project(direction(r, x, y));
  auto s = p.row ? b : a;
  float l = plane(s.y, s.sy, 1, p, false);
  float u = plane(s.u, s.su, s.step, p, true) - 128,
        v = plane(s.v, s.sv, s.step, p, true) - 128;
  dst[0] = byte(l + 1.5748f * v);
  dst[1] = byte(l - .187324f * u - .468124f * v);
  dst[2] = byte(l + 1.8556f * u);
}
#ifdef S360_CUDA
struct GpuRenderer {
  void *state = nullptr;
  GpuRenderer();
  ~GpuRenderer();
  GpuRenderer(const GpuRenderer &) = delete;
  double render(Source, Source, Rig, uint8_t *);
};
#endif
} // namespace s360
#undef BOTH
