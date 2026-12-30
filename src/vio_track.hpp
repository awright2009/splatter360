#pragma once
#include "splatter360/gaussian.hpp"
#include "splatter360/vio.hpp"
namespace s360::vio {
// Reacquire a mapped feature near its predicted pixel with normalized
// correlation. Use the same pixel spacing in both views, even at 4K.
struct Patch {
  float a[49];
  bool extract(const gs::View &im, int x, int y, int stride) {
    int w = im.cam.w;
    if (x < 3 * stride || y < 3 * stride || x >= w - 3 * stride ||
        y >= w - 3 * stride)
      return false;
    float sum = 0;
    int k = 0;
    for (int j = -3; j <= 3; j++)
      for (int i = -3; i <= 3; i++) {
        auto p = im.pixels[(y + j * stride) * w + x + i * stride];
        if (p.m < 250)
          return false;
        a[k] = (p.r + 2 * p.g + p.b) * .25f;
        sum += a[k++];
      }
    float norm = 0;
    for (auto &v : a) {
      v -= sum / 49;
      norm += v * v;
    }
    if (norm < 49 * 25)
      return false;
    float inv = 1 / std::sqrt(norm);
    for (auto &v : a)
      v *= inv;
    return true;
  }
  float score(const Patch &p) const {
    return std::inner_product(a, a + 49, p.a, 0.f);
  }
};
struct Match {
  int x = 0, y = 0;
  float score = -2;
};
inline Match search(const Patch &pattern, const gs::View &im, int x, int y,
                    int stride, int radius) {
  if (radius < 1 || radius > 7)
    return {};
  Match best;
  float other = -2;
  std::array<Match, 225> candidates{};
  int n = 0;
  for (int j = -radius; j <= radius; j++)
    for (int i = -radius; i <= radius; i++) {
      Patch q;
      Match c{x + i * stride, y + j * stride};
      if (!q.extract(im, c.x, c.y, stride))
        continue;
      c.score = pattern.score(q);
      candidates[n++] = c;
      if (c.score > best.score)
        best = c;
    }
  for (int k = 0; k < n; k++) {
    auto c = candidates[k];
    if (std::abs(c.x - best.x) > stride || std::abs(c.y - best.y) > stride)
      other = std::max(other, c.score);
  }
  if (best.score < .86f || other > best.score - .055f)
    return {};
  return best;
}
// Both directions must return to the same feature. Recovered tracks never
// serve as sources for another search or enter the validation set.
inline bool recover(const gs::View &from, const gs::View &to,
                    const Observation &o, Frame &dest, Q face) {
  int step = std::max(1, to.cam.w / 384);
  Vec z = face * dest.initial.R.inv() * (o.point - dest.initial.p);
  if (z.z <= 0)
    return false;
  double px = z.x / z.z * to.cam.f + to.cam.cx,
         py = z.y / z.z * to.cam.f + to.cam.cy;
  if (!(px >= 0 && px < to.cam.w && py >= 0 && py < to.cam.w))
    return false;
  double sx = o.u * from.cam.f + from.cam.cx,
         sy = o.v * from.cam.f + from.cam.cy;
  if (!(sx >= 0 && sx < from.cam.w && sy >= 0 && sy < from.cam.w))
    return false;
  int x = int(sx), y = int(sy);
  Patch patch;
  if (!patch.extract(from, x, y, step))
    return false;
  auto f = search(patch, to, int(px), int(py), step, 7);
  if (f.score < 0 || !patch.extract(to, f.x, f.y, step))
    return false;
  auto b = search(patch, from, x, y, step, 4);
  if (b.score < 0 || b.x != x || b.y != y)
    return false;
  dest.obs.push_back({o.point, face, (f.x + .5 - to.cam.cx) / to.cam.f,
                      (f.y + .5 - to.cam.cy) / to.cam.f, o.f, false, o.cam});
  return true;
}
} // namespace s360::vio
