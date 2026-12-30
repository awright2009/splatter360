#pragma once
#include "splatter360/gaussian.hpp"
#include "splatter360/motion.hpp"
#include <string>
#include <array>
#include <bit>
#include <map>
namespace s360::gs {
// MAX2 ZXY rates are mapped into the front camera's world-to-view axes.
// Integrate over actual sample intervals. Gaps and long baselines are unsafe.
inline bool predict(Camera &c, const MotionPrior &m, double start,
                    double stop) {
  if (stop <= start || stop - start > 1.1)
    return false;
  auto it = std::upper_bound(m.rates.begin(), m.rates.end(), start,
                             [](double t, const auto &r) { return t < r.t; });
  if (it == m.rates.begin())
    return false;
  --it;
  while (start < stop) {
    if (it + 1 == m.rates.end() || it[1].t - it->t > .01 || it[1].t <= it->t)
      return false;
    double end = std::min(stop, it[1].t);
    V d = {it->xyz[0], it->xyz[1], it->xyz[2]};
    float speed = sqrtf(dot(d, d));
    if (speed > 0) {
      float h = float(end - start) * speed * .5f;
      for (int k = 0; k < 3; ++k) {
        V col = {c.r[0].x, c.r[1].x, c.r[2].x};
        if (k == 1)
          col = {c.r[0].y, c.r[1].y, c.r[2].y};
        if (k == 2)
          col = {c.r[0].z, c.r[1].z, c.r[2].z};
        V v = rotate(cosf(h), d * (sinf(h) / speed), col);
        if (k == 0) {
          c.r[0].x = v.x;
          c.r[1].x = v.y;
          c.r[2].x = v.z;
        }
        if (k == 1) {
          c.r[0].y = v.x;
          c.r[1].y = v.y;
          c.r[2].y = v.z;
        }
        if (k == 2) {
          c.r[0].z = v.x;
          c.r[1].z = v.y;
          c.r[2].z = v.z;
        }
      }
    }
    ++it;
    start = end;
  }
  return true;
}
inline int landmarkError(const View &view, const Camera &c, const State &s) {
  V p = triple(s.p);
  float z = dot(c.r[2], p) + c.t.z;
  if (!(z > .001f))
    return -1;
  float x = (dot(c.r[0], p) + c.t.x) * c.f / z + c.cx;
  float y = (dot(c.r[1], p) + c.t.y) * c.f / z + c.cy;
  if (!(x >= 1 && y >= 1 && x < c.w - 1 && y < c.w - 1))
    return -1;
  int error = 0;
  for (int j = -1; j <= 1; j++)
    for (int k = -1; k <= 1; k++) {
      auto pixel = view.pixels[(int(y) + j) * c.w + int(x) + k];
      if (!pixel.m)
        return -1;
      auto delta = [&](int a, int i) {
        return std::abs(a - int(255 * (.5f + .282094792f * s.p[11 + i]) + .5f));
      };
      error += std::min(180, delta(pixel.r, 0) + delta(pixel.g, 1) +
                                 delta(pixel.b, 2));
    }
  return error;
}
// Test one small common world rotation per capture, preserving all camera
// centers.
template <class Scene> int alignGyro(Scene &scene, const MotionPrior &m) {
  if (m.rates.empty() ||
      !std::is_sorted(m.rates.begin(), m.rates.end(),
                      [](auto &a, auto &b) { return a.t < b.t; }))
    return 0;
  std::map<double, int> fronts;
  std::map<int, std::vector<int>> group;
  for (int i : scene.train) {
    group[scene.capture[i]].push_back(i);
    auto &name = scene.names[i];
    if (name.starts_with("cam0/train-frame-") && name.ends_with(".png") &&
        name.size() > 21 && name.size() <= 39 &&
        name.find_first_not_of("0123456789", 17) == name.size() - 4)
      fronts.emplace(std::stod(name.substr(17)) / 1e6, i);
  }
  int accepted = 0;
  for (auto it = fronts.begin(); it != fronts.end(); ++it) {
    if (it == fronts.begin())
      continue;
    auto prev = std::prev(it);
    auto pred = scene.views[prev->second].cam;
    if (!predict(pred, m, prev->first, it->first))
      continue;
    int id = it->second;
    auto &v = scene.views[id];
    V d{};
    float agreement = 0;
    for (int k = 0; k < 3; k++) {
      d = d + cross(v.cam.r[k], pred.r[k]) * .5f;
      agreement += dot(v.cam.r[k], pred.r[k]);
    }
    float a = sqrtf(dot(d, d));
    if (!(agreement > 2.99f && a > .00001f))
      continue;
    float half = std::min(.0015f, .1f * a);
    auto proposal = [&](Camera c) {
      for (auto &row : c.r)
        row = rotate(cosf(half), d * (sinf(half) / a), row);
      return c;
    };
    auto candidate = proposal(v.cam);
    int count[2]{}, old[2]{}, next[2]{};
    size_t stride =
        std::max<size_t>(1, (scene.s.size() - scene.background) / 12000);
    for (size_t j = scene.background; j < scene.s.size(); j += stride) {
      auto &s = scene.s[j];
      int e = landmarkError(v, v.cam, s), f = landmarkError(v, candidate, s);
      if (e < 0 || f < 0)
        continue;
      int k = ((j - scene.background) / stride) % 2;
      ++count[k];
      old[k] += e;
      next[k] += f;
    }
    if (count[0] < 32 || count[1] < 32 || next[0] >= .99 * old[0] ||
        next[1] >= .99 * old[1])
      continue;
    for (int i : group[scene.capture[id]]) {
      auto &cam = scene.views[i].cam;
      cam = proposal(cam);
      scene.identity += "capture" + std::to_string(i) + ":";
      for (auto row : cam.r)
        for (float x : {row.x, row.y, row.z})
          scene.identity += std::to_string(std::bit_cast<uint32_t>(x)) + ";";
    }
    ++accepted;
  }
  return accepted;
}
} // namespace s360::gs
