#pragma once
#include "gaussian.hpp"
#include <algorithm>
#include <array>

namespace s360::gs {
// Sparse training-only inverse depth. Each occupied cell is a COLMAP
// sample checked against pixels from separated optical centers.
struct Geometry {
  static constexpr int side = 96;
  struct Map {
    const View *view;
    V center;
    std::vector<V> normals;
    std::vector<unsigned char> labels;
    std::array<float, side * side> inverse{};
    // Back-project neighboring samples with the same pinhole intrinsics
    // used for training. A depth discontinuity must not bridge two surfaces.
    int addDepth(const std::vector<float> &depth) {
      constexpr int width = 384;
      const auto &c = view->cam;
      std::vector<float> ratios;
      for (int i = 0; i < side * side; i++) {
        float d = depth[(i / side * 4 + 2) * width + i % side * 4 + 2];
        if (inverse[i] > 0 && d > .1f && d < 78)
          ratios.push_back(d * inverse[i]);
      }
      if (ratios.size() < 8)
        return 0;
      auto middle = ratios.begin() + ratios.size() / 2;
      std::nth_element(ratios.begin(), middle, ratios.end());
      float scale = *middle;
      int agree = 0;
      for (float r : ratios)
        if (fabsf(r / scale - 1) < .3f)
          ++agree;
      if (agree * 2 < int(ratios.size()) || !(scale > 0))
        return 0;
      normals.resize(side * side);
      int valid = 0;
      for (int i = 0; i < side * side; i++) {
        int x = i % side * 4 + 2, y = i / side * 4 + 2;
        float z = depth[y * width + x];
        if (!(z > .1f && z < 78))
          continue;
        bool ok = true;
        auto unproject = [&](int u, int v) {
          float d = depth[v * width + u];
          float px = (u + .5f) * c.w / width, py = (v + .5f) * c.w / width;
          if (fabsf(d / z - 1) > .08f ||
              !view->pixels[int(py) * c.w + int(px)].m)
            ok = false;
          return (c.r[0] * ((px - c.cx) / c.f) + c.r[1] * ((py - c.cy) / c.f) +
                  c.r[2]) *
                 d;
        };
        V dx = unproject(x + 1, y) - unproject(x - 1, y);
        V dy = unproject(x, y + 1) - unproject(x, y - 1);
        V n = cross(dy, dx);
        float n2 = dot(n, n);
        if (!ok || !(n2 > 1e-16f))
          continue;
        if (inverse[i] > 0 && fabsf(inverse[i] * z / scale - 1) > .2f)
          continue;
        normals[i] = n * (1 / sqrtf(n2));
        if (!inverse[i])
          inverse[i] = scale / z;
        ++valid;
      }
      return valid;
    }
    bool project(V p, int &cell, float &z, Pixel &color,
                 int *pixel = nullptr) const {
      const auto &c = view->cam;
      z = dot(c.r[2], p) + c.t.z;
      if (!(z > .01f))
        return false;
      float x = c.cx + c.f * (dot(c.r[0], p) + c.t.x) / z;
      float y = c.cy + c.f * (dot(c.r[1], p) + c.t.y) / z;
      if (!(x >= 0 && y >= 0 && x < c.w && y < c.w))
        return false;
      color = view->pixels[int(y) * c.w + int(x)];
      if (pixel)
        *pixel = std::min(383, int(y * 384 / c.w)) * 384 +
                 std::min(383, int(x * 384 / c.w));
      cell = std::min(side - 1, int(y * side / c.w)) * side +
             std::min(side - 1, int(x * side / c.w));
      return color.m != 0;
    }
  };
  std::vector<Map> maps;
  int anchors = 0, metricMaps = 0, metricCells = 0;
  // Orient the consensus toward observing cameras. Do not synthesize a
  // normal for a sky splat or combine opposing sides of a thin object.
  V normal(V x) const {
    V sum{};
    float best = 0;
    V ref{};
    for (const auto &map : maps) {
      if (map.normals.empty())
        continue;
      Pixel rgb;
      int i;
      float z;
      if (!map.project(x, i, z, rgb))
        continue;
      V n = map.normals[i];
      float dz = fabsf(1 - z * map.inverse[i]);
      if (dz > .2f || dot(n, n) < .5f)
        continue;
      V d = map.center - x;
      float cosine = dot(n, d) / sqrtf(std::max(1e-12f, dot(d, d)));
      float weight = cosine * (1 - 5 * dz);
      if (weight <= 0)
        continue;
      if (weight > best) {
        if (dot(ref, n) < .5f)
          sum = {};
        ref = n;
        best = weight;
      }
      if (dot(ref, n) >= .5f)
        sum = sum + n * weight;
    }
    float l2 = dot(sum, sum);
    return l2 > 1e-10f ? sum * (1 / sqrtf(l2)) : V{};
  }
  uint64_t corrections = 0, rejected = 0, shrunk = 0;
  static float residual(Pixel pixel, const float *p) {
    auto diff = [&](int j, int channel) {
      return fabsf(channel / 255.f -
                   limit(.5f + .282094792f * p[11 + j], 0, 1));
    };
    return (diff(0, pixel.r) + diff(1, pixel.g) + diff(2, pixel.b)) / 3;
  }
  // Require a majority among visible samples, from two distinct camera
  // centers. Overlapping faces at one timestamp contribute a single vote.
  unsigned classify(V x) const {
    std::array<unsigned, 256> votes{};
    V last{};
    unsigned best = 0, total = 0;
    for (const auto &map : maps) {
      if (map.labels.empty() || map.normals.empty())
        continue;
      V separation = map.center - last;
      if (total && dot(separation, separation) < 1.e-6f)
        continue;
      Pixel rgb;
      int cell, pixel;
      float z;
      if (!map.project(x, cell, z, rgb, &pixel) ||
          fabsf(1 - z * map.inverse[cell]) > .18f)
        continue;
      last = map.center;
      ++total;
      unsigned id = map.labels[pixel];
      if (++votes[id] > votes[best])
        best = id;
    }
    return votes[best] >= 2 && votes[best] * 2 > total ? best : 0;
  }
  void build(const std::vector<View> &views, const std::vector<State> &seeds,
             int fixed) {
    maps.clear();
    anchors = 0;
    std::vector<const View *> training;
    for (const auto &v : views)
      if (!v.eval)
        training.push_back(&v);
    // Bound memory and sample contiguous sets of six rig faces.
    size_t groups = (training.size() + 5) / 6,
           count = std::min<size_t>(24, groups);
    maps.reserve(6 * count);
    for (size_t i = 0; i < count; ++i) {
      size_t first = 6 * (count == 1 ? 0 : i * (groups - 1) / (count - 1));
      for (size_t j = first; j < std::min(first + 6, training.size()); ++j) {
        auto &c = training[j]->cam;
        maps.push_back(
            {training[j],
             (c.r[0] * c.t.x + c.r[1] * c.t.y + c.r[2] * c.t.z) * -1});
      }
    }
    struct Hit {
      Map *map;
      int cell;
      float depth;
    };
    std::vector<Hit> hits;
    for (size_t i = fixed; i < seeds.size(); ++i) {
      const auto *p = seeds[i].p;
      V x = triple(p), ray{};
      hits.clear();
      bool baseline = false;
      for (auto &map : maps) {
        int cell;
        float z;
        Pixel rgb;
        if (!map.project(x, cell, z, rgb) || residual(rgb, p) > .12f)
          continue;
        V r = x - map.center;
        r = r * (1 / sqrtf(std::max(1e-12f, dot(r, r))));
        if (hits.empty())
          ray = r;
        else if (dot(ray, r) < .9998f)
          baseline = true;
        hits.push_back({&map, cell, z});
      }
      if (!baseline)
        continue;
      ++anchors;
      for (auto h : hits) {
        float &d = h.map->inverse[h.cell];
        d = std::max(d, 1 / h.depth);
      }
    }
  }
  // Proximal step on relative inverse-depth error at density-control
  // intervals. Occluded samples and unobserved cells supply no evidence.
  void apply(std::vector<State> &s, int fixed, int threads, bool prune) {
    if (!anchors)
      return;
    int moved = 0, dropped = 0, clipped = 0;
#pragma omp parallel for num_threads(threads)                                  \
    reduction(+ : moved, dropped, clipped)
    for (int i = fixed; i < int(s.size()); ++i) {
      auto &a = s[i];
      V x = triple(a.p), delta{}, first{}, badRay{};
      int good = 0, bad = 0;
      bool supported = false, conflict = false;
      float maxRatio = 0, scale = expf(std::max({a.p[3], a.p[4], a.p[5]}));
      for (const auto &map : maps) {
        int cell;
        float z;
        Pixel rgb;
        if (!map.project(x, cell, z, rgb))
          continue;
        float inv = map.inverse[cell];
        if (!inv || z * inv > 1.12f)
          continue;
        V r = x - map.center;
        r = r * (1 / sqrtf(std::max(1e-12f, dot(r, r))));
        float e = 1 / (inv * z) - 1, color = residual(rgb, a.p);
        if (fabsf(e) < .12f && color < .18f) {
          if (!good++)
            first = r;
          else if (dot(first, r) < .9998f)
            supported = true;
          delta = delta + map.view->cam.r[2] * (z * limit(e, -.03f, .03f));
        } else if (e > .25f && color > .18f) {
          if (!bad++)
            badRay = r;
          else if (dot(badRay, r) < .9998f)
            conflict = true;
          maxRatio = std::max(maxRatio, 3 * scale * map.view->cam.f /
                                            (z * map.view->cam.w));
        }
      }
      if (supported) {
        put(a.p, x + delta * (.08f / good));
        ++moved;
      } else if (prune && !good && conflict && bad >= 3) {
        if (maxRatio > .09f || a.p[10] < -2.95f) {
          a.p[10] = -12; // removed by the ordinary prune before splitting
          ++dropped;
        } else if (maxRatio > .045f) {
          float reduce = logf(.045f / maxRatio);
          for (int j = 3; j < 6; ++j) {
            a.p[j] += reduce;
            a.m[j] = a.v[j] = 0;
          }
          ++clipped;
        }
      }
    }
    corrections += moved;
    rejected += dropped;
    shrunk += clipped;
  }
};
} // namespace s360::gs
