#include "splatter360/gaussian.hpp"
#include <algorithm>
#include <atomic>
#include <stdexcept>
namespace s360::gs {
namespace {
void add(float &x, float d) {
  std::atomic_ref<float>(x).fetch_add(d, std::memory_order_relaxed);
}
struct CPU : Engine {
  const std::vector<View> &views;
  int threads;
  std::vector<State> s;
  CPU(const std::vector<View> &v, int t) : views(v), threads(t) {}
  void load(const std::vector<State> &in) override { s = in; }
  void save(std::vector<State> &out) override { out = s; }
  void draw(int idx, Params a, std::vector<V> *render) override {
    auto &v = views[idx];
    Camera c = v.cam;
    int w = c.w, n = (w + 15) / 16;
    std::vector<V> image(w * w), loss(w * w);
    std::vector<float> depth(w * w), derivative(w * w);
    std::vector<Screen> scr(a.n), grad(a.n);
    std::vector<std::vector<int>> tiles(n * n);
    std::vector<Box> box(a.n);
    uint64_t pairs = 0;
    for (int i = 0; i < a.n; i++) {
      auto b = box[i] = project(c, s[i].p, a.bands, scr[i], a.enhanced);
      pairs += b.count();
      if (pairs > 16000000)
        throw std::runtime_error("Tile budget exceeded");
      for (int y = b.t; y < b.b; y++)
        for (int x = b.l; x < b.r; x++)
          tiles[y * n + x].push_back(i);
    }
    peakPairs = std::max(peakPairs, pairs);
    for (int pass = 0; pass < 2; pass++) {
#pragma omp parallel for num_threads(threads) schedule(dynamic, 4)
      for (int j = 0; j < n * n; j++) {
        auto &list = tiles[j];
        if (!pass)
          std::stable_sort(list.begin(), list.end(),
                           [&](int l, int r) { return box[l].z < box[r].z; });
        for (int y = j / n * 16; y < std::min(w, j / n * 16 + 16); y++)
          for (int x = j % n * 16; x < std::min(w, j % n * 16 + 16); x++) {
            int i = y * w + x;
            Ray ray;
            for (int id : list) {
              Screen g{};
              if (!pass)
                ray.hit<false>(scr[id], x + .5f, y + .5f, {}, {}, g);
              else if (ray.hit<true>(scr[id], x + .5f, y + .5f, image[i],
                                     loss[i], g, depth[i], derivative[i])) {
                auto &o = grad[id];
                add(o.x, g.x);
                add(o.y, g.y);
                add(o.a, g.a);
                add(o.b, g.b);
                add(o.c, g.c);
                add(o.alpha, g.alpha);
                add(o.inverse, g.inverse);
                add(o.mass, g.mass);
                add(o.color.x, g.color.x);
                add(o.color.y, g.color.y);
                add(o.color.z, g.color.z);
              }
              if (ray.T <= .0001f)
                break;
            }
            if (!pass)
              image[i] = ray.rgb, depth[i] = ray.depth;
          }
      }
      if (render) {
        *render = std::move(image);
        return;
      }
      if (pass)
        break;
      int valid = 0;
      for (auto p : v.pixels)
        valid += bool(p.m);
      float inv = a.confidence / (3 * std::max(1, valid));
      if (!v.depth.empty())
        for (int i = 0; i < w * w; i++)
          if (v.pixels[i].m)
            derivative[i] = depthGradient(depth[i], v.depth.data(), i % w,
                                          i / w, w, 3 * inv * a.depthWeight);
      auto p = v.pixels.data();
      if (a.fitExposure) {
        fitted = a.exposure;
        for (int h = 0; h < 3; h++)
          fitChannel(fitted, h, sampleChannel(image.data(), p, w * w, h, 0, 1));
      }
      if (a.gaussian) {
        int size = w * w;
        std::vector<Moments> rows(size);
        std::vector<V> center(size), horizontal(size);
        for (int h = 0; h < 3; h++) {
#pragma omp parallel num_threads(threads)
          {
#pragma omp for
            for (int i = 0; i < size; ++i)
              rows[i] = rowStats(i, w, p, image.data(), h, a.exposure);
#pragma omp for
            for (int i = 0; i < size; ++i)
              center[i] = columnStats(i, w, p, rows.data());
#pragma omp for
            for (int i = 0; i < size; ++i)
              horizontal[i] = filter(i, w, center.data(), false);
#pragma omp for
            for (int i = 0; i < size; ++i)
              photoGrad(i, w, p, image.data(), loss.data(), horizontal.data(),
                        h, a.exposure, inv);
          }
        }
        continue;
      }
      int blocks = (w + 7) / 8;
#pragma omp parallel for num_threads(threads)
      for (int b = 0; b < blocks * blocks; b++) {
        Moments m[3];
        for (int k = 0; k < 2; k++)
          for (int j = 0; j < 64; j++) {
            int x = b % blocks * 8 + j % 8, y = b / blocks * 8 + j / 8,
                i = y * w + x;
            if (x >= w || y >= w || !v.pixels[i].m)
              continue;
            float d[3];
            for (int h = 0; h < 3; h++) {
              float u = predicted(image[i], a.exposure, h),
                    t = channel(v.pixels[i], h);
              if (!k)
                m[h].add(u, t);
              else
                d[h] = inv * a.exposure.gain[h] * m[h].derivative(u, t);
            }
            if (k)
              loss[i] = {d[0], d[1], d[2]};
          }
      }
    }
    for (int i = 0; i < a.n; i++)
      if (box[i].count()) {
        update(s[i], c, grad[i], a, i < a.background, &scr[i]);
        for (int j = 0; j < D; j++)
          if (!std::isfinite(s[i].p[j] + s[i].m[j] + s[i].v[j]))
            throw std::runtime_error("Invalid CPU state");
      }
  }
};
} // namespace
std::unique_ptr<Engine> cpu(const std::vector<View> &v, int threads) {
  return std::make_unique<CPU>(v, threads);
}
} // namespace s360::gs
