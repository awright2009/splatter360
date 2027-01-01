/** @file engine.cpp Browser short-baseline reconstruction and native Gaussian
 * training. */
#include "splatter360/gaussian.hpp"
#include "splatter360/projection.hpp"
#include <Eigen/Dense>
#include <emscripten.h>
#include <algorithm>
#include <random>
#include "colmap/geometry.hpp"
using namespace s360::gs;
using namespace Eigen;
using M = Matrix3d;
using P = Vector3d;
using Q = Vector2d;
using std::vector;
#define API extern "C" EMSCRIPTEN_KEEPALIVE
static vector<View> views;
static vector<State> cloud;
static std::unique_ptr<Engine> engine;
static vector<Pixel> render;
static vector<float> output;
static int w, steps;
static float f;
static Params params;
static int tracked, inliers;
static V vec(P p) { return {float(p.x()), float(p.y()), float(p.z())}; }
static P ray(double x, double y) {
  return {(x - (w - 1) * .5) / f, (y - (w - 1) * .5) / f, 1};
}
static Q pixel(P p) {
  return p.head<2>() * (f / p.z()) + Q::Constant((w - 1) * .5);
}
API Pixel *frame(int size, float degrees) {
  if (size < 128 || size > 768 || views.size() >= 24 || degrees < 15 ||
      degrees > 125)
    return nullptr;
  w = size;
  f = .5 * w / std::tan(degrees * s360::pi / 360);
  views.emplace_back();
  views.back().pixels.resize(w * w);
  return views.back().pixels.data();
}
// Packed MAX2 strips are downsampled by the decoder canvas before resampling.
static vector<Pixel> strips;
API Pixel *strip(int row) {
  strips.resize(2 * 1472 * 480);
  return strips.data() + row * 1472 * 480;
}
API void rectify(float yaw, float pitch) {
  s360::Rig rig{w, w, 0, cosf(yaw), sinf(yaw), cosf(pitch), sinf(pitch), 1 / f};
  auto data = reinterpret_cast<uint8_t *>(strips.data());
  for (int y = 0; y < w; y++)
    for (int x = 0; x < w; x++) {
      auto q = s360::project(s360::direction(rig, x, y));
      auto &p = views.back().pixels[y * w + x];
      for (int k = 0; k < 3; k++) {
        auto sample = [&](float u) {
          return s360::interp(data + q.row * 1472 * 480 * 4 + k, 1472 * 4, 4,
                              1472, 480, (u + .5f) / 4 - .5f,
                              (q.y + .5f) / 4 - .5f);
        };
        reinterpret_cast<uint8_t *>(&p)[k] = std::lround(
            sample(q.x) * (1 - q.weight) + sample(q.second) * q.weight);
      }
      p.m = 255;
    }
}
struct Image {
  int n;
  vector<float> a;
  float at(double x, double y) const {
    int i = int(y) * n + int(x);
    double u = x - int(x), v = y - int(y);
    return (1 - v) * (a[i] * (1 - u) + a[i + 1] * u) +
           v * (a[i + n] * (1 - u) + a[i + n + 1] * u);
  }
  bool inside(Q p, int m = 5) const {
    return p.minCoeff() >= m && p.maxCoeff() < n - m - 1;
  }
};
using Pyramid = vector<Image>;
static Pyramid pyramid(const View &v) {
  Pyramid levels;
  Image im{w, {}};
  for (auto p : v.pixels)
    im.a.push_back((p.r + 2 * p.g + p.b) * .25f);
  levels.push_back(std::move(im));
  while (levels.back().n >= 96) {
    auto &a = levels.back();
    Image b{a.n / 2, {}};
    for (int y = 0; y < b.n; y++)
      for (int x = 0; x < b.n; x++)
        b.a.push_back(a.at(2 * x + .5, 2 * y + .5));
    levels.push_back(std::move(b));
  }
  return levels;
}
// Pyramidal Lucas-Kanade with forward/backward rejection.
static bool flow(const Pyramid &a, const Pyramid &b, Q p, Q &q) {
  Q shift = Q::Zero();
  for (int l = int(a.size()) - 1; l >= 0; l--) {
    Q c = (p.array() + .5) / (1 << l) - .5;
    shift *= 2;
    if (!a[l].inside(c))
      continue;
    for (int k = 0; k < 12; k++) {
      if (!b[l].inside(c + shift))
        return false;
      double xx = 0, xy = 0, yy = 0, xr = 0, yr = 0, e = 0;
      for (int y = -3; y <= 3; y++)
        for (int x = -3; x <= 3; x++) {
          double u = c.x() + x, v = c.y() + y;
          double dx = (a[l].at(u + 1, v) - a[l].at(u - 1, v)) * .5;
          double dy = (a[l].at(u, v + 1) - a[l].at(u, v - 1)) * .5;
          double r = a[l].at(u, v) - b[l].at(u + shift.x(), v + shift.y());
          xx += dx * dx;
          xy += dx * dy;
          yy += dy * dy;
          xr += dx * r;
          yr += dy * r;
          e += std::abs(r);
        }
      double det = xx * yy - xy * xy;
      if (det < 100 || det < 3 * (xx + yy))
        return false;
      Q d((yy * xr - xy * yr) / det, (xx * yr - xy * xr) / det);
      shift += d;
      if (!l && (k == 11 || d.norm() < .04) && e > 49 * 12)
        return false;
      if (d.norm() < .04)
        break;
    }
  }
  q = p + shift;
  return b.front().inside(q);
}
struct Pair {
  P a, b;
};
static vector<Pair> tracks(const Pyramid &a, const Pyramid &b) {
  vector<Pair> matches;
  for (int y = 8; y < w - 8; y += std::max(5, w / 55))
    for (int x = 8; x < w - 8; x += std::max(5, w / 55)) {
      Q p(x, y), q, r;
      if (flow(a, b, p, q) && flow(b, a, q, r) && (r - p).norm() < .85)
        matches.push_back({ray(x, y), ray(q.x(), q.y())});
    }
  return matches;
}
static M fit(const vector<Pair> &m, const vector<int> &ids) {
  vector<P> a, b;
  for (int i : ids) {
    a.push_back(m[i].a);
    b.push_back(m[i].b);
  }
  vector<M> models;
  colmap::EstimateEightPoint(a, b, &models);
  // Score the calibrated pose constraint, including equal nonzero singular
  // values.
  JacobiSVD<M> svd(models.at(0), ComputeFullU | ComputeFullV);
  return svd.matrixU().leftCols<2>() * svd.matrixV().leftCols<2>().transpose();
}
static vector<int> consensus(const vector<Pair> &m, M E) {
  vector<int> ids;
  for (int i = 0; i < (int)m.size(); i++) {
    auto &p = m[i];
    if (colmap::ComputeSquaredSampsonError(p.a, p.b, E) * f * f < 1.44)
      ids.push_back(i);
  }
  return ids;
}
static double depth(P a, P b, M R, P t) {
  P u = (R * a).cross(b);
  if (u.norm() < 1.5 / f)
    return 0;
  double z = -u.dot(t.cross(b)) / u.squaredNorm();
  P proj = R * a * z + t;
  if (z <= 0 || proj.z() < .01 || (pixel(proj) - pixel(b)).norm() > 2.4)
    return 0;
  return z;
}
struct Pose {
  M R;
  P t;
};
static bool solvePose(const vector<Pair> &m, Pose &best,
                      vector<double> &depths) {
  tracked = m.size();
  if (tracked < 24)
    return false;
  std::mt19937 rng(778);
  M winner;
  vector<int> ids;
  for (int k = 0; k < 700; k++) {
    vector<int> sample;
    while (sample.size() < 8) {
      int i = rng() % m.size();
      if (std::find(sample.begin(), sample.end(), i) == sample.end())
        sample.push_back(i);
    }
    M trial = fit(m, sample);
    auto ok = consensus(m, trial);
    if (ok.size() > ids.size()) {
      ids.swap(ok);
      winner = trial;
    }
    if (k > 60 && ids.size() > .88 * m.size())
      break;
  }
  if (ids.size() < std::max<size_t>(22, m.size() / 3))
    return false;
  M E = fit(m, ids);
  auto better = consensus(m, E);
  if (better.size() >= ids.size())
    ids = better;
  else
    E = winner;
  M R1, R2;
  P direction;
  colmap::DecomposeEssentialMatrix(E, &R1, &R2, &direction);
  for (int k = 0; k < 4; k++) {
    M R = k & 1 ? R1 : R2;
    P t = direction * (k & 2 ? -1 : 1);
    vector<double> z;
    for (int i : ids) {
      double d = depth(m[i].a, m[i].b, R, t);
      if (d > 0)
        z.push_back(d);
    }
    if (z.size() > depths.size()) {
      depths = z;
      best = {R, t};
    }
  }
  inliers = depths.size();
  if (inliers < 18 || inliers < .55 * ids.size())
    return false;
  std::sort(depths.begin(), depths.end());
  return depths[depths.size() / 2] < f / 2;
}
#include "sparse.hpp"
static void camera(View &v, Pose p) {
  float c = (w - 1) * .5f;
  v.cam = {{vec(p.R.row(0)), vec(p.R.row(1)), vec(p.R.row(2))},
           vec(p.t),
           f,
           c,
           c,
           w};
}
// Sweep inverse depth in the first camera using three-view photometric cost.
static vector<float> gpu, depthMap;
static void addSeed(const P &point, int x, int y, int spacing) {
  double z = point.z();
  State s{};
  auto px = views.front().pixels[y * w + x];
  s.p[0] = point.x();
  s.p[1] = point.y();
  s.p[2] = z;
  s.p[3] = s.p[4] = s.p[5] = std::log(.76 * spacing * z / f);
  s.p[6] = 1;
  s.p[10] = .5;
  s.p[11] = (px.r / 255.f - .5f) / .28209479f;
  s.p[12] = (px.g / 255.f - .5f) / .28209479f;
  s.p[13] = (px.b / 255.f - .5f) / .28209479f;
  cloud.push_back(s);
}
static void seed(const vector<Pose> &poses, const vector<Image> &imgs,
                 double nearZ, double farZ, int spacing) {
  // Anchor the dense lattice with one refined landmark per occupied cell.
  vector<bool> occupied(w * w);
  for (const auto &X : sparseSeeds) {
    Q p = pixel(X);
    int x = std::lround(p.x()), y = std::lround(p.y());
    if (x < 0 || y < 0 || x >= w || y >= w)
      continue;
    int cx = 3 + int(std::lround((x - 3.) / spacing)) * spacing;
    int cy = 3 + int(std::lround((y - 3.) / spacing)) * spacing;
    if (cx < 0 || cy < 0 || cx >= w || cy >= w || occupied[cy * w + cx])
      continue;
    occupied[cy * w + cx] = true;
    addSeed(X, x, y, spacing);
  }
  auto &a = imgs[0];
  for (int y = 3; y < w - 3; y += spacing)
    for (int x = 3; x < w - 3; x += spacing) {
      if (occupied[y * w + x])
        continue;
      P d = ray(x, y);
      double best = 1e9, z = 0;
      if (!depthMap.empty()) {
        z = depthMap[y * w + x];
        if (!(z >= nearZ * .999 && z <= farZ * 1.001))
          continue;
        best = 0;
      } else
        for (int k = 0; k < 64; k++) {
          double inv = 1 / farZ + (1 / nearZ - 1 / farZ) * k / 63.;
          double err = 0;
          for (int i : {int(poses.size() / 2), int(poses.size() - 1)}) {
            P h = poses[i].R * d + poses[i].t * inv;
            if (h.z() <= 0 || !a.inside(pixel(h), 3)) {
              err += 5000;
              continue;
            }
            Q q = pixel(h);
            for (int j = -1; j <= 1; j++)
              for (int l = -1; l <= 1; l++)
                err += std::abs(a.a[(y + j) * w + x + l] -
                                imgs[i].at(q.x() + l, q.y() + j));
          }
          if (err < best) {
            best = err;
            z = 1 / inv;
          }
        }
      if (best > 18 * 24)
        continue;
      addSeed(d * z, x, y, spacing);
    }
}
API int countTracks() { return tracked; }
API int countInliers() { return inliers; }
static vector<Pose> path;
static vector<Image> imgs;
static float nearZ, farZ;
API int prepare() {
  if (views.size() < 3)
    return -1;
  auto a = pyramid(views.front()), b = pyramid(views.back());
  auto m = match(sift(a[0]), sift(b[0]));
  numSift = m.size();
  auto flowPairs = tracks(a, b);
  m.insert(m.end(), flowPairs.begin(), flowPairs.end());
  Pose p;
  vector<double> z;
  if (!solvePose(m, p, z))
    return -2;
  double scale = 3 / z[z.size() / 2];
  p.t *= scale;
  for (int i = 0; i < (int)views.size(); i++) {
    double t = double(i) / (views.size() - 1);
    Pose pose{
        Quaterniond::Identity().slerp(t, Quaterniond(p.R)).toRotationMatrix(),
        p.t * t};
    path.push_back(pose);

    imgs.push_back(pyramid(views[i])[0]);
  }
  if (!refine(m, path))
    return -4;
  for (size_t i = 0; i < path.size(); i++)
    camera(views[i], path[i]);
  nearZ = std::max(.25, z[z.size() / 20] * scale * .65);
  farZ = std::min(80., z[z.size() * 19 / 20] * scale * 1.6);
  return 1;
}
// Layout shared with depth.js: camera parameters, two row-major 3x4 transforms,
// three planes.
API float *gpuInput() {
  gpu = {float(w), f, nearZ, farZ};
  for (int i : {int(path.size() / 2), int(path.size() - 1)}) {
    auto &p = path[i];
    for (int j = 0; j < 3; j++)
      gpu.insert(gpu.end(), {float(p.R(j, 0)), float(p.R(j, 1)),
                             float(p.R(j, 2)), float(p.t[j])});
  }
  for (int i : {0, int(path.size() / 2), int(path.size() - 1)})
    gpu.insert(gpu.end(), imgs[i].a.begin(), imgs[i].a.end());
  return gpu.data();
}
API float *gpuOutput() {
  depthMap.resize(w * w);
  return depthMap.data();
}
API int initialize(int spacing) {
  seed(path, imgs, nearZ, farZ, spacing);
  if (cloud.size() < 100)
    return -3;
  engine = cpu(views, 1);
  engine->load(cloud);
  params = {int(cloud.size()), 0, 1, .0015f};
  params.enhanced = true;
  return cloud.size();
}
API int train(int n) {
  try {
    for (int k = 0; k < n; k++) {
      params.view = steps % views.size();
      params.step = ++steps;
      engine->draw(params.view, params, nullptr);
    }
    return steps;
  } catch (...) {
    return -1;
  }
}
API Pixel *preview(int idx) {
  vector<V> image;
  engine->draw(idx, params, &image);
  render.resize(w * w);
  auto byte = [](float a) { return uint8_t(limit(a * 255, 0, 255)); };
  for (int i = 0; i < w * w; i++)
    render[i] = {byte(image[i].x), byte(image[i].y), byte(image[i].z), 255};
  return render.data();
}
API float *exportData() {
  engine->save(cloud);
  output.clear();
  for (auto &s : cloud) {
    auto p = s.p;
    output.insert(output.end(),
                  {p[0], p[1], p[2], 0, 0, 0, p[11], p[12], p[13], p[10], p[3],
                   p[4], p[5], p[6], p[7], p[8], p[9]});
  }
  return output.data();
}
