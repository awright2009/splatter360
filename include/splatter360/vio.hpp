#pragma once
#include "splatter360/motion.hpp"
#include <stdexcept>
#include <numeric>
#include <string>
namespace s360::vio {
// All inertial quantities are SI. Map positions stay in COLMAP units.
// R rotates front-camera coordinates into the reconstruction frame.
struct Vec {
  double x = 0, y = 0, z = 0;
  double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
  Vec operator+(Vec v) const { return {x + v.x, y + v.y, z + v.z}; }
  Vec operator-(Vec v) const { return {x - v.x, y - v.y, z - v.z}; }
  Vec operator*(double s) const { return {x * s, y * s, z * s}; }
  double dot(Vec b) const { return x * b.x + y * b.y + z * b.z; }
  Vec cross(Vec b) const {
    return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x};
  }
  double norm() const { return std::sqrt(dot(*this)); }
};
inline Vec axis(int j) {
  return {double(j == 0), double(j == 1), double(j == 2)};
}
struct Q {
  double w = 1;
  Vec v{};
  Q inv() const { return {w, v * (-1)}; }
  Q operator*(Q b) const {
    return {w * b.w - v.dot(b.v), v * b.w + b.v * w + v.cross(b.v)};
  }
  Vec operator*(Vec p) const { return p + v.cross(p * w + v.cross(p)) * 2; }
  Vec log() const {
    double n = v.norm();
    return v * ((w < 0 ? -2 : 2) *
                (n < 1e-12 ? 1 : std::atan2(n, std::abs(w)) / n));
  }
};
inline Q expR(Vec d) {
  double a = d.norm();
  return {std::cos(.5 * a), d * (a < 1e-12 ? .5 : std::sin(.5 * a) / a)};
}
struct State {
  Q R;
  Vec p, v, bg, ba;
  void step(int i, double amount) {
    Vec d = axis(i % 3) * amount;
    if (i < 3)
      R = expR(d) * R;
    else if (i < 6)
      p = p + d;
    else if (i < 9)
      v = v + d;
    else if (i < 12)
      bg = bg + d;
    else
      ba = ba + d;
  }
};
struct World {
  Vec gravity;
  double scale = 1;
  void step(int i, double amount) {
    if (i == 3)
      scale *= std::exp(amount);
    else
      gravity = gravity + axis(i) * amount;
  }
};
struct Observation {
  Vec point;
  Q face; // Front camera to virtual pinhole
  double u, v, f;
  bool check;
  int cam = 0;
};
struct Frame {
  double t;
  State initial;
  std::vector<Observation> obs;
};
struct Sample {
  double dt;
  Vec gyro, acc;
};
struct Delta {
  Q R;
  Vec p, v;
  double dt = 0;
};
// Preintegrate specific force at the midpoint of each gyro interval.
inline Delta integrate(const std::vector<Sample> &data, Vec bg = {},
                       Vec ba = {}) {
  Delta d;
  for (auto &s : data) {
    auto half = expR((s.gyro - bg) * (.5 * s.dt));
    auto dv = (d.R * half) * (s.acc - ba) * s.dt;
    d.p = d.p + (d.v + dv * .5) * s.dt;
    d.v = d.v + dv;
    d.R = d.R * (half * half);
    d.dt += s.dt;
  }
  return d;
}
using Rates = std::vector<MotionPrior::Rate>;
inline Vec sample(const Rates &v, double time, double gap) {
  auto it = std::lower_bound(v.begin(), v.end(), time,
                             [](auto &r, double t) { return r.t < t; });
  if (it == v.end() || it == v.begin()) {
    if (it == v.end())
      --it;
    if (std::abs(time - it->t) > .025)
      throw std::runtime_error("IMU does not cover rig timestamps");
    return {it->xyz[0], it->xyz[1], it->xyz[2]};
  }
  auto &a = it[-1], &b = *it;
  if (b.t - a.t > gap)
    throw std::runtime_error("IMU packet gap");
  auto f = [&](int i) {
    return a.xyz[i] + (b.xyz[i] - a.xyz[i]) * (time - a.t) / (b.t - a.t);
  };
  return {f(0), f(1), f(2)};
}
inline std::vector<Sample> interval(const MotionPrior &m, double t,
                                    double stop) {
  if (!(stop > t && stop - t < 1.51))
    throw std::runtime_error("Unsupported visual interval");
  std::vector<Sample> data;
  auto it = std::upper_bound(m.rates.begin(), m.rates.end(), t,
                             [](double t, auto &r) { return t < r.t; });
  while (t < stop) {
    double end = it == m.rates.end() ? stop : std::min(stop, it->t);
    double mid = (t + end) * .5;
    data.push_back({end - t, sample(m.rates, mid, .008) * (-1),
                    sample(m.accel, mid, .02) * (-1)});
    t = end;
    if (it != m.rates.end())
      ++it;
  }
  return data;
}
// Each observation row touches one or two 15-variable frames and the
// shared gravity + log scale. Eliminate the oldest frame immediately.
// The remaining 19x19 block becomes the prior for the next pair.
constexpr int N = 15, G = 4, B = 2 * N + G;
using Row = std::array<double, B + 1>;
struct System {
  std::array<Row, B> h{};
  void add(const Row &j, double residual, double sigma, int end = B) {
    double weight = 1 / (sigma * sigma);
    for (int a = 0; a < end; a++)
      if (j[a]) {
        double w = weight * j[a];
        for (int b = a; b < end; b++)
          h[a][b] += w * j[b];
        h[a][B] -= w * residual;
      }
  }
  void prior(int k, double residual, double sigma) {
    Row j{};
    j[k] = 1;
    add(j, residual, sigma);
  }
  void eliminate(int first, int end) {
    for (int i = first; i < end; i++) {
      double d = h[i][i] + 1e-9;
      if (!(d > 0 && std::isfinite(d)))
        throw std::runtime_error("Singular VIO system");
      for (int j = i + 1; j <= B; j++)
        h[i][j] /= d;
      for (int j = i + 1; j < B; j++) {
        double a = h[i][j] * d;
        for (int k = j; k <= B; k++)
          h[j][k] -= a * h[i][k];
      }
    }
  }
  void shift() {
    for (int i = 0; i < N; i++) {
      Row row{};
      for (int j = i; j < N; j++)
        row[j] = h[i + N][j + N];
      for (int j = 2 * N; j <= B; j++)
        row[j] = h[i + N][j];
      h[i] = row;
    }
    for (int i = N; i < 2 * N; i++)
      h[i] = {};
  }
};
using Residual = std::array<Vec, 3>;
inline Residual imuError(const State &a, const State &b, const World &w,
                         const Delta &d) {
  return {((a.R * d.R).inv() * b.R).log(),
          (b.p - a.p) * w.scale - (a.v + w.gravity * (.5 * d.dt)) * d.dt -
              a.R * d.p,
          b.v - a.v - w.gravity * d.dt - a.R * d.v};
}
inline void factor(System &sys, const State &a, const State &b, const World &w,
                   const std::vector<Sample> &data) {
  auto d = integrate(data, a.bg, a.ba);
  auto r = imuError(a, b, w, d);
  std::array<Row, 9> rows{};
  constexpr double eps = 1e-6;
  for (int i = 0; i < B; i++) {
    State u = a, v = b;
    World g = w;
    if (i < N)
      u.step(i, eps);
    else if (i < 2 * N)
      v.step(i - N, eps);
    else
      g.step(i - 2 * N, eps);
    auto e =
        imuError(u, v, g, i >= 9 && i < N ? integrate(data, u.bg, u.ba) : d);
    for (int k = 0; k < 9; k++)
      rows[k][i] = (e[k / 3][k % 3] - r[k / 3][k % 3]) / eps;
  }
  double root = std::sqrt(d.dt);
  double sigma[] = {.026 * root, .09 * root * d.dt, .32 * root};
  for (int k = 0; k < 9; k++) {
    double s = sigma[k / 3];
    sys.add(rows[k], r[k / 3][k % 3],
            s * std::sqrt(std::max(1., r[k / 3].norm() / (3 * s))));
  }
  for (int k = 9; k < N; k++) {
    Row row{};
    row[k] = -1;
    row[k + N] = 1;
    sys.add(row, (k < 12 ? b.bg - a.bg : b.ba - a.ba)[k % 3],
            (k < 12 ? .001 : .01) * root);
  }
}
// Analytic pinhole Jacobians for every face of the rigid capture.
// Withhold a stable subset of landmark IDs from the optimizer.
struct Metric {
  double total = 0;
  int count = 0;
  double rms() const { return std::sqrt(total / std::max(1, count)); }
};
inline void visual(const Frame &frame, const State &x, System *sys,
                   Metric *metric) {
  for (auto &o : frame.obs) {
    if (o.check != (metric != nullptr))
      continue;
    Vec d = o.point - x.p;
    Q C = o.face * x.R.inv();
    Vec p = C * d;
    if (!(p.z > 1e-8)) {
      if (metric) {
        metric->count++;
        metric->total += 25;
      }
      continue;
    }
    double u = p.x / p.z, v = p.y / p.z;
    double rx = (u - o.u) * o.f, ry = (v - o.v) * o.f;
    double err = std::hypot(rx, ry);
    if (metric) {
      metric->total += std::min(25., err * err);
      metric->count++;
      continue;
    }
    if (err > 10)
      continue;
    for (int k = 0; k < 2; k++) {
      auto g = C.inv() * ((axis(k) - axis(2) * (k ? v : u)) * (o.f / p.z));
      auto rot = g.cross(d);
      Row j{};
      for (int n = 0; n < 3; n++) {
        j[n] = rot[n];
        j[3 + n] = -g[n];
      }
      sys->add(j, k ? ry : rx, .7 * std::sqrt(std::max(1., err / 1.5)), 6);
    }
  }
}
struct Result {
  std::vector<State> x;
  World w;
  Metric before, after;
  double rotation = 0, translation = 0, excitation = 0;
  bool accepted = false;
};
inline Result solve(const std::vector<Frame> &frames, const MotionPrior &m) {
  const size_t n = frames.size();
  if (n < 8 || n > 20000)
    throw std::runtime_error("VIO requires 8 to 20000 timed training poses");
  for (auto a : {&m.rates, &m.accel}) {
    if (a->size() < 4)
      throw std::runtime_error("VIO requires ZXY ACCL and GYRO");
    for (size_t k = 1; k < a->size(); k++)
      if (!((*a)[k].t > (*a)[k - 1].t))
        throw std::runtime_error("Nonmonotonic sensor time");
  }
  Result result;
  auto &x = result.x;
  auto &w = result.w;
  std::vector<std::vector<Sample>> data;
  std::vector<Delta> initial;
  for (size_t i = 0; i < n; i++) {
    x.push_back(frames[i].initial);
    if (i) {
      data.push_back(interval(m, frames[i - 1].t, frames[i].t));
      initial.push_back(integrate(data.back()));
    }
    visual(frames[i], x.back(), nullptr, &result.before);
  }
  if (result.before.count < 32)
    throw std::runtime_error("Missing tracked landmark observations");
  // Eliminate adjacent velocities to bootstrap metric scale and gravity.
  std::vector<Vec> visualA, force;
  Vec avgA{}, avgF{};
  for (size_t i = 1; i + 1 < n; i++) {
    auto &a = initial[i - 1], &b = initial[i];
    double k = 2 / (a.dt + b.dt);
    Vec u = ((x[i + 1].p - x[i].p) * (1 / b.dt) -
             (x[i].p - x[i - 1].p) * (1 / a.dt)) *
            k;
    Vec f =
        (x[i - 1].R * (a.v - a.p * (1 / a.dt)) + x[i].R * (b.p * (1 / b.dt))) *
        k;
    visualA.push_back(u);
    force.push_back(f);
    avgA = avgA + u * (1. / (n - 2));
    avgF = avgF + f * (1. / (n - 2));
  }
  double xx = 0, xy = 0;
  for (size_t i = 0; i < n - 2; i++) {
    Vec d = visualA[i] - avgA;
    xx += d.dot(d);
    xy += d.dot(force[i] - avgF);
  }
  if (!(xx > 1e-15 && xy > 0))
    throw std::runtime_error("Unobservable visual scale");
  w.scale = xy / xx;
  result.excitation = std::sqrt(xx / (n - 2)) * w.scale;
  w.gravity = avgA * w.scale - avgF;
  constexpr double gravity = 9.80665;
  if (!(result.excitation > .12 && w.gravity.norm() > 8.5 &&
        w.gravity.norm() < 11.2))
    throw std::runtime_error(
        "Insufficient excitation or incompatible IMU axes");
  w.gravity = w.gravity * (gravity / w.gravity.norm());
  const double seedScale = w.scale;
  for (size_t i = 0; i + 1 < n; i++) {
    auto &d = initial[i];
    x[i].v = ((x[i + 1].p - x[i].p) * w.scale - x[i].R * d.p) * (1 / d.dt) -
             w.gravity * (.5 * d.dt);
  }
  x.back().v = x[n - 2].v + w.gravity * initial.back().dt +
               x[n - 2].R * initial.back().v;
  std::vector<std::array<Row, N>> tape(n);
  for (int pass = 0; pass < 6; pass++) {
    System sys;
    for (int k = 0; k < 3; k++) {
      sys.prior(k + 9, x[0].bg[k], .03);
      sys.prior(k + 12, x[0].ba[k], .35);
    }
    Row g{};
    double norm = w.gravity.norm();
    for (int k = 0; k < 3; k++)
      g[2 * N + k] = w.gravity[k] / norm;
    sys.add(g, norm - gravity, .01);
    sys.prior(B - 1, std::log(w.scale / seedScale), .75);
    for (size_t i = 0; i < n; i++) {
      visual(frames[i], x[i], &sys, nullptr);
      // Keep the gauge stable, but let inertial neighbors bridge a
      // missing track without locking the estimate to a bad initializer.
      auto tracked = std::count_if(frames[i].obs.begin(), frames[i].obs.end(),
                                   [](auto &p) { return !p.check; });
      double relax = tracked < 8 ? 10. : 1.;
      auto r = (x[i].R * frames[i].initial.R.inv()).log();
      for (int k = 0; k < 3; k++) {
        sys.prior(k, r[k], .012 * relax);
        sys.prior(k + 3, (x[i].p - frames[i].initial.p)[k],
                  .1 * relax / w.scale);
      }
      if (i + 1 < n)
        factor(sys, x[i], x[i + 1], w, data[i]);
      sys.eliminate(0, N);
      std::copy_n(sys.h.begin(), N, tape[i].begin());
      sys.shift();
    }
    sys.eliminate(2 * N, B);
    Row delta{};
    auto back = [&](const Row &row, int k) {
      delta[k] = row[B];
      for (int j = k + 1; j < B; j++)
        delta[k] -= row[j] * delta[j];
      if (!std::isfinite(delta[k]))
        throw std::runtime_error("Invalid VIO step");
    };
    for (int k = B - 1; k >= 2 * N; k--) {
      back(sys.h[k], k);
      w.step(k - 2 * N, delta[k]);
    }
    if (!(w.scale > seedScale * .2 && w.scale < seedScale * 5))
      throw std::runtime_error("Unstable metric scale");
    for (size_t i = n; i-- > 0;) {
      for (int k = N - 1; k >= 0; k--) {
        back(tape[i][k], k);
        x[i].step(k, delta[k]);
      }
      std::copy_n(delta.begin(), N, delta.begin() + N);
    }
  }
  for (size_t i = 0; i < n; i++) {
    visual(frames[i], x[i], nullptr, &result.after);
    result.translation = std::max(
        result.translation, (x[i].p - frames[i].initial.p).norm() * w.scale);
    result.rotation = std::max(
        result.rotation, (x[i].R * frames[i].initial.R.inv()).log().norm());
    if (!(x[i].bg.norm() < .15 && x[i].ba.norm() < 1.5))
      throw std::runtime_error("Unstable inertial bias");
  }
  result.accepted = result.rotation < .025 && result.translation < .25 &&
                    result.after.rms() < result.before.rms() &&
                    std::abs(w.gravity.norm() - gravity) < .05;
  return result;
}
} // namespace s360::vio
