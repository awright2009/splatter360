#include "vio_track.hpp"
#include <iostream>
using namespace s360;
using namespace s360::vio;
static Vec position(double t) {
  return {std::sin(t), .3 * std::cos(2 * t), .5 * t};
}
static Vec velocity(double t) {
  return {std::cos(t), -.6 * std::sin(2 * t), .5};
}
static Q orientation(double t) { return expR({0, .25 * std::sin(t), 0}); }
static MotionPrior::Rate rate(double t, Vec v) {
  return {t, {float(-v.x), float(-v.y), float(-v.z)}};
}
int main() {
  // Exact texture translation, then the same target masked out.
  s360::gs::View a{}, b{};
  a.cam.w = b.cam.w = 64;
  a.cam.cx = b.cam.cx = a.cam.cy = b.cam.cy = 32;
  a.cam.f = b.cam.f = 50;
  a.pixels.resize(4096);
  b.pixels.resize(4096);
  for (int y = 0; y < 64; y++)
    for (int x = 0; x < 61; x++) {
      unsigned char gray = (x * x * 7 + y * 37 + x * y * 13) % 256;
      a.pixels[y * 64 + x] = b.pixels[y * 64 + x + 3] = {gray, gray, gray, 255};
    }
  Frame dest{};
  Observation o{{0, 0, 1}, {}, 0, 0, 50, false};
  if (!recover(a, b, o, dest, {}) || std::abs(dest.obs[0].u - .07) > 1e-8)
    return 5;
  b.pixels[32 * 64 + 35].m = 0;
  if (recover(a, b, o, dest, {}))
    return 6;
  MotionPrior m;
  Vec gravity{0, 9.80665, 0};
  constexpr double scale = 7;
  Vec bg{.006, -.004, .003}, ba{.05, .02, -.04};
  for (int j = 0; j <= 8000; j++) {
    double t = j / 1000.;
    m.rates.push_back(rate(t, Vec{0, .25 * std::cos(t), 0} + bg));
    if (j % 5 == 0) {
      Vec accel{-std::sin(t), -1.2 * std::cos(2 * t), 0};
      m.accel.push_back(rate(t, orientation(t).inv() * (accel - gravity) + ba));
    }
  }
  std::vector<Frame> f;
  for (int i = 0; i <= 32; i++) {
    double t = i * .25;
    auto p = position(t) * (1. / scale);
    auto R = orientation(t);
    Frame a{};
    a.t = t;
    a.initial.p = p;
    a.initial.R = R;
    if (i % 4 == 2) {
      a.initial.p = p + Vec{.002, -.001, 0};
      a.initial.R = expR({0, -.003, .001}) * R;
    }
    for (int j = 0; j < 100; j++) {
      Vec landmark{(j % 10 - 5) * .1, (j / 10 - 5) * .1, 1.5 + .1 * (j % 3)};
      Vec local = R.inv() * (landmark - p);
      a.obs.push_back({landmark,
                       {},
                       local.x / local.z,
                       local.y / local.z,
                       400,
                       j % 5 == 0 || i == 14});
    }
    f.push_back(a);
  }
  auto fit = solve(f, m);
  double err = 0, vel = 0, angle = 0;
  for (size_t i = 0; i < f.size(); i++) {
    auto &x = fit.x[i];
    auto t = f[i].t;
    err = std::max(err, (x.p * scale - position(t)).norm());
    vel = std::max(vel, (x.v - velocity(t)).norm());
    angle = std::max(angle, (x.R.inv() * orientation(t)).log().norm());
  }
  std::cout << "before " << fit.before.rms() << " after " << fit.after.rms()
            << " scale " << fit.w.scale << " max position " << err
            << " velocity " << vel << " rotation " << angle
            << " gyro bias error " << (fit.x[0].bg - bg).norm() << "\n";
  if (!fit.accepted || fit.after.rms() > .1 || err > .005 || vel > .08 ||
      angle > .002 || std::abs(fit.w.scale - scale) > .2 ||
      (fit.x[0].bg - bg).norm() > .002)
    return 1;
  auto bad = f;
  for (auto &a : bad)
    a.initial.p = {};
  try {
    solve(bad, m);
    return 2;
  } catch (const std::runtime_error &) {
  }
  bad = f;
  for (auto &a : bad)
    a.obs.clear();
  try {
    solve(bad, m);
    return 3;
  } catch (const std::runtime_error &) {
  }
  m.accel.erase(m.accel.begin() + 12, m.accel.begin() + 40);
  try {
    solve(f, m);
    return 4;
  } catch (const std::runtime_error &) {
  }
}
