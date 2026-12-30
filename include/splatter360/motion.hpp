#pragma once
#include <algorithm>
#include <cmath>
#include <map>
#include <array>
#include <vector>
namespace s360 {
// Small time bins keep memory proportional to route duration, not sample rate.
// No positions, absolute timestamps or raw vectors are needed for this prior.
struct MotionPrior {
  struct Rate {
    double t;
    std::array<float, 3> xyz;
  };
  std::vector<Rate> rates;
  struct Bin {
    double angular2 = 0, speed = 0;
    int gyro = 0, gps = 0;
  };
  std::map<long long, Bin> bins;
  void addSpeed(double t, double speed, double dop, int fix) {
    if (fix != 3 || dop <= 0 || dop > 5 || speed < 0 || speed > 150)
      return;
    auto &b = bins[std::llround(t * 20)];
    b.speed += speed;
    b.gps++;
  }
  void addGyro(double t, double omega2) {
    if (!(omega2 >= 0 && omega2 < 1600))
      return;
    auto &b = bins[std::llround(t * 20)];
    b.angular2 += omega2;
    b.gyro++;
  }
  float weight(double t) const {
    auto k = std::llround(t * 20);
    double a = 0, s = 0;
    int n = 0, m = 0;
    for (auto it = bins.lower_bound(k - 3);
         it != bins.end() && it->first <= k + 3; it++) {
      auto &b = it->second;
      if (std::abs(it->first - k) <= 1) {
        a += b.angular2;
        n += b.gyro;
      }
      s += b.speed;
      m += b.gps;
    }
    // Motion is a blur risk, not a measurement of exposure. Limit its effect
    // and keep all views. GPS alone cannot distinguish blur from smooth motion.
    if (n < 4)
      return 1.f;
    double angular = std::max(0., std::sqrt(a / n) - .18);
    double travel = m ? std::min(1., s / m / 6.) : 0.;
    return float(std::max(.55, 1. / (1. + angular * (.55 + .45 * travel))));
  }
};
} // namespace s360
