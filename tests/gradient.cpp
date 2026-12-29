#include "splatter360/gaussian.hpp"
#include <iostream>
#include <algorithm>
using namespace s360::gs;
namespace {
Camera c{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {.1f, -.03f, .2f}, 33, 16, 16, 32};
V dl{.51f, -.37f, .62f};
float sample(State a, State b, float *deriv = nullptr) {
  Screen x, y, g{};
  project(c, a.p, 16, x);
  project(c, b.p, 16, y);
  Ray r;
  r.hit<false>(x, 18.5f, 15.5f, {}, {}, g);
  r.hit<false>(y, 18.5f, 15.5f, {}, {}, g);
  if (deriv) {
    Ray t;
    t.hit<true>(x, 18.5f, 15.5f, r.rgb, dl, g);
    adjoint(c, a.p, 16, g, deriv);
    t.hit<true>(y, 18.5f, 15.5f, r.rgb, dl, g);
    adjoint(c, b.p, 16, g, deriv + D);
  }
  return dot(dl, r.rgb);
}
void normalize(State &a) {
  float n = 0;
  for (int j = 6; j < 10; j++)
    n += a.p[j] * a.p[j];
  for (int j = 6; j < 10; j++)
    a.p[j] /= sqrtf(n);
}
float loss(Moments m, float l1) {
  float a = m.x / m.n, b = m.y / m.n;
  return .8f * l1 +
         .1f * m.n *
             (1 - (2 * a * b + .0001f) * (2 * (m.xy / m.n - a * b) + .0009f) /
                      ((a * a + b * b + .0001f) *
                       ((m.xx + m.yy) / m.n - a * a - b * b + .0009f)));
}
} // namespace
int main() {
  State s[2]{};
  int i = 0;
  for (auto &a : s) {
    float p[] = {.02f, .04f, 1.6f + i * .4f, -2,  -2.7f, -1.8f,
                 .8f,  .3f,  -.2f,           .1f, -.5f};
    std::copy_n(p, 11, a.p);
    normalize(a);
    for (int j = 11; j < D; j++)
      a.p[j] = .13f * sinf(float(j + i));
    i++;
  }
  float grad[D * 2];
  sample(s[0], s[1], grad);
  for (int j = 0; j < 2 * D; j++) {
    float eps = j % D < 3 ? .0002f : .002f;
    auto perturbed = [&](float delta) {
      State a[2] = {s[0], s[1]};
      a[j / D].p[j % D] += delta;
      normalize(a[j / D]);
      return sample(a[0], a[1]);
    };
    float fd = (perturbed(eps) - perturbed(-eps)) / (2 * eps);
    if (!(fabsf(fd - grad[j]) < .00015f + .003f * fabsf(fd))) {
      std::cerr << j << " " << fd << " " << grad[j] << "\n";
      return 1;
    }
  }
  auto f = [](float x, float *grad) {
    Moments m;
    m.add(x, .2f);
    m.add(.5f, .7f);
    m.add(.1f, .8f);
    if (grad)
      *grad = m.derivative(x, .2f);
    return loss(m, x - .2f + .9f);
  };
  float g;
  f(.34f, &g);
  if (fabsf((f(.341f, nullptr) - f(.339f, nullptr)) / .002f - g) > .0002f)
    return 2;
  State anchor = s[0];
  Screen adj{};
  adj.color = {1, -1, 0};
  adj.x = adj.alpha = 1;
  update(anchor, c, adj, {1, 1, 16, .001f, 1}, true);
  for (int j = 0; j < D; ++j)
    if ((j < 11 || j >= 14) && fabsf(anchor.p[j] - s[0].p[j]) > 1e-6f)
      return 4;
  if (!(anchor.p[11] < s[0].p[11] && anchor.p[12] > s[0].p[12]))
    return 5;
  Screen screen{};
  s[0].p[2] = -1;
  if (project(c, s[0].p, 16, screen).count())
    return 3;
  return 0;
}