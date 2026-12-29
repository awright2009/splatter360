#include "splatter360/geometry.hpp"
#include <cmath>
using namespace s360::gs;

int main() {
  std::vector<View> views(4);
  for (int i = 0; i < 4; ++i) {
    auto &v = views[i];
    v.cam = {{axis(0), axis(1), axis(2)}, {-.2f * i, 0, 0}, 80, 48, 48, 96};
    v.pixels.resize(96 * 96, {128, 128, 128, 255});
    v.eval = i == 3;
  }
  std::vector<State> seeds(25);
  for (int i = 0; i < 25; ++i)
    put(seeds[i].p, {(i % 5 - 2) * .2f, (i / 5 - 2) * .2f, 2.f});
  Geometry g;
  g.build(views, seeds, 0);
  if (g.anchors != 25 || g.maps.size() != 3)
    return 1;
  for (auto &m : g.maps) {
    if (!m.addDepth(std::vector<float>(384 * 384, 10.f)))
      return 2;
    m.labels.assign(384 * 384, 3);
  }
  V x = {0, 0, 2};
  if (g.normal(x).z > -.999f || g.classify(x) != 3)
    return 3;
  if (g.classify({0, 0, .3f}) != 0 || g.normal({0, 0, .3f}).z != 0)
    return 4;
  g.maps[1].labels.assign(384 * 384, 1);
  g.maps[2].labels.assign(384 * 384, 0);
  if (g.classify(x))
    return 5;
  std::vector<State> s(3);
  put(s[1].p, {0, 0, 1.94f});
  put(s[2].p, {0, 0, 1});
  for (int j = 11; j < 14; ++j)
    s[2].p[j] = 1.7f;
  g.apply(s, 1, 1, true);
  if (s[0].p[2] != 0 || s[1].p[2] <= 1.94f || s[2].p[10] != -12)
    return 6;
  for (auto &v : views)
    v.cam.t = {};
  g.build(views, seeds, 0);
  if (g.anchors)
    return 7;
  return 0;
}
