#include "gyro_align.hpp"
using namespace s360;
using namespace s360::gs;
int main() {
  Camera c{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {}, 1000, 32, 32, 64};
  MotionPrior m;
  for (int i = 0; i <= 100; i++)
    m.rates.push_back({.005 * i, {0, .03f, 0}});
  Camera pred = c;
  if (!predict(pred, m, 0, .5) || fabs(pred.r[0].z - sin(.015)) > 1e-5)
    return 1;
  struct Fixture {
    std::vector<int> train{0, 1, 2}, capture{0, 1, 1};
    std::vector<std::string> names{"cam0/train-frame-0.png",
                                   "cam0/train-frame-500000.png",
                                   "cam1/train-frame-500000.png"};
    std::vector<State> s;
    std::vector<View> views;
    int background = 0;
    std::string identity;
  } scene;
  View v{c, std::vector<Pixel>(4096, {0, 0, 0, 255}), false};
  for (int j = 0; j < 64; ++j) {
    for (int i = 34; i <= 36; i++)
      v.pixels[j * 64 + i] = {128, 128, 128, 255};
    State p{};
    p.p[0] = .0005f;
    p.p[1] = (j - 32) * .0005f;
    p.p[2] = 1;
    scene.s.push_back(p);
  }
  scene.views = {v, v, v};
  if (alignGyro(scene, m) != 1 || scene.views[2].cam.r[0].z < .0029f ||
      scene.views[0].cam.r[0].z != 0)
    return 2;
  if (alignGyro(scene, m) != 0)
    return 3;
  m.rates.erase(m.rates.begin() + 3, m.rates.begin() + 10);
  if (predict(pred, m, 0, .5))
    return 4;
}
