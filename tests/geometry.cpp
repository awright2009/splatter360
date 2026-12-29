#include "splatter360/projection.hpp"
#include "splatter360/mask.hpp"
#include <array>
using namespace s360;
int main() {
  ExclusionCone cone(12, -48, 26), disabled(0, 0, 0), right(90, 0, 5);
  auto hit = [&](int cam, int x, int y) {
    auto d = direction(rig(cam, 6, 512), x, y);
    return cone.contains(d, std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z));
  };
  // The same obstruction straddles the front and down faces.
  if (!hit(0, 300, 410) || !hit(5, 300, 40) || hit(0, 256, 256) ||
      hit(2, 300, 410) || disabled.contains({0, 0, 1}, 1) ||
      !right.contains({2, 0, 0}, 2) || right.contains({-2, 0, 0}, 2))
    return 5;
  const std::array<Ray, 6> axes = {Ray{0, 0, 1}, {1, 0, 0},  {0, 0, -1},
                                   {-1, 0, 0},   {0, -1, 0}, {0, 1, 0}};
  float center[] = {991.5f, 2943.5f, 4895.5f};
  int row[] = {0, 0, 1, 0, 1, 1}, cell[] = {1, 2, 1, 0, 2, 0};
  for (int i = 0; i < 6; i++) {
    auto a = direction(rig(i, 6, 101), 50, 50), b = axes[i];
    if (a.x * b.x + a.y * b.y + a.z * b.z < .99999f)
      return 1;
    auto q = project(a);
    if (q.row != row[i] ||
        fabsf(q.x + q.weight * 64 - center[cell[i]]) > .01f ||
        fabsf(q.y - 959.5f) > .01f)
      return 2;
  }
  // Top and bottom meet the rotated back at the inner edges of strip 1.
  for (float x : {-.8f, 0.f, .8f}) {
    auto up = project({x, -1, -.99999f}), down = project({x, 1, -.99999f});
    auto rearTop = project({x, -.99999f, -1}),
         rearBottom = project({x, .99999f, -1});
    if (fabsf(up.x - rearTop.x) > .1f || fabsf(down.x - rearBottom.x) > .1f ||
        fabsf(up.y - rearTop.y) > .1f || fabsf(down.y - rearBottom.y) > .1f)
      return 4;
  }
  for (int y = 0; y < 128; y++)
    for (int x = 0; x < 256; x++) {
      auto q = project(direction(rig(-1, 6, 256), x, y));
      if (!(q.x >= -.5f && q.x <= 5887.5f && q.y >= -.5f && q.y <= 1919.5f))
        return 3;
    }
}
