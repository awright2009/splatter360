#pragma once
#include "splatter360/projection.hpp"

namespace s360 {
// A rig-space spherical cap. Positive yaw turns right from cam0.
// Positive pitch turns towards cam4 (up). Zero radius disables the cap.
class ExclusionCone {
  double x, y, z, threshold;
  bool enabled;

public:
  ExclusionCone(double yaw, double pitch, double radius) {
    constexpr double toRad = 3.14159265358979323846 / 180;
    yaw *= toRad;
    pitch *= toRad;
    x = std::sin(yaw) * std::cos(pitch);
    y = -std::sin(pitch);
    z = std::cos(yaw) * std::cos(pitch);
    threshold = std::cos(radius * toRad);
    enabled = radius > 0;
  }
  bool contains(Ray d, double length) const {
    return enabled && x * d.x + y * d.y + z * d.z >= threshold * length;
  }
};
} // namespace s360
