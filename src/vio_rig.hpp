#pragma once
#include "splatter360/vio.hpp"
#include "splatter360/gaussian.hpp"
#include <unordered_map>
#include <sstream>
#include <bit>
#include "vio_track.hpp"
namespace s360::vio {
struct Face {
  size_t index;
  Q orientation;
  std::string observations;
};
struct Rig {
  std::unordered_map<int64_t, Vec> points;
  std::map<int64_t, std::map<int, Face>> images;
  void append(const std::string &name, size_t index, float q, gs::V v,
              std::string line) {
    if (!name.starts_with("cam") || name[3] < '0' || name[3] > '5' ||
        name.substr(4, 13) != "/train-frame-" || name.size() <= 21 ||
        name.size() > 35 || !name.ends_with(".png") ||
        name.find_first_not_of("0123456789", 17) != name.size() - 4)
      throw std::runtime_error(
          "VIO requires camN/train-frame-MICROSECONDS.png");
    auto &group = images[std::stoll(name.substr(17))];
    Q a{q, {v.x, v.y, v.z}};
    auto inv = 1 / std::sqrt(q * double(q) + a.v.dot(a.v));
    if (!group
             .emplace(name[3] - '0',
                      Face{index, {q * inv, a.v * inv}, std::move(line)})
             .second)
      throw std::runtime_error("Duplicate rig face");
  }
  template <class Scene> Json refine(Scene &scene, const MotionPrior &motion) {
    // Keep the visual noise model in 384-wide reference coordinates.
    // Report residuals in pixels of the actual training image.
    double px = scene.views.front().cam.w / 384.;
    std::vector<Frame> frames;
    for (auto &[us, group] : images) {
      if (!group.contains(0))
        throw std::runtime_error("Missing front pose");
      Frame frame{};
      frame.t = us / 1e6;
      frame.initial.R = group.at(0).orientation.inv();
      auto t = scene.views[group.at(0).index].cam.t;
      frame.initial.p = frame.initial.R * Vec{-t.x, -t.y, -t.z};
      for (auto &[id, item] : group) {
        auto c = scene.views[item.index].cam;
        Q face = item.orientation * frame.initial.R;
        auto p = item.orientation.inv() * Vec{-c.t.x, -c.t.y, -c.t.z};
        if ((p - frame.initial.p).norm() > 1e-4 * (1 + frame.initial.p.norm()))
          throw std::runtime_error("Expected colocated rig faces");
        std::istringstream in(std::move(item.observations));
        double x, y;
        int64_t key;
        while (in >> x >> y >> key) {
          if (key < 0 || !points.contains(key))
            continue;
          auto point = points.at(key);
          auto z = item.orientation * (point - frame.initial.p);
          if (z.z <= 0 || std::hypot(c.f * z.x / z.z + c.cx - x,
                                     c.f * z.y / z.z + c.cy - y) > 5 * px)
            continue;
          frame.obs.push_back({point, face, (x - c.cx) / c.f, (y - c.cy) / c.f,
                               c.f / px, key % 5 == 0, id});
        }
      }
      frames.push_back(std::move(frame));
    }
    int recovered = 0;
    std::vector<size_t> original;
    for (auto &f : frames)
      original.push_back(f.obs.size());
    size_t k = 0;
    for (auto it = images.begin(); it != images.end(); ++it, ++k) {
      auto &f = frames[k];
      if (std::count_if(f.obs.begin(), f.obs.end(),
                        [](auto &o) { return !o.check; }) >= 20)
        continue;
      for (int direction : {-1, 1}) {
        if ((direction < 0 && k == 0) ||
            (direction > 0 && k + 1 == frames.size()))
          continue;
        auto j = k + direction;
        if (std::abs(f.t - frames[j].t) > 1.1)
          continue;
        auto &neighbor = std::next(it, direction)->second;
        size_t skip = std::max<size_t>(1, original[j] / 600);
        for (size_t a = 0; a < original[j]; a += skip) {
          auto &o = frames[j].obs[a];
          if (o.check || !it->second.contains(o.cam))
            continue;
          auto &target = it->second.at(o.cam);
          recovered += recover(scene.views[neighbor.at(o.cam).index],
                               scene.views[target.index], o, f,
                               target.orientation * f.initial.R);
        }
      }
    }
    auto fit = solve(frames, motion);
    if (fit.accepted) {
      size_t i = 0;
      for (auto &[time, group] : images) {
        auto &x = fit.x[i];
        auto &old = frames[i++].initial;
        for (auto &[id, item] : group) {
          auto &c = scene.views[item.index].cam;
          auto R = item.orientation * old.R * x.R.inv();
          auto cast = [](Vec v) {
            return gs::V{float(v.x), float(v.y), float(v.z)};
          };
          for (int j = 0; j < 3; j++)
            c.r[j] = cast(R.inv() * axis(j));
          c.t = cast(R * (x.p * (-1)));
          for (auto row : {c.r[0], c.r[1], c.r[2], c.t})
            for (auto value : {row.x, row.y, row.z})
              scene.identity +=
                  ":" + std::to_string(std::bit_cast<uint32_t>(value));
        }
      }
    }
    return {{"applied", fit.accepted},
            {"decision", fit.accepted ? "accepted"
                         : fit.after.rms() >= fit.before.rms()
                             ? "validation did not improve"
                             : "correction outside limits"},
            {"captures", frames.size()},
            {"recovered_matches", recovered},
            {"validation_observations", fit.before.count},
            {"before_px", fit.before.rms() * px},
            {"candidate_px", fit.after.rms() * px},
            {"meters_per_unit", fit.w.scale},
            {"excitation_mps2", fit.excitation},
            {"max_position_change_m", fit.translation},
            {"max_rotation_change_rad", fit.rotation}};
  }
};
} // namespace s360::vio
