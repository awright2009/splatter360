#pragma once
#include "app.hpp"
#include "projection.hpp"
#include <array>
namespace s360 {
struct Dataset {
  const Options &o;
  Json decisions = Json::array(), frames = Json::array();
  std::vector<int> last;
  std::vector<std::array<float, 128>> signatures;
  int skipped = 0;
  explicit Dataset(const Options &options) : o(options) {}
  bool select(const std::vector<uint8_t> &rgb, int64_t pts);
  void finish();
};
void png(const fs::path &, int width, const uint8_t *, bool gray = false);
Json reconstruct(const Options &);
} // namespace s360
