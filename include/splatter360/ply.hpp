#pragma once
#include <array>
#include <bit>
#include <cmath>
#include <istream>
#include <stdexcept>
#include <string>
#include <cstdint>
namespace s360 {
// Narrow profile of the interchange format emitted by the pinned SH3 trainer.
// Reject sparse RGB, compressed PLY, wrong property order and partial writes.
inline void verifyPly(std::istream &input, uint64_t count,
                      bool classes = false) {
  static_assert(std::endian::native == std::endian::little &&
                sizeof(float) == 4);
  auto require = [](bool valid) {
    if (!valid)
      throw std::runtime_error("Invalid binary SH3 Gaussian PLY");
  };
  auto line = [&] {
    std::string text;
    require(bool(std::getline(input, text)));
    if (!text.empty() && text.back() == '\r')
      text.pop_back();
    return text;
  };
  require(line() == "ply" && line() == "format binary_little_endian 1.0");
  auto vertex = line();
  require(vertex.starts_with("element vertex ") && count > 0);
  auto n = vertex.substr(15);
  require(!n.empty() &&
          n.find_first_not_of("0123456789") == std::string::npos &&
          std::stoull(n) == count);
  auto property = [&](std::string name) {
    require(line() == "property float " + name);
  };
  for (auto name : {"x", "y", "z", "nx", "ny", "nz"})
    property(name);
  for (int i = 0; i < 3; i++)
    property("f_dc_" + std::to_string(i));
  for (int i = 0; i < 45; i++)
    property("f_rest_" + std::to_string(i));
  property("opacity");
  for (int i = 0; i < 3; i++)
    property("scale_" + std::to_string(i));
  for (int i = 0; i < 4; i++)
    property("rot_" + std::to_string(i));
  if (classes)
    property("class_id");
  require(line() == "end_header");
  std::array<float, 62> v;
  for (uint64_t j = 0; j < count; j++) {
    require(bool(input.read(reinterpret_cast<char *>(v.data()), sizeof(v))));
    for (float x : v)
      require(std::isfinite(x));
    if (classes) {
      float id;
      require(bool(input.read(reinterpret_cast<char *>(&id), sizeof(id))));
      require(id >= 0 && id <= 255 && id == std::floor(id));
    }
    double norm = 0;
    for (int i = 58; i < 62; i++)
      norm += double(v[i]) * v[i];
    require(std::abs(norm - 1) < .005);
  }
  require(input.peek() == std::char_traits<char>::eof() && !input.bad());
}
} // namespace s360