#include "splatter360/ply.hpp"
#include <sstream>
#include <limits>
bool accepts(std::string bytes, uint64_t n = 1) {
  std::istringstream file(bytes);
  try {
    s360::verifyPly(file, n);
    return true;
  } catch (const std::exception &) {
    return false;
  }
}
int main() {
  std::string header =
      "ply\nformat binary_little_endian 1.0\nelement vertex 00001\n";
  auto field = [&](std::string name) {
    header += "property float " + name + "\n";
  };
  for (auto k : {"x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2"})
    field(k);
  for (int i = 0; i < 45; i++)
    field("f_rest_" + std::to_string(i));
  for (auto k : {"opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1",
                 "rot_2", "rot_3"})
    field(k);
  header += "end_header\n";
  std::array<float, 62> row{};
  auto bytes = [&] {
    return header +
           std::string(reinterpret_cast<const char *>(row.data()), sizeof(row));
  };
  if (accepts(bytes()))
    return 1;
  row[58] = 1;
  auto valid = bytes();
  if (!accepts(valid) || accepts(valid, 2) || accepts(valid + "x") ||
      accepts(valid.substr(0, valid.size() - 1)))
    return 2;
  row[54] = std::numeric_limits<float>::quiet_NaN();
  if (accepts(bytes()))
    return 3;
  if (accepts(valid.replace(valid.find("f_dc_0"), 6, "f_dc_1")))
    return 4;
  if (accepts(header.substr(0, header.find("property float nx")) +
              "property uchar red\nend_header\n"))
    return 5;
}