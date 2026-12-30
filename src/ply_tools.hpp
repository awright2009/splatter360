#pragma once
#include "splatter360/ply.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <vector>
#include <algorithm>
namespace tools {
namespace fs = std::filesystem;
inline void check(bool ok, const std::string &why) {
  if (!ok)
    throw std::runtime_error(why);
}
using Row = std::array<float, 63>;
struct Input {
  std::ifstream file;
  std::string properties;
  size_t count = 0, bytes = 0;
  std::streampos body;
  explicit Input(const fs::path &p) : file(p, std::ios::binary) {
    std::string line;
    for (int j = 0; j < 70; j++) {
      check(bool(std::getline(file, line)) && line.size() < 200,
            "Invalid Gaussian PLY header");
      if (line.ends_with('\r'))
        line.pop_back();
      if (j == 2)
        count = std::stoull(line.substr(15));
      if (j > 2)
        properties += line + "\n";
      if (line == "end_header")
        break;
    }
    body = file.tellg();
    bytes = properties.find("property float class_id\n") != std::string::npos
                ? 252
                : 248;
    check(count && count <= (fs::file_size(p) / bytes), "Invalid PLY count");
    file.seekg(0);
    s360::verifyPly(file, count, bytes == 252);
    rewind();
  }
  void rewind() {
    file.clear();
    file.seekg(body);
  }
  void read(Row &r) {
    check(bool(file.read((char *)r.data(), bytes)),
          "Cannot read complete splat");
  }
  void header(std::ostream &out, size_t n) const {
    out << "ply\nformat binary_little_endian 1.0\nelement vertex " << n << "\n"
        << properties;
  }
};
inline double number(const std::string &v) {
  size_t pos = 0;
  double value = std::stod(v, &pos);
  check(pos == v.size() && std::isfinite(value), "Invalid number");
  return value;
}
} // namespace tools
