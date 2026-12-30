#include "ply_tools.hpp"
#include <json.hpp>
#include <map>
#include <numbers>
using namespace tools;
using Json = nlohmann::json;
struct Tile {
  fs::path path;
  size_t count = 0, written = 0;
  double lo[3]{}, hi[3]{};
  std::vector<char> buffer;
  void include(const Row &r) {
    double extent = 3.6 * std::exp(double(std::max({r[55], r[56], r[57]})));
    check(std::isfinite(extent), "Invalid splat extent");
    for (int i = 0; i < 3; i++) {
      lo[i] = count ? std::min(lo[i], r[i] - extent) : r[i] - extent;
      hi[i] = count ? std::max(hi[i], r[i] + extent) : r[i] + extent;
    }
    ++count;
  }
  void flush(const Input &src) {
    if (buffer.empty())
      return;
    if (!written)
      fs::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary |
                                (written ? std::ios::app : std::ios::trunc));
    if (!written)
      src.header(out, count);
    out.write(buffer.data(), buffer.size());
    out.close();
    check(bool(out), "Tile write failed");
    written += buffer.size() / src.bytes;
    std::vector<char>().swap(buffer);
  }
};
struct Reference {
  double matrix[3][3], offset[3], anchor[3], unit[2], scale;
  explicit Reference(const Json &g) {
    check(g.at("schema") == "splatter360.georef.v1", "Expected georef.v1");
    scale = g.at("meters_per_unit").get<double>();
    for (int i = 0; i < 3; i++) {
      anchor[i] = g.at("anchor_lon_lat_alt").at(i).get<double>();
      offset[i] = g.at("translation_enu_m").at(i).get<double>();
      if (i < 2)
        unit[i] = g.at("meters_per_degree_lon_lat").at(i).get<double>();
      for (int j = 0; j < 3; j++)
        matrix[i][j] =
            g.at("rotation_to_east_north_up").at(i).at(j).get<double>();
    }
    check(scale > 0 && unit[0] > 0 && unit[1] > 0, "Invalid reference scale");
  }
  std::pair<int, int> tile(const Row &r, int z) const {
    constexpr double pi = std::numbers::pi;
    double degrees[2];
    for (int i = 0; i < 2; i++) {
      double meters = offset[i];
      for (int j = 0; j < 3; j++)
        meters += scale * matrix[i][j] * r[j];
      degrees[i] = anchor[i] + meters / unit[i];
    }
    check(std::isfinite(degrees[0]) && std::abs(degrees[1]) <= 85.05112878,
          "Outside Web Mercator");
    int n = 1 << z;
    double u = (degrees[0] + 180) / 360;
    double v = (1 - std::asinh(std::tan(degrees[1] * pi / 180)) / pi) * .5;
    return {std::clamp(int(std::floor((u - std::floor(u)) * n)), 0, n - 1),
            std::clamp(int(std::floor(v * n)), 0, n - 1)};
  }
};
int main(int argc, char **argv) try {
  if (argc < 4 || argc > 5) {
    std::cerr << "PlyTiles scene.ply scene.ply.geo.json new-folder [zoom=18]\n";
    return 2;
  }
  fs::path src = argv[1], dest = argv[3];
  double zoom = argc == 5 ? number(argv[4]) : 18;
  check(zoom >= 0 && zoom <= 24 && zoom == std::floor(zoom),
        "Zoom must be 0 through 24");
  int z = int(zoom);
  Input input(src);
  Json geo = Json::parse(std::ifstream(argv[2]));
  Reference ref(geo);
  std::map<std::pair<int, int>, Tile> tiles;
  Row r{};
  for (size_t i = 0; i < input.count; i++) {
    input.read(r);
    tiles[ref.tile(r, z)].include(r);
  }
  check(fs::create_directories(dest), "Choose a new output folder");
  for (auto &[key, t] : tiles)
    t.path = dest / std::to_string(z) / std::to_string(key.first) /
             (std::to_string(key.second) + ".ply");
  // Second pass writes complete rows without changing their order in a tile.
  // The manifest is published last so a failed job cannot advertise missing
  // tiles.
  input.rewind();
  size_t pending = 0;
  for (size_t i = 0; i < input.count; i++) {
    input.read(r);
    auto &t = tiles.at(ref.tile(r, z));
    auto p = reinterpret_cast<const char *>(r.data());
    t.buffer.insert(t.buffer.end(), p, p + input.bytes);
    pending += input.bytes;
    if (t.buffer.size() >= 262144) {
      pending -= t.buffer.size();
      t.flush(input);
    }
    if (pending >= 64 * 1024 * 1024) {
      for (auto &[key, part] : tiles)
        part.flush(input);
      pending = 0;
    }
  }
  Json manifest = {{"schema", "splatter360.xyz.v1"},
                   {"zoom", z},
                   {"vertices", input.count},
                   {"reference", geo},
                   {"tiles", Json::array()}};
  auto classes = fs::path(src.string() + ".classes.json");
  if (input.bytes == 252 && fs::is_regular_file(classes)) {
    fs::copy_file(classes, dest / "classes.json");
    manifest["classes"] = "classes.json";
  }
  for (auto &[key, t] : tiles) {
    t.flush(input);
    check(t.written == t.count, "Unexpected tile size");
    manifest["tiles"].push_back(
        {{"x", key.first},
         {"y", key.second},
         {"file", t.path.lexically_relative(dest).generic_string()},
         {"count", t.count},
         {"bytes", fs::file_size(t.path)},
         {"min", t.lo},
         {"max", t.hi}});
  }
  std::ofstream out(dest / "tiles.partial");
  out << manifest.dump(2) << '\n';
  out.close();
  check(bool(out), "Manifest write failed");
  fs::rename(dest / "tiles.partial", dest / "tiles.json");
  std::cout << input.count << " splats across " << tiles.size() << " tiles\n";
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
