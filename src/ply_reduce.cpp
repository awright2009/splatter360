#include "ply_tools.hpp"
#include <sstream>
#include <numeric>
using namespace tools;
using Center = std::array<double, 3>;
// For a full sphere every direction is visible. Maximizing apparent area
// over the recorded centers reduces to finding the nearest camera.
struct Track {
  std::vector<Center> centers;
  explicit Track(const fs::path &path) {
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
      std::istringstream in(line);
      double a[10];
      for (double &v : a)
        check(bool(in >> v) && std::isfinite(v), "Bad .views record");
      check((in >> std::ws).eof(), "Extra .views fields");
      centers.push_back({a[1], a[2], a[3]});
    }
    check(f.eof() && !centers.empty(), "Missing or empty camera track");
    build(0, centers.size(), 0);
  }
  void build(size_t l, size_t r, int k) {
    if (l == r)
      return;
    auto mid = l + (r - l) / 2;
    auto b = centers.begin();
    std::nth_element(b + l, b + mid, b + r,
                     [k](auto &a, auto &b) { return a[k] < b[k]; });
    build(l, mid, (k + 1) % 3);
    build(mid + 1, r, (k + 1) % 3);
  }
  void search(const Row &p, size_t l, size_t r, int k, double &best) const {
    if (l == r)
      return;
    auto mid = l + (r - l) / 2;
    auto &q = centers[mid];
    double d = 0;
    for (int j = 0; j < 3; j++)
      d += (p[j] - q[j]) * (p[j] - q[j]);
    best = std::min(d, best);
    double dx = p[k] - q[k];
    int next = (k + 1) % 3;
    search(p, dx < 0 ? l : mid + 1, dx < 0 ? mid : r, next, best);
    if (dx * dx < best)
      search(p, dx < 0 ? mid + 1 : l, dx < 0 ? r : mid, next, best);
  }
  double priority(const Row &p) const {
    double d = 1e100;
    search(p, 0, centers.size(), 0, d);
    double area =
        double(p[55]) + p[56] + p[57] - std::min({p[55], p[56], p[57]});
    // Log-space sigmoid and area keep faint, very large splats comparable.
    return std::min(0.f, p[54]) -
           std::log1p(std::exp(-std::abs(double(p[54])))) +
           std::min(0., area - std::log(std::max(1.e-30, d)));
  }
};
int main(int argc, char **argv) try {
  check(argc == 4 || argc == 5,
        "PlyReduce input.ply new.ply keep-fraction [min-alpha=0]");
  double keep = number(argv[3]), alpha = argc == 5 ? number(argv[4]) : 0.;
  check(keep > 0 && keep <= 1 && alpha >= 0 && alpha < 1,
        "Invalid fraction or alpha");
  fs::path dest = argv[2], tmp = dest.string() + ".partial";
  check(!fs::exists(dest) && !fs::exists(tmp), "Choose a new output");
  Track track(std::string(argv[1]) + ".views");
  Input src(argv[1]);
  Row p{};
  std::vector<double> score(src.count);
  std::vector<size_t> order;
  double floor = alpha ? std::log(alpha / (1 - alpha)) : -INFINITY;
  for (size_t i = 0; i < src.count; i++) {
    src.read(p);
    if (p[54] < floor)
      continue;
    score[i] = track.priority(p);
    order.push_back(i);
  }
  size_t n = std::min(order.size(), size_t(std::ceil(src.count * keep)));
  check(n > 0, "No surviving splats");
  if (n < order.size())
    std::nth_element(
        order.begin(), order.begin() + n, order.end(), [&](auto i, auto j) {
          return score[i] == score[j] ? i < j : score[i] > score[j];
        });
  std::vector<bool> retained(src.count);
  for (size_t j = 0; j < n; j++)
    retained[order[j]] = true;
  std::vector<std::string> sides{".views"};
  if (src.bytes == 252 && fs::exists(std::string(argv[1]) + ".classes.json"))
    sides.push_back(".classes.json");
  for (auto &s : sides)
    check(!fs::exists(dest.string() + s), "Existing sidecar");
  std::ofstream out(tmp, std::ios::binary);
  src.header(out, n);
  src.rewind();
  for (size_t i = 0; i < src.count; i++) {
    src.read(p);
    if (retained[i])
      out.write(reinterpret_cast<const char *>(p.data()), src.bytes);
  }
  out.close();
  check(bool(out), "Reduction write failed");
  Input verified(tmp);
  verified.file.close();
  for (auto &s : sides)
    fs::copy_file(std::string(argv[1]) + s, dest.string() + s);
  fs::rename(tmp, dest);
  std::cout << "Kept " << n << " of " << src.count << " using "
            << track.centers.size() << " camera positions\n";
} catch (const std::exception &e) {
  std::cerr << e.what() << "\n";
  return 1;
}
