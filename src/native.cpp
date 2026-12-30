#include "splatter360/trainer.hpp"
#include "splatter360/gaussian.hpp"
#include "splatter360/geometry.hpp"
#include "model_workers.hpp"

#include "splatter360/dataset.hpp"
#include "splatter360/ply.hpp"
#include "splatter360/motion.hpp"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <cstring>
extern "C" {
#include <libavutil/crc.h>
}
#ifdef _WIN32
#include <windows.h>
#endif
#include "gyro_align.hpp"
#include "vio_rig.hpp"
namespace s360 {
namespace {
using namespace gs;
void require(bool ok, const char *msg) {
  if (!ok)
    throw Failure(6, msg);
}
void decode(const fs::path &path, int w, std::vector<Pixel> &data, bool mask) {
  std::ifstream file(path, std::ios::binary | std::ios::ate);
  auto n = file.tellg();
  require(n > 0 && n < 100000000, "Missing or oversized PNG");
  struct Decoder {
    AVCodecContext *c =
        avcodec_alloc_context3(avcodec_find_decoder(AV_CODEC_ID_PNG));
    AVPacket *p = av_packet_alloc();
    AVFrame *f = av_frame_alloc();
    ~Decoder() {
      avcodec_free_context(&c);
      av_packet_free(&p);
      av_frame_free(&f);
    }
  } d;
  require(d.c && d.p && d.f, "Decoder allocation");
  d.c->max_pixels = 4096 * 4096;
  check(avcodec_open2(d.c, avcodec_find_decoder(AV_CODEC_ID_PNG), nullptr), 6,
        "PNG open");
  check(av_new_packet(d.p, int(n)), 6, "PNG allocation");
  file.seekg(0);
  require(bool(file.read((char *)d.p->data, n)), "PNG read");
  check(avcodec_send_packet(d.c, d.p), 6, "PNG packet");
  check(avcodec_receive_frame(d.c, d.f), 6, "PNG decode");
  require(d.f->width == w && d.f->height == w &&
              d.f->format == (mask ? AV_PIX_FMT_GRAY8 : AV_PIX_FMT_RGB24),
          "Unexpected rig PNG");
  for (int y = 0; y < w; y++) {
    auto p = d.f->data[0] + y * d.f->linesize[0];
    for (int x = 0; x < w; x++) {
      auto &v = data[y * w + x];
      if (mask)
        v.m = p[x];
      else
        v = {p[3 * x], p[3 * x + 1], p[3 * x + 2], 0};
    }
  }
}
struct Scene {
  std::vector<Exposure> exposure;
  std::vector<float> confidence;
  std::vector<int> capture;
  std::vector<State> s;
  std::vector<View> views;
  std::vector<std::string> names;
  std::vector<int> train, test;
  V origin{};
  float scale = 1;
  int background = 0;
  std::vector<V> path;
  Json odometry;
  std::string identity;
};
bool record(std::ifstream &in, std::string &line) {
  while (std::getline(in, line))
    if (!line.empty() && line[0] != '#')
      return true;
  return false;
}
float coord(const State &s, int j) { return s.p[j % 3]; }
// Median-split KD tree stored in place. No external index survives seeding.
using It = std::vector<State>::iterator;
void build(It l, It r, int j = 0) {
  if (l == r)
    return;
  auto mid = l + (r - l) / 2;
  std::nth_element(l, mid, r, [j](const State &a, const State &b) {
    return coord(a, j) < coord(b, j);
  });
  build(l, mid, j + 1);
  build(mid + 1, r, j + 1);
}
void nearest(It l, It r, const State &q, std::array<float, 3> &best,
             int j = 0) {
  if (l == r)
    return;
  auto mid = l + (r - l) / 2;
  V d = triple(mid->p) - triple(q.p);
  float dist = dot(d, d);
  if (dist > 0 && dist < best[2]) {
    best[2] = dist;
    if (best[2] < best[1])
      std::swap(best[1], best[2]);
    if (best[1] < best[0])
      std::swap(best[0], best[1]);
  }
  float delta = coord(q, j) - coord(*mid, j);
  if (delta < 0) {
    nearest(l, mid, q, best, j + 1);
    if (delta * delta < best[2])
      nearest(mid + 1, r, q, best, j + 1);
  } else {
    nearest(mid + 1, r, q, best, j + 1);
    if (delta * delta < best[2])
      nearest(l, mid, q, best, j + 1);
  }
}
// Preserve file order for checkpoint signatures and propagate exceptions
// after leaving OpenMP. Never throw across a parallel region.
template <class F> void parallelViews(int count, int threads, F fn) {
  std::vector<std::exception_ptr> failures(count);
#pragma omp parallel for num_threads(threads) schedule(dynamic)
  for (int i = 0; i < count; i++) {
    try {
      if (cancelled)
        throw Failure(130, "Cancelled");
      fn(i);
    } catch (...) {
      failures[i] = std::current_exception();
    }
  }
  for (auto &failure : failures)
    if (failure)
      std::rethrow_exception(failure);
}
// Fibonacci directions give near-uniform coverage without a pole seam.
// The fixed prefix stays in the exported PLY and counts against the cap.
void addBackground(Scene &scene, const Options &o) {
  if (!o.background)
    return;
  require(scene.s.size() + o.background <= size_t(o.cap),
          "Background and sparse seeds exceed --max-gaussians");
  float extent2 = 1;
  for (auto &view : scene.views)
    extent2 = std::max(extent2, dot(view.cam.t, view.cam.t));
  for (auto &s : scene.s)
    extent2 = std::max(extent2, dot(triple(s.p), triple(s.p)));
  float radius = 2.5f * sqrtf(extent2);
  float scale = logf(radius * .9f * sqrtf(12.566370614f / o.background));
  scene.background = o.background;
  scene.s.insert(scene.s.begin(), o.background, State{});
  for (int i = 0; i < o.background; ++i) {
    float y = 1 - 2 * (i + .5f) / o.background;
    float r = radius * sqrtf(1 - y * y);
    double angle = 2.399963229728653 * i;
    auto &p = scene.s[i].p;
    put(p, {r * float(cos(angle)), radius * y, r * float(sin(angle))});
    p[3] = p[4] = p[5] = scale;
    p[6] = 1;
    p[10] = 3;
  }
}
Scene readScene(const fs::path &root, const Options &o,
                const MotionPrior &motion) {
  vio::Rig rig;
  Scene scene;
  auto model = root / "sparse" / "0";
  auto &s = scene.s;
  for (auto name : {"points3D.txt", "cameras.txt", "images.txt"})
    scene.identity += fingerprint(model / name);
  std::ifstream points(model / "points3D.txt"), cams(model / "cameras.txt"),
      imgs(model / "images.txt");
  std::string line;
  std::vector<int> observers;
  while (record(points, line)) {
    State a{};
    std::istringstream in(line);
    int64_t id;
    require(bool(in >> id >> a.p[0] >> a.p[1] >> a.p[2]) &&
                s.size() < size_t(o.cap),
            "Invalid or excessive seeds");
    for (int j = 0; j < 3; j++) {
      int rgb;
      require(bool(in >> rgb) && rgb >= 0 && rgb <= 255 && fabsf(a.p[j]) < 1e7,
              "Bad seed");
      a.p[11 + j] = (rgb / 255.f - .5f) / .282094792f;
    }
    a.p[6] = 1;
    a.p[10] = float(log(o.opacity / (1 - o.opacity)));
    float error;
    int first = -1;
    if (in >> error)
      in >> first;
    if (o.vio)
      rig.points.emplace(id, vio::Vec{a.p[0], a.p[1], a.p[2]});
    observers.push_back(first);
    s.push_back(a);
  }
  require(!s.empty(), "No sparse seeds");
  std::map<int, Camera> intr;
  int w = 0;
  while (record(cams, line)) {
    Camera c{};
    std::string type;
    int id, h;
    float fy;
    std::istringstream in(line);
    require(bool(in >> id >> type >> c.w >> h >> c.f >> fy >> c.cx >> c.cy) &&
                type == "PINHOLE" && h == c.w && h >= 16 && h <= 4096 &&
                (!w || h == w) && fy == c.f && fy > 0,
            "Expected uniform square pinholes");
    w = h;
    intr[id] = c;
  }
  std::map<int, V> centers;
  std::vector<std::string> paths;
  std::map<std::string, bool> split;
  std::map<std::string, int> captures;
  while (record(imgs, line)) {
    int id, cam;
    float q;
    V v, t;
    std::string name;
    std::istringstream in(line);
    require(bool(in >> id >> q >> v.x >> v.y >> v.z >> t.x >> t.y >> t.z >>
                 cam >> name) &&
                fabsf(q * q + dot(v, v) - 1) < .0001f,
            "Invalid image pose");
    auto c = intr.at(cam);
    c.t = t;
    for (int j = 0; j < 3; j++)
      c.r[j] = rotate(q, v * -1, axis(j));
    centers[id] = (c.r[0] * t.x + c.r[1] * t.y + c.r[2] * t.z) * -1;
    scene.origin = scene.origin + centers[id];
    bool eval = name.starts_with("cam") && name.substr(4, 6) == "/eval-";
    require(name.find_first_not_of("camevltrinfpg0123456789-./") ==
                    std::string::npos &&
                name.find("..") == std::string::npos &&
                name.starts_with("cam") && name.find('/') == 4 &&
                name.rfind('/') == 4 &&
                (eval || name.substr(4, 7) == "/train-"),
            "Invalid staged image name");
    auto stamp = name.substr(eval ? 10 : 11);
    require(split.emplace(stamp, eval).first->second == eval,
            "Timestamp leakage");
    // Overlapping cube faces at one timestamp provide no additional baseline.
    scene.capture.push_back(
        captures.emplace(stamp, int(captures.size())).first->second);
    (eval ? scene.test : scene.train).push_back(int(paths.size()));
    paths.push_back(name);
    scene.views.push_back({c, {}, eval});
    require(bool(std::getline(imgs, line)), "Missing observation line");
    if (o.vio && !eval)
      rig.append(name, paths.size() - 1, q, v, std::move(line));
  }
  require(!scene.train.empty() && !scene.test.empty() &&
              uint64_t(w) * w * paths.size() <=
                  (o.hostMiB ? (uint64_t(o.hostMiB) << 20) / sizeof(Pixel)
                             : 1200000000ULL),
          "Missing split or image cache too large");
  std::vector<std::string> hashes(paths.size());
  parallelViews(int(paths.size()), std::min(12, o.threads), [&](int i) {
    auto &view = scene.views[i];
    view.pixels.resize(w * w);
    for (bool mask : {false, true}) {
      auto path = root / (mask ? "masks" : "images") / paths[i];
      hashes[i] += fingerprint(path);
      decode(path, w, view.pixels, mask);
    }
  });
  for (auto &hash : hashes)
    scene.identity += hash;
  if (o.vio) {
    scene.identity += "vio2";
    try {
      scene.odometry = rig.refine(scene, motion);
    } catch (const std::runtime_error &e) {
      scene.odometry = {{"applied", false}, {"reason", e.what()}};
    }
    rig = {};
  }
  scene.origin = scene.origin * (1.f / paths.size());
  std::vector<float> ds;
  for (auto &a : s) {
    auto d = triple(a.p) - scene.origin;
    ds.push_back(dot(d, d));
  }
  auto mid = ds.begin() + ds.size() / 2;
  std::nth_element(ds.begin(), mid, ds.end());
  scene.scale = sqrtf(*mid);
  // A long camera path inflates global scene radius even when subjects
  // stay nearby. Bound Adam step sizes using observed point distances.
  ds.clear();
  for (size_t i = 0; i < s.size(); i++) {
    auto found = centers.find(observers[i]);
    if (found == centers.end())
      continue;
    V d = triple(s[i].p) - found->second;
    ds.push_back(dot(d, d));
  }
  if (!ds.empty()) {
    auto lowerQuartile = ds.begin() + ds.size() / 4;
    std::nth_element(ds.begin(), lowerQuartile, ds.end());
    if (scene.scale > 4 * sqrtf(*lowerQuartile) && *lowerQuartile > 1e-12f) {
      scene.scale = sqrtf(*lowerQuartile);
      for (auto &view : scene.views) {
        auto &c = view.cam;
        V origin = (c.r[0] * c.t.x + c.r[1] * c.t.y + c.r[2] * c.t.z) * -1;
        V pos = (origin - scene.origin) * (1 / scene.scale);
        if (scene.path.empty() ||
            dot(pos - scene.path.back(), pos - scene.path.back()) > 1e-8f)
          scene.path.push_back(pos);
      }
    }
  }
  require(scene.scale > 1e-6f && std::isfinite(scene.scale), "Bad scene scale");
  for (auto &a : s)
    put(a.p, (triple(a.p) - scene.origin) * (1 / scene.scale));
  build(s.begin(), s.end());
  for (auto &a : s) {
    std::array<float, 3> nn{.01f, .01f, .01f};
    nearest(s.begin(), s.end(), a, nn);
    float d = o.paper ? (nn[0] + nn[1] + nn[2]) / 3 : nn[0];
    a.p[3] = a.p[4] = a.p[5] =
        logf(limit(sqrtf(d) * (o.paper ? 1.f : .8f), .0005f, .08f));
  }
  for (auto &view : scene.views) {
    auto &c = view.cam;
    c.t = (c.t + V{dot(c.r[0], scene.origin), dot(c.r[1], scene.origin),
                   dot(c.r[2], scene.origin)}) *
          (1 / scene.scale);
  }
  scene.names = std::move(paths);
  addBackground(scene, o);
  return scene;
}
// On long translations, prevent large free-floating ellipsoids from
// occluding the sampled camera path. Work in normalized space.
void constrain(Scene &scene, int threads) {
  if (scene.path.empty())
    return;
  auto &s = scene.s;
#pragma omp parallel for num_threads(threads)
  for (int i = scene.background; i < int(s.size()); i++) {
    auto &a = s[i];
    V x = triple(a.p);
    float nearest2 = 100;
    for (auto center : scene.path) {
      V d = x - center;
      nearest2 = std::min(nearest2, dot(d, d));
    }
    if (nearest2 < .01f) {
      a.p[10] = -10;
      continue;
    }
    float maximum = logf(.12f * sqrtf(nearest2));
    for (int k = 3; k < 6; k++)
      if (a.p[k] > maximum) {
        a.p[k] = maximum;
        a.m[k] = 0;
        a.v[k] = 0;
      }
  }
}
// Split along the largest local axis. Rank by mean screen-position
// gradient so the capacity limit is independent of COLMAP point order.
void refine(std::vector<State> &s, int cap, int fixed, bool enhanced) {
  auto prune = [enhanced](const State &a) {
    if (enhanced && a.maxRadius > .16f && a.seen >= 2 &&
        a.mass < .5f * a.seen && (!a.diverse || a.p[10] < -3))
      return true;
    return a.p[10] < -5.3f || std::max({a.p[3], a.p[4], a.p[5]}) > -.7f;
  };
  s.erase(std::remove_if(s.begin() + fixed, s.end(), prune), s.end());
  require(int(s.size()) > fixed, "All splats pruned");
  int n = int(s.size()), add = std::min(cap - n, (n - fixed) / 5);
  std::vector<int> order(n - fixed);
  std::iota(order.begin(), order.end(), fixed);
  auto score = [&](int i) {
    if (enhanced && !s[i].diverse)
      return 0.f;
    return s[i].score / std::max(1.f, s[i].seen);
  };
  std::partial_sort(order.begin(), order.begin() + add, order.end(),
                    [&](int a, int b) { return score(a) > score(b); });
  s.reserve(n + add);
  for (int j = 0; j < add && score(order[j]) > 2e-7f; j++) {
    auto &a = s[order[j]];
    int dim = int(std::max_element(a.p + 3, a.p + 6) - a.p - 3);
    float size = expf(a.p[3 + dim]);
    bool split = size > .008f;
    auto delta = rotate(a.p[6], triple(a.p + 7), axis(dim)) *
                 (size * (split ? .62f : .35f));
    State b{};
    std::copy_n(a.p, D, b.p);
    put(b.p, triple(a.p) + delta);
    if (split) {
      put(a.p, triple(a.p) - delta);
      a.p[3 + dim] -= .43f;
      b.p[3 + dim] -= .43f;
      a.updates = 0;
      std::fill_n(a.m, D, 0.f);
      std::fill_n(a.v, D, 0.f);
    }
    a.p[10] = b.p[10] = logf(sqrtf(1 + expf(a.p[10])) - 1);
    s.push_back(b);
  }
  for (auto &a : s) {
    a.score = a.seen = a.mass = a.maxRadius = 0;
    a.diverse = a.firstView = 0;
  }
}
int writePly(const Scene &scene, const Options &o, const Geometry &geometry) {
  std::vector<V> normals;
  std::vector<float> classes;
  if (!o.classesDir.empty())
    classes.resize(scene.s.size());
  int count = 0;
  if (geometry.metricMaps) {
    normals.resize(scene.s.size());
#pragma omp parallel for num_threads(o.threads) reduction(+ : count)
    for (int i = scene.background; i < int(scene.s.size()); ++i) {
      if (!classes.empty())
        classes[i] = float(geometry.classify(triple(scene.s[i].p)));
      normals[i] = geometry.normal(triple(scene.s[i].p));
      count += dot(normals[i], normals[i]) > .5f;
    }
  }
  auto path = o.work / "native.ply";
  std::ofstream out(path, std::ios::binary);
  out << "ply\nformat binary_little_endian 1.0\nelement vertex "
      << scene.s.size() << "\n";
  auto field = [&](std::string name) {
    out << "property float " << name << "\n";
  };
  for (auto name :
       {"x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2"})
    field(name);
  for (int j = 0; j < 45; j++)
    field("f_rest_" + std::to_string(j));
  for (auto name : {"opacity", "scale_0", "scale_1", "scale_2", "rot_0",
                    "rot_1", "rot_2", "rot_3"})
    field(name);
  if (!classes.empty())
    field("class_id");
  out << "end_header\n";
  for (auto &a : scene.s) {
    float row[62]{};
    put(row, triple(a.p) * scene.scale + scene.origin);
    if (!normals.empty())
      put(row + 3, normals[&a - scene.s.data()]);
    put(row + 6, triple(a.p + 11));
    for (int j = 0; j < 3; j++) {
      for (int k = 0; k < 15; k++)
        row[9 + 15 * j + k] = a.p[14 + k * 3 + j];
      row[55 + j] = a.p[3 + j] + logf(scene.scale);
    }
    row[54] = a.p[10];
    std::copy_n(a.p + 6, 4, row + 58);
    out.write((char *)row, sizeof row);
    if (!classes.empty())
      out.write(reinterpret_cast<const char *>(&classes[&a - scene.s.data()]),
                sizeof(float));
  }
  out.close();
  require(bool(out), "PLY write failed");
  std::ifstream in(path, std::ios::binary);
  verifyPly(in, scene.s.size(), !classes.empty());
  in.close();
  publish(path, o);
  return count;
}
std::string signature(const Scene &scene, const Options &o) {
  auto key = Json::array(
      {"S360-7-1b", o.paper, o.gyroAlign, o.gaussian, o.exposure,
       av_crc(av_crc_get_table(AV_CRC_32_IEEE_LE), 0,
              reinterpret_cast<const uint8_t *>(scene.confidence.data()),
              scene.confidence.size() * sizeof(float)),
       o.enhanced, o.resetInterval, scene.identity, o.iterations, o.cap,
       o.opacity, scene.scale, scene.origin.x, scene.origin.y, scene.origin.z});
  if (o.background)
    key.push_back(o.background);
  if (o.geometry)
    key.push_back(Json::array({"geometry-v2", o.depthLoss}));
  return key.dump();
}
uint32_t checksum(const Scene &scene, int step) {
  auto table = av_crc_get_table(AV_CRC_32_IEEE_LE);
  auto crc = av_crc(table, uint32_t(step),
                    reinterpret_cast<const uint8_t *>(scene.exposure.data()),
                    scene.exposure.size() * sizeof(Exposure));
  return av_crc(table, crc, reinterpret_cast<const uint8_t *>(scene.s.data()),
                scene.s.size() * sizeof(State));
}
// Counter-based shuffle: the epoch and seed determine the complete permutation.
void checkpoint(const Scene &scene, int step, const Options &o) {
  auto name = "step-" + std::to_string(step) + ".s360";
  auto temp = o.work / (name + ".partial");
  std::ofstream out(temp, std::ios::binary);
  out << signature(scene, o) << '\n' << step << " " << scene.s.size() << '\n';
  out.write((char *)scene.s.data(), scene.s.size() * sizeof(State));
  out.write((char *)scene.exposure.data(),
            scene.exposure.size() * sizeof(Exposure));
  uint32_t crc = checksum(scene, step);
  out.write((char *)&crc, sizeof(crc));
  out.close();
  require(bool(out), "Checkpoint write failed");
  fs::rename(temp, o.work / name);
}
int restore(Scene &scene, const Options &o) {
  if (o.resume.empty())
    return 0;
  std::ifstream in(o.resume, std::ios::binary);
  std::string header;
  int step, n;
  require(std::getline(in, header) && header == signature(scene, o) &&
              bool(in >> step >> n) && step > 0 && step <= o.iterations &&
              n > scene.background && n <= o.cap && in.get() == '\n',
          "Incompatible checkpoint");
  scene.s.resize(n);
  uint32_t crc;
  require(in.read((char *)scene.s.data(), n * sizeof(State)) &&
              in.read((char *)scene.exposure.data(),
                      scene.exposure.size() * sizeof(Exposure)) &&
              in.read((char *)&crc, sizeof(crc)) &&
              crc == checksum(scene, step) && in.peek() == EOF,
          "Invalid checkpoint checksum or length");
  for (auto &a : scene.s) {
    for (int j = 0; j < D; j++)
      require(std::isfinite(a.p[j] + a.m[j] + a.v[j]) && a.v[j] >= 0,
              "Bad checkpoint state");
  }
  return step;
}
// Full-resolution held-out metric, with a bounded 11-row rolling cache.
// Use the same rounded RGB bytes as PSNR, including in the reference build.
double structural(const std::vector<uint8_t> &rgb, const View &view) {
  int w = view.cam.w;
  std::vector<Moments> cache(11 * w);
  double total = 0;
  int64_t count = 0;
  for (int h = 0; h < 3; h++) {
    for (int y = -5; y < w; y++) {
      int row = y + 5;
      if (row < w) {
        for (int x = 0; x < w; x++) {
          Moments m;
          for (int d = std::max(-5, -x); d <= std::min(5, w - 1 - x); d++) {
            int j = row * w + x + d;
            if (view.pixels[j].m) {
              Moments p;
              p.add(rgb[3 * j + h] / 255.f, channel(view.pixels[j], h));
              combine(m, p, gaussian(d));
            }
          }
          cache[(row % 11) * w + x] = m;
        }
      }
      if (y < 0)
        continue;
      for (int x = 0; x < w; x++)
        if (view.pixels[y * w + x].m) {
          Moments m;
          for (int d = std::max(-5, -y); d <= std::min(5, w - 1 - y); d++)
            combine(m, cache[((y + d) % 11) * w + x], gaussian(d));
          double u = m.x / m.n, v = m.y / m.n;
          double score = (2 * u * v + .0001) *
                         (2 * (m.xy / m.n - u * v) + .0009) /
                         ((u * u + v * v + .0001) *
                          ((m.xx + m.yy) / m.n - u * u - v * v + .0009));
          total += std::clamp(score, -1., 1.);
          count++;
        }
    }
  }
  return total / count;
}
Json evaluate(Engine &e, Scene &scene, const Options &o, int step) {
  std::vector<double> scores(scene.test.size()), ssim(scores.size());
  // Serialize GPU draws and bound simultaneous RGB conversions by memory.
  int w = scene.views[0].cam.w;
  int batch = std::clamp(int((256ull << 20) / (size_t(w) * w * 15)), 1,
                         std::min(8, o.threads));
  for (int base = 0; base < int(scene.test.size()); base += batch) {
    int nBatch = std::min(batch, int(scene.test.size()) - base);
    std::vector<std::vector<V>> images(nBatch);
    for (int j = 0; j < nBatch; j++)
      e.draw(scene.test[base + j],
             {int(scene.s.size()), step,
              (o.paper ? (step < 1000   ? 1
                          : step < 2000 ? 4
                          : step < 3000 ? 9
                                        : 16)
                       : bands(step)),
              0, 0, 0, 1, o.enhanced},
             &images[j]);
    parallelViews(nBatch, nBatch, [&](int jView) {
      int index = base + jView;
      auto &image = images[jView];
      auto &v = scene.views[scene.test[index]];
      std::vector<uint8_t> rgb(image.size() * 3);
      double err = 0;
      int n = 0;
      for (size_t j = 0; j < image.size(); j++)
        for (int h = 0; h < 3; h++) {
          float x = channel(image[j], h);
          require(std::isfinite(x), "Invalid render");
          int value = int(limit(x * 255 + .5f, 0, 255));
          rgb[3 * j + h] = uint8_t(value);
          if (v.pixels[j].m) {
            double d = value / 255. - channel(v.pixels[j], h);
            err += d * d;
            n++;
          }
        }
      require(n > 0, "Empty evaluation mask");
      double db = -10 * log10(std::max(1e-12, err / n));
      scores[index] = db;
      ssim[index] = structural(rgb, v);
      png(o.work / ("render-" + std::to_string(index) + ".png"), w, rgb.data());
    });
  }
  double psnr = std::accumulate(scores.begin(), scores.end(), 0.);
  return {{"masked_ssim",
           std::accumulate(ssim.begin(), ssim.end(), 0.) / scores.size()},
          {"per_view_ssim", ssim},
          {"masked_psnr", psnr / scene.test.size()},
          {"per_view", scores}};
}
} // namespace
Json NativeTrainer::train(const Options &o, const Json &sfm) {
  try {
    auto begin = Clock::now();
    fs::create_directories(o.work);
    if (!o.fromRig)
      stage(o.preview, sfm);
    const auto rig = o.fromRig ? o.input : o.preview / "input";
    // Run opt-in workers before loading all RGB views or allocating CUDA
    // training buffers. User paths travel as JSON, never as shell text.
    auto worker = [&](const std::string &name, const char *source,
                      const fs::path &model, const fs::path &dir) {
      Json args = Json::array(
          {utf8(fs::absolute(rig)), utf8(fs::absolute(dir)), "--model",
           utf8(fs::absolute(model)), "--device",
           o.cuda ? (name == "depth" ? "cuda:" : "") + std::to_string(o.gpu)
                  : "cpu"});
      std::ofstream script(o.preview / (name + ".py"), std::ios::binary);
      script << "import sys, json\nsys.argv = [sys.argv[0]] + json.load(open('"
             << name << "-args.json', encoding='utf8'))\n"
             << source;
      script.close();
      std::ofstream config(o.preview / (name + "-args.json"), std::ios::binary);
      config << args.dump();
      config.close();
      require(bool(script) && bool(config), "Cannot prepare model worker");
      runProcess(o, o.modelPython, name, "-I " + name + ".py", 7);
    };
    if (!o.depthModel.empty())
      worker("depth", depthWorker, o.depthModel, o.depthDir);
    if (!o.labelModel.empty())
      worker("labels", labelWorker, o.labelModel, o.classesDir);
    auto motion = readMotion(o);
    auto scene = readScene(rig, o, motion);
    auto &s = scene.s;
    int aligned = o.gyroAlign ? alignGyro(scene, motion) : 0;
    Geometry geometry;
    if (o.geometry)
      geometry.build(scene.views, s, scene.background);
    if (!o.depthDir.empty()) {
      std::vector<float> depth(384 * 384);
      Json labels;
      if (!o.classesDir.empty()) {
        std::ifstream file(o.classesDir / "classes.json");
        require(bool(file), "Missing classes.json");
        labels = Json::parse(file);
        require(labels.is_object() && labels.contains("0"),
                "Invalid class table");
      }
      for (auto &map : geometry.maps) {
        auto index = map.view - scene.views.data();
        auto file = o.depthDir / scene.names.at(index);
        file.replace_extension(".f32");
        std::ifstream in(file, std::ios::binary);
        require(bool(in.read(reinterpret_cast<char *>(depth.data()),
                             depth.size() * sizeof(float))) &&
                    in.peek() == EOF &&
                    std::all_of(depth.begin(), depth.end(),
                                [](float d) { return d >= 0 && d <= 81; }),
                "Missing or invalid 384x384 outdoor depth");
        scene.identity += fingerprint(file);
        if (!o.classesDir.empty()) {
          auto mask = o.classesDir / scene.names.at(index);
          mask.replace_extension(".u8");
          std::ifstream input(mask, std::ios::binary);
          map.labels.resize(384 * 384);
          require(bool(input.read(reinterpret_cast<char *>(map.labels.data()),
                                  map.labels.size())) &&
                      input.peek() == EOF,
                  "Missing or invalid class mask");
          std::array<bool, 256> used{};
          for (auto id : map.labels)
            used[id] = true;
          for (unsigned i = 0; i < 256; i++)
            if (used[i])
              require(labels.contains(std::to_string(i)) &&
                          labels.at(std::to_string(i)).is_string(),
                      "Unmapped class ID");
          scene.identity += fingerprint(mask);
        }
        int cells = map.addDepth(depth);
        geometry.metricCells += cells;
        geometry.metricMaps += cells > 0;
      }
      require(geometry.metricMaps > 0,
              "No outdoor maps agree with sparse depths");
    }
    if (o.depthLoss > 0) {
      static_assert(priorSide == Geometry::side);
      for (auto &map : geometry.maps) {
        auto &v = scene.views.at(map.view - scene.views.data());
        v.depth.assign(map.inverse.begin(), map.inverse.end());
      }
    }
    scene.exposure.resize(scene.views.size());
    scene.confidence.assign(scene.views.size(), 1.f);
    {

      for (int i : scene.train) {
        auto &name = scene.names[i];
        auto pos = name.find("frame-");
        if (o.sensors && !motion.bins.empty() && pos != std::string::npos) {
          auto us = name.substr(pos + 6);
          if (us.size() > 4 && us.size() <= 22 && us.ends_with(".png") &&
              us.find_first_not_of("0123456789") == us.size() - 4)
            scene.confidence[i] = motion.weight(std::stod(us) / 1e6);
        }
      }
    }
    int start = restore(scene, o);
    std::unique_ptr<Engine> engine;
#ifdef S360_CUDA
    if (o.cuda)
      engine = gpu(scene.views, o.cap, o.cacheMiB);
#endif
    if (!engine)
      engine = cpu(scene.views, o.threads);
    if (!start)
      constrain(scene, o.threads);
    engine->load(s);
    double prep = ms(begin);
    auto train = Clock::now();
    double densify = 0, io = 0;
    int last = o.stop ? std::min(o.stop, o.iterations) : o.iterations;
    require(last >= start, "Checkpoint past requested step");
    std::vector<int> order;
    for (int step = start + 1; step <= last; step++) {
      int epoch = (step - 1) / int(scene.train.size()),
          index = (step - 1) % int(scene.train.size());
      if (index == 0 || order.empty()) {
        order = scene.train;
        std::mt19937 rng(42 + epoch);
        std::shuffle(order.begin(), order.end(), rng);
      }
      int stride = 1;
      int w = scene.views[order[index]].cam.w;
      if (o.paper && o.cuda && step < o.iterations && w >= 128 && w % 4 == 0)
        stride = step <= 250 ? 4 : step <= 500 ? 2 : 1;
      engine->draw(order[index],
                   {int(s.size()), step,
                    (o.paper ? (step < 1000   ? 1
                                : step < 2000 ? 4
                                : step < 3000 ? 9
                                              : 16)
                             : bands(step)),
                    .0012f * powf(.05f, float(step) / o.iterations),
                    scene.background,
                    float(o.depthLoss) * powf(.1f, float(step) / o.iterations),
                    stride, o.enhanced, scene.capture[order[index]],
                    scene.exposure[order[index]], o.gaussian, o.exposure,
                    scene.confidence[order[index]]},
                   nullptr);
      if (o.exposure)
        scene.exposure[order[index]] = engine->fitted;
      if (o.enhanced) {
        if (o.resetInterval && step % o.resetInterval == 0 &&
            step <= o.iterations * .65) {
          engine->save(s);
          for (int i = scene.background; i < int(s.size()); ++i)
            if (s[i].p[10] > -4.59512f) {
              s[i].p[10] = -4.59512f;
              s[i].m[10] = s[i].v[10] = 0;
            }
          engine->load(s);
        }
      }
      if (step >= 200 && step % 150 == 50 && step <= o.iterations * .82) {
        auto t = Clock::now();
        engine->save(s);
        constrain(scene, o.threads);
        if (o.geometry && (step - 200) % 600 == 0)
          geometry.apply(s, scene.background, o.threads, step >= 800);
        refine(s, o.cap, scene.background, o.enhanced);
        engine->load(s);
        densify += ms(t);
      }
      if (step % 500 == 0 || step == last || cancelled) {
        auto t = Clock::now();
        engine->save(s);
        checkpoint(scene, step, o);
        io += ms(t);
        std::cerr << "Step " << step << " splats " << s.size() << " elapsed "
                  << ms(train) << " ms\n";
        if (cancelled)
          throw Failure(130, "Stopped after checkpoint");
      }
    }
    Json result = {
        {"trainer", "native"},
        {"backend", o.cuda ? "cuda" : "cpu"},
        {"iterations", last},
        {"resumed_at", start},
        {"gaussians", s.size()},
        {"background_splats", scene.background},
        {"train_ms", ms(train)},
        {"setup_ms", prep},
        {"normalization_scale", scene.scale},
        {"protected_centers", scene.path.size()},
        {"densify_ms", densify},
        {"checkpoint_ms", io},
        {"peak_intersections", engine->peakPairs},
        {"gyro_aligned_captures", aligned},
        {"paper_schedule", o.paper},
        {"gaussian_ssim", o.gaussian},
        {"exposure", o.exposure},
        {"motion_weighted_views",
         std::count_if(scene.confidence.begin(), scene.confidence.end(),
                       [](float x) { return x < 1; })},
        {"enhanced", o.enhanced},
        {"reset_interval", o.enhanced ? o.resetInterval : 0},
        {"training_views", scene.train.size()},
        {"held_out_views", scene.test.size()},
        {"paused", last < o.iterations}};
    if (o.cuda) {
      result["gpu_ms"] = engine->times;
      result["image_cache"] = {{"requested_mib", o.cacheMiB},
                               {"bytes", engine->cacheBytes},
                               {"uploads", engine->uploads},
                               {"upload_bytes", engine->uploadBytes}};
    }
    if (o.geometry)
      result["geometry"] = {{"depth_loss_initial", o.depthLoss},
                            {"anchors", geometry.anchors},
                            {"training_maps", geometry.maps.size()},
                            {"metric_maps", geometry.metricMaps},
                            {"metric_cells", geometry.metricCells},
                            {"depth_updates", geometry.corrections},
                            {"rejected", geometry.rejected},
                            {"shrunk", geometry.shrunk}};
    if (o.vio)
      result["vio"] = scene.odometry;
    if (last == o.iterations) {
      auto evalStart = Clock::now();
      result["evaluation"] = evaluate(*engine, scene, o, last);
      result["evaluation_ms"] = ms(evalStart);
      auto exportStart = Clock::now();
      if (!o.classesDir.empty()) {
        auto dest = o.output;
        dest += ".classes.json";
        fs::create_directories(fs::absolute(dest).parent_path());
        auto table = o.classesDir / "classes.json";
        if (!fs::exists(dest))
          fs::copy_file(table, dest);
        require(fingerprint(dest) == fingerprint(table),
                "Conflicting output class table");
      }
      // Camera origins in the exact coordinate frame written to the PLY.
      std::ofstream poses(o.work / "camera-centers.csv");
      std::map<double, std::string> track;
      poses << "image,x,y,z\n" << std::setprecision(10);
      for (size_t i = 0; i < scene.views.size(); i++) {
        auto &c = scene.views[i].cam;
        auto center =
            scene.origin -
            (c.r[0] * c.t.x + c.r[1] * c.t.y + c.r[2] * c.t.z) * scene.scale;
        auto &name = scene.names[i];
        auto pos = name.find("frame-");
        if (name.starts_with("cam0/") && pos != std::string::npos &&
            name.ends_with(".png") && name.size() > pos + 10 &&
            name.find_first_not_of("0123456789", pos + 6) == name.size() - 4) {
          double time = std::stod(name.substr(pos + 6)) / 1e6;
          std::ostringstream row;
          row << std::setprecision(14) << time;
          for (auto v : {center, c.r[2], c.r[1] * -1})
            row << ' ' << v.x << ' ' << v.y << ' ' << v.z;
          track.emplace(time, row.str());
        }
        poses << scene.names[i] << ',' << center.x << ',' << center.y << ','
              << center.z << '\n';
      }
      poses.close();
      require(bool(poses), "Cannot write camera centers");
      auto views = o.output;
      views += ".views";
      require(o.overwrite || !fs::exists(views), "Existing .views file");
      int normalCount = writePly(scene, o, geometry);
      if (!track.empty()) {
        std::ofstream file(views);
        for (auto &[time, row] : track)
          file << row << '\n';
        file.close();
        require(bool(file), "Cannot write .views");
      }
      if (o.geometry)
        result["geometry"]["normals"] = normalCount;
      result["bytes"] = fs::file_size(o.output);
      result["ply_sha256"] = fingerprint(o.output);
      result["export_ms"] = ms(exportStart);
    }
    result["process_ms"] = ms(begin);
    return result;
  } catch (const Failure &) {
    throw;
  } catch (const std::exception &e) {
    throw Failure(6, e.what());
  }
}
} // namespace s360
