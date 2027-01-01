#include "splatter360/dataset.hpp"
#include "splatter360/mask.hpp"
#include <fstream>
#include <algorithm>
#include <map>
namespace s360 {
void png(const fs::path &path, int width, const uint8_t *pixels, bool gray) {
  const auto codec = avcodec_find_encoder(AV_CODEC_ID_PNG);
  if (!codec)
    throw Failure(7, "PNG encoder unavailable");
  struct Encoder {
    AVCodecContext *ctx;
    AVFrame *frame = av_frame_alloc();
    AVPacket *packet = av_packet_alloc();
    ~Encoder() {
      avcodec_free_context(&ctx);
      av_frame_free(&frame);
      av_packet_free(&packet);
    }
  } e{avcodec_alloc_context3(codec)};
  auto c = e.ctx;
  auto f = e.frame;
  if (!c || !f || !e.packet)
    throw Failure(7, "PNG allocation");
  c->width = c->height = f->width = f->height = width;
  c->pix_fmt = gray ? AV_PIX_FMT_GRAY8 : AV_PIX_FMT_RGB24;
  c->compression_level = 1;
  c->time_base = {1, 1};
  c->thread_count = 1;
  check(avcodec_open2(c, codec, nullptr), 7, "PNG encoder");
  f->format = c->pix_fmt;
  f->data[0] = const_cast<uint8_t *>(pixels);
  f->linesize[0] = width * (gray ? 1 : 3);
  check(avcodec_send_frame(c, f), 7, "PNG send");
  check(avcodec_receive_packet(c, e.packet), 7, "PNG encode");
  std::ofstream out(path, std::ios::binary);
  out.write((char *)e.packet->data, e.packet->size);
  out.close();
  if (!out)
    throw Failure(7, "Cannot write " + utf8(path));
}
// Compare the equatorial belt of a 256x128 panorama to the last accepted
// sample.
bool Dataset::select(const std::vector<uint8_t> &rgb, int64_t pts) {
  std::vector<int> luma;
  double diff = 0, sharp = 0, mean = 0;
  for (int i = 32 * 256; i < 96 * 256; ++i) {
    int y = (rgb[i * 3] + 2 * rgb[i * 3 + 1] + rgb[i * 3 + 2]) / 4;
    if (!last.empty())
      diff += abs(y - last[luma.size()]);
    if (i % 256)
      sharp += abs(y - luma.back());
    luma.push_back(y);
    mean += y;
  }
  diff /= luma.size();
  sharp /= luma.size();
  mean /= luma.size();
  std::string reason = "accepted";
  if (o.fixed)
    reason = "fixed";
  else if (mean < 5 || mean > 250)
    reason = "exposure";
  else if (!last.empty() && diff < 2)
    reason = "redundant";
  else if (sharp < 1 && skipped < 3)
    reason = "blur";
  bool keep = reason == "accepted" || reason == "fixed";
  decisions.push_back({{"pts_us", pts},
                       {"reason", reason},
                       {"mean", mean},
                       {"edge", sharp},
                       {"change", diff}});
  if (!keep) {
    ++skipped;
    return false;
  }
  skipped = 0;
  // Contrast-normalized equatorial thumbnail. Store no additional images.
  std::array<float, 128> signature{};
  double energy = 0;
  for (int y = 0; y < 8; ++y)
    for (int x = 0; x < 16; ++x) {
      float sum = 0;
      for (int dy = 0; dy < 8; ++dy)
        for (int dx = 0; dx < 16; ++dx)
          sum += luma[(y * 8 + dy) * 256 + x * 16 + dx];
      float v = sum / 128.f - float(mean);
      energy += v * v;
      signature[y * 16 + x] = v;
    }
  for (auto &v : signature)
    v /= float(std::max(1., sqrt(energy)));
  signatures.push_back(signature);
  last = std::move(luma);
  return true;
}
void Dataset::finish() {
  auto root = o.preview;
  auto save = [&](const char *file, Json value) {
    std::ofstream out(root / file);
    out << value.dump(2);
    out.close();
    if (!out)
      throw Failure(7, "Manifest write failed");
  };
  Json cameras = Json::array();
  double f = o.width / (2 * tan(50. * pi / 180));
  ExclusionCone cone(o.coneYaw, o.conePitch, o.coneRadius);
  std::vector<uint8_t> mask(o.width * o.width);
  for (int i = 0; i < 6; ++i) {
    auto r = rig(i, 6, o.width);
    std::string prefix = "cam" + std::to_string(i) + "/";
    Json c = {{"image_prefix", prefix},
              {"camera_model_name", "PINHOLE"},
              {"camera_params", {f, f, o.width * .5, o.width * .5}}};
    if (!i)
      c["ref_sensor"] = true;
    else {
      double h = (i < 4 ? -i : i == 4 ? -1 : 1) * double(pi) / 4;
      c["cam_from_rig_rotation"] = {cos(h), i >= 4 ? sin(h) : 0.,
                                    i < 4 ? sin(h) : 0., 0.};
      c["cam_from_rig_translation"] = {0, 0, 0};
    }
    cameras.push_back(c);
    fs::create_directories(root / "masks" / prefix);
    for (int y = 0; y < o.width; y++)
      for (int x = 0; x < o.width; x++) {
        auto d = direction(r, x, y);
        double len = sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
        bool invalid = d.y / len > cos(o.nadir * pi / 180) ||
                       fabs(d.z) / len < sin(o.seam * pi / 180) ||
                       cone.contains(d, len);
        mask[y * o.width + x] = invalid ? 0 : 255;
      }
    if (std::none_of(mask.begin(), mask.end(), [](uint8_t v) { return v; }))
      throw Failure(2, "Mask covers an entire face. Reduce exclusion angles.");
    auto base = root / ("mask" + std::to_string(i) + ".png");
    png(base, o.width, mask.data(), true);
    for (auto &frame : frames) {
      auto out = root / "masks" / prefix /
                 (frame["prefix"].get<std::string>() + ".png.png");
      std::error_code ec;
      fs::create_hard_link(base, out, ec);
      if (ec)
        fs::copy_file(base, out);
    }
  }
  save("rig.json", Json::array({Json{{"cameras", cameras}}}));
  std::ofstream pairs(root / "pairs.txt");
  int count = 0, loopPairs = 0;
  if (signatures.size() != frames.size())
    throw Failure(7, "Missing retrieval signatures");
  for (int i = 1; i < int(frames.size()); i++) {
    auto pair = [&](int j, bool loop) {
      for (int a = 0; a < 6; a++)
        for (int b = 0; b < 6; b++) {
          if (a != b && (loop || (a < 4 && b < 4 && abs(a - b) == 2) ||
                         (a >= 4 && b >= 4)))
            continue;
          pairs << "cam" << a << "/" << frames[j]["prefix"].get<std::string>()
                << ".png cam" << b << "/"
                << frames[i]["prefix"].get<std::string>() << ".png\n";
          ++count;
        }
    };
    for (int j = std::max(0, i - 3); j < i; j++)
      pair(j, false);
    if (i > 3)
      pair(0, true);
    // Retrieve up to two distinct earlier places, including reverse traversals.
    // COLMAP geometrically verifies these candidates before bundle adjustment.
    if (i < 9) continue;
    struct Hit { double score; int frame, turn; };
    std::vector<Hit> hits;
    for (int j = 1; j <= i - 8; ++j) {
      Hit best{.72, -1, 0};
      for (int turn = 0; turn < 4; ++turn) {
        double score = 0;
        for (int p = 0; p < 128; ++p)
          score += signatures[i][p] *
                   signatures[j][(p & ~15) + ((p + turn * 4) & 15)];
        if (score > best.score) best = {score, j, turn};
      }
      if (best.frame >= 0) hits.push_back(best);
    }
    std::sort(hits.begin(), hits.end(), [](auto a, auto b) {
      return a.score > b.score;
    });
    int first = -1;
    for (auto h : hits) {
      if (first >= 0 && abs(first - h.frame) < 6) continue;
      for (int b = 0; b < 6; ++b) {
        int a = b < 4 ? (b + h.turn) % 4 : b;
        pairs << "cam" << a << "/" << frames[h.frame]["prefix"].get<std::string>()
              << ".png cam" << b << "/" << frames[i]["prefix"].get<std::string>()
              << ".png\n";
        ++count;
        ++loopPairs;
      }
      if (first >= 0) break;
      first = h.frame;
    }
  }
  pairs.close();
  if (!pairs)
    throw Failure(7, "Pair list write failed");
  save("manifest.json", {{"adapter", "H24-5888-v2"},
                         {"source", utf8(o.input.filename())},
                         {"frames", frames},
                         {"candidate_pairs", count},
                         {"revisit_candidate_pairs", loopPairs},
                         {"selection", decisions},
                         {"cameras", cameras},
                         {"nadir_deg", o.nadir},
                         {"exclude_cone_deg", {o.coneYaw, o.conePitch, o.coneRadius}},
                         {"seam_deg", o.seam}});
}
} // namespace s360
