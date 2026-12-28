#include "splatter360/app.hpp"
#include <cmath>
#include <cstring>
namespace s360 {
static Json tags(const AVDictionary *d) {
  Json j = Json::object();
  const AVDictionaryEntry *e = nullptr;
  while ((e = av_dict_iterate(d, e)))
    j[e->key] = e->value;
  return j;
}
static std::string ratio(AVRational r) {
  return std::to_string(r.num) + "/" + std::to_string(r.den);
}
static Json pts(int64_t n) {
  return n == AV_NOPTS_VALUE ? Json(nullptr) : Json(n);
}
static std::string str(const char *s) { return s ? s : "unknown"; }
struct GoProMax2 final : IVideoFormat {
  std::vector<int> decodePlan(const AVFormatContext &f) const override {
    std::vector<int> v;
    for (unsigned i = 0; i < f.nb_streams; ++i) {
      auto c = f.streams[i]->codecpar;
      if (c->codec_type == AVMEDIA_TYPE_VIDEO &&
          c->codec_id == AV_CODEC_ID_HEVC && c->width == 5888 &&
          c->height == 1920 &&
          (c->format == AV_PIX_FMT_YUV420P || c->format == AV_PIX_FMT_YUVJ420P))
        v.push_back(i);
    }
    return v;
  }
  bool probe(const AVFormatContext &f) const override {
    auto fw = av_dict_get(f.metadata, "firmware", nullptr, 0);
    return fw && std::strncmp(fw->value, "H24.", 4) == 0 &&
           decodePlan(f).size() == 2;
  }
  std::string describe() const override { return "GoPro MAX2 H24 dual HEVC"; }
  Json projectionModel() const override {
    return {{"packing", "EAC candidate"},
            {"version", "H24-5888-v2"},
            {"calibration", "experimental"}};
  }
  Json metadata(const AVFormatContext &f) const override {
    return tags(f.metadata);
  }
};
Input openVideo(const Options &o) {
  if (!fs::is_regular_file(o.input))
    throw Failure(3, "Expected a local video file");
  auto path = utf8(fs::absolute(o.input));
  AVFormatContext *p = avformat_alloc_context();
  if (!p)
    throw Failure(7, "Cannot allocate demuxer");
  p->interrupt_callback = {[](void *) -> int { return cancelled.load(); },
                           nullptr};
  AVDictionary *opts = nullptr;
  av_dict_set(&opts, "protocol_whitelist", "file", 0);
  av_dict_set(&opts, "format_whitelist", "mov,mp4,m4a,3gp,3g2,mj2", 0);
  int r = avformat_open_input(&p, path.c_str(), nullptr, &opts);
  av_dict_free(&opts);
  Input f(p);
  check(r, 3, "Open ISO BMFF");
  check(avformat_find_stream_info(f.get(), nullptr), 3, "Stream info");
  return f;
}
Json inspect(const AVFormatContext &f) {
  GoProMax2 format;
  if (!format.probe(f))
    throw Failure(3, "Unsupported layout. Expected H24 firmware and two "
                     "5888x1920 8-bit HEVC streams");
  Json out = {{"format", f.iformat->name},
              {"adapter", format.describe()},
              {"duration_us", pts(f.duration)},
              {"tags", format.metadata(f)},
              {"video_indices", format.decodePlan(f)},
              {"projection", format.projectionModel()},
              {"ffmpeg", av_version_info()},
              {"streams", Json::array()}};
  for (unsigned i = 0; i < f.nb_streams; i++) {
    auto s = f.streams[i];
    auto c = s->codecpar;
    char fourcc[AV_FOURCC_MAX_STRING_SIZE]{};
    av_fourcc_make_string(fourcc, c->codec_tag);
    Json j = {{"index", i},
              {"id", s->id},
              {"type", str(av_get_media_type_string(c->codec_type))},
              {"codec", avcodec_get_name(c->codec_id)},
              {"fourcc", fourcc},
              {"profile", str(avcodec_profile_name(c->codec_id, c->profile))},
              {"time_base", ratio(s->time_base)},
              {"start_pts", pts(s->start_time)},
              {"duration_ts", pts(s->duration)},
              {"avg_frame_rate", ratio(s->avg_frame_rate)},
              {"r_frame_rate", ratio(s->r_frame_rate)},
              {"frames", s->nb_frames},
              {"tags", tags(s->metadata)}};
    if (c->codec_type == AVMEDIA_TYPE_VIDEO) {
      auto pf = static_cast<AVPixelFormat>(c->format);
      auto desc = av_pix_fmt_desc_get(pf);
      j.update(Json{
          {"width", c->width},
          {"height", c->height},
          {"pixel_format", str(av_get_pix_fmt_name(pf))},
          {"bit_depth", desc ? desc->comp[0].depth : 0},
          {"color_range", str(av_color_range_name(c->color_range))},
          {"primaries", str(av_color_primaries_name(c->color_primaries))},
          {"transfer", str(av_color_transfer_name(c->color_trc))},
          {"matrix", str(av_color_space_name(c->color_space))},
          {"chroma", str(av_chroma_location_name(c->chroma_location))},
          {"sar", ratio(s->sample_aspect_ratio.num ? s->sample_aspect_ratio
                                                   : c->sample_aspect_ratio)}});
      auto sd = av_packet_side_data_get(
          c->coded_side_data, c->nb_coded_side_data, AV_PKT_DATA_DISPLAYMATRIX);
      j["rotation"] = nullptr;
      if (sd && sd->size >= 9 * sizeof(int32_t)) {
        int32_t m[9];
        std::memcpy(m, sd->data, sizeof m);
        j["display_matrix"] = m;
        double a = av_display_rotation_get(m);
        if (std::isfinite(a))
          j["rotation"] = a;
      }
    } else if (c->codec_type == AVMEDIA_TYPE_AUDIO) {
      j["sample_rate"] = c->sample_rate;
      j["channels"] = c->ch_layout.nb_channels;
    }
    out["streams"].push_back(j);
  }
  return out;
}
} // namespace s360