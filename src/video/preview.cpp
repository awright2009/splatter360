#include "splatter360/dataset.hpp"
#include "splatter360/projection.hpp"
#include <algorithm>
#include <array>
#include "splatter360/timing.hpp"
#include <deque>
#include <future>
#include <fstream>
#include <thread>
extern "C" {
#include <libavutil/hwcontext.h>
}
#ifdef S360_CUDA
#include <nvtx3/nvToolsExt.h>
#endif
namespace s360 {
namespace {
struct Free {
  void operator()(AVCodecContext *c) const { avcodec_free_context(&c); }
  void operator()(AVPacket *p) const { av_packet_free(&p); }
  void operator()(AVFrame *f) const { av_frame_free(&f); }
  void operator()(AVBufferRef *b) const { av_buffer_unref(&b); }
};
template <class T> using Owner = std::unique_ptr<T, Free>;
struct Frame {
  int64_t us;
  Owner<AVFrame> pixels;
};
struct Decoder {
  AVStream *stream;
  Owner<AVCodecContext> ctx;
  std::deque<Frame> queue;
  int64_t previous = AV_NOPTS_VALUE;
  int count = 0;
  Decoder(AVStream *s, AVBufferRef *hw, int threads) : stream(s) {
    const AVCodec *codec = avcodec_find_decoder(s->codecpar->codec_id);
    if (!codec)
      throw Failure(7, "Missing HEVC decoder");
    ctx.reset(avcodec_alloc_context3(codec));
    if (!ctx)
      throw Failure(7, "Decoder allocation");
    check(avcodec_parameters_to_context(ctx.get(), s->codecpar), 4,
          "Decoder parameters");
    ctx->pkt_timebase = s->time_base;
    ctx->thread_count = hw ? 1 : std::clamp(threads / 2, 1, 8);
    if (hw) {
      ctx->hw_device_ctx = av_buffer_ref(hw);
      if (!ctx->hw_device_ctx)
        throw Failure(7, "CUDA reference failed");
      ctx->extra_hw_frames = 8;
      ctx->get_format = [](AVCodecContext *, const AVPixelFormat *p) {
        for (; *p != AV_PIX_FMT_NONE; ++p)
          if (*p == AV_PIX_FMT_CUDA)
            return *p;
        return AV_PIX_FMT_NONE;
      };
    }
    check(avcodec_open2(ctx.get(), codec, nullptr), hw ? 7 : 4, "Open HEVC");
  }
  void send(AVPacket *pkt) {
    check(avcodec_send_packet(ctx.get(), pkt), 4, "Send video packet");
    for (;;) {
      Owner<AVFrame> f(av_frame_alloc());
      if (!f)
        throw Failure(7, "Frame allocation");
      int rc = avcodec_receive_frame(ctx.get(), f.get());
      if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF)
        return;
      check(rc, 4, "Decode HEVC");
      if (f->decode_error_flags || f->flags & AV_FRAME_FLAG_CORRUPT)
        throw Failure(4, "Corrupt frame");
      if (f->best_effort_timestamp == AV_NOPTS_VALUE)
        throw Failure(4, "Missing presentation timestamp");
      auto us = av_rescale_q(f->best_effort_timestamp, stream->time_base,
                             AVRational{1, 1000000});
      if (us <= previous)
        throw Failure(4, "Non-monotone presentation timestamp");
      previous = us;
      ++count;
      if (queue.size() >= 24)
        throw Failure(4, "Excessive inter-track skew");
      queue.push_back({us, std::move(f)});
    }
  }
};
Source planes(AVFrame *f, bool hw) {
  if (f->width != packed || f->height != face ||
      f->colorspace != AVCOL_SPC_BT709 || f->color_range != AVCOL_RANGE_JPEG ||
      f->chroma_location != AVCHROMA_LOC_LEFT)
    throw Failure(4, "Unsupported color or image geometry");
  auto p = f->data;
  auto s = f->linesize;
  if (hw) {
    if (f->format != AV_PIX_FMT_CUDA || !f->hw_frames_ctx ||
        reinterpret_cast<AVHWFramesContext *>(f->hw_frames_ctx->data)
                ->sw_format != AV_PIX_FMT_NV12)
      throw Failure(7, "Expected NVDEC NV12 hardware surface");
    return {p[0], p[1], p[1] + 1, s[0], s[1], s[1], 2};
  }
  if (f->format != AV_PIX_FMT_YUV420P && f->format != AV_PIX_FMT_YUVJ420P)
    throw Failure(4, "Expected planar YUV420");
  return {p[0], p[1], p[2], s[0], s[1], s[2], 1};
}
struct Projector {
  const Options &o;
  std::vector<uint8_t> rgb;
  double kernel = 0, write = 0, projectTime = 0;
  uint64_t bytes = 0;
#ifdef S360_CUDA
  std::unique_ptr<GpuRenderer> gpu;
#endif
  // Bound uncompressed storage and propagate encoder errors before publishing.
  std::deque<std::future<void>> writes;
  void drain(size_t keep = 0) {
    auto start = Clock::now();
    while (writes.size() > keep) {
      writes.front().get();
      writes.pop_front();
    }
    write += ms(start);
  }
  explicit Projector(const Options &opts) : o(opts) {
#ifdef S360_CUDA
    if (o.cuda)
      gpu = std::make_unique<GpuRenderer>();
#endif
  }
  void render(Source a, Source b, Rig r, const fs::path &path) {
    auto t = Clock::now();
    rgb.resize(size_t(r.width) * r.height * 3);
#ifdef S360_CUDA
    if (gpu) {
      nvtxRangePushA("project and download");
      kernel += gpu->render(a, b, r, rgb.data());
      nvtxRangePop();
    } else
#endif
    {
      std::atomic<int> row = 0;
      std::vector<std::jthread> pool;
      for (int i = 0; i < o.threads; i++)
        pool.emplace_back([&] {
          for (int line; (line = row.fetch_add(8)) < r.height && !cancelled;)
            for (int y = line; y < std::min(line + 8, r.height); ++y)
              for (int x = 0; x < r.width; x++)
                sample(a, b, r, x, y, &rgb[3 * (y * r.width + x)]);
        });
    }
    if (cancelled)
      throw Failure(130, "Cancelled");
    projectTime += ms(t);
    t = Clock::now();
    if (path.empty())
      return;
    if (o.dataset) {
      drain(std::min(4, o.threads) - 1);
      t = Clock::now();
      bytes += rgb.size();
      fs::create_directories(path.parent_path());
      writes.push_back(std::async(
          std::launch::async, [path, width = r.width, data = std::move(rgb)] {
            png(path, width, data.data());
          }));
      write += ms(t);
      return;
    }
    if (fs::exists(path) && (!o.overwrite || fs::equivalent(path, o.input)))
      throw Failure(2, "Preview already exists");
    std::ofstream out(path, std::ios::binary);
    out << "P6\n" << r.width << ' ' << r.height << "\n255\n";
    out.write((char *)rgb.data(), rgb.size());
    out.close();
    if (!out)
      throw Failure(7, "Cannot write preview");
    bytes += rgb.size();
    write += ms(t);
  }
};
} // namespace
Json preview(AVFormatContext &f, const Options &o, std::vector<int> ids) {
  auto begin = Clock::now();
  fs::create_directories(o.preview);
  auto rate = f.streams[ids[0]]->avg_frame_rate;
  if (rate.num <= 0 || rate.den <= 0)
    throw Failure(4, "No nominal frame rate");
  double period = 1000000. / av_q2d(rate);
  double seconds = o.duration ? o.duration : 1. / o.fps;
  if (f.duration <= 0 || o.start * 1e6 >= f.duration)
    throw Failure(4, "Start outside clip");
  auto estimate = (std::ceil(std::min(seconds, f.duration / 1e6) * o.fps) + 1) *
                  3. * o.width * o.width * (o.views + 2);
  if (estimate > fs::space(o.preview).available)
    throw Failure(7, "Insufficient space for previews");
  Owner<AVBufferRef> hw;
  if (o.cuda) {
    AVBufferRef *raw = nullptr;
    AVDictionary *opts = nullptr;
    av_dict_set(&opts, "current_ctx", "1", 0);
    int r = av_hwdevice_ctx_create(&raw, AV_HWDEVICE_TYPE_CUDA,
                                   std::to_string(o.gpu).c_str(), opts, 0);
    av_dict_free(&opts);
    hw.reset(raw);
    check(r, 7, "Shared CUDA context");
  }
  Decoder a(f.streams[ids[0]], hw.get(), o.threads),
      b(f.streams[ids[1]], hw.get(), o.threads);
  Projector renderer(o);
  Dataset dataset(o);

  int droppedA = 0, droppedB = 0, pairs = 0, selected = 0;
  int64_t skew = 0;
  auto origin = f.start_time == AV_NOPTS_VALUE ? 0 : f.start_time;
  Json samples = Json::array();
  bool done = false;
  auto pair = [&] {
    while (!done && !a.queue.empty() && !b.queue.empty()) {
      auto &x = a.queue.front();
      auto &y = b.queue.front();
      auto policy = pair_pts(x.us, y.us, period);
      if (policy != Pairing::match) {
        if (policy == Pairing::drop_first) {
          a.queue.pop_front();
          ++droppedA;
        } else {
          b.queue.pop_front();
          ++droppedB;
        }
        continue;
      }
      skew = std::max<int64_t>(skew, std::abs(x.us - y.us));
      ++pairs;
      double elapsed = double(x.us - origin) / 1e6 - o.start;
      if (elapsed >= seconds) {
        done = true;
        break;
      }
      if (elapsed + 1e-7 >= selected / o.fps) {
        Source first = planes(x.pixels.get(), o.cuda),
               second = planes(y.pixels.get(), o.cuda);
        std::string stem = "frame-" + std::to_string(x.us);
        if (o.dataset) {
          renderer.render(first, second, rig(-1, 6, 256), {});
          if (dataset.select(renderer.rgb, x.us)) {
            for (int i = 0; i < 6; i++)
              renderer.render(first, second, rig(i, 6, o.width),
                              o.preview / "images" /
                                  ("cam" + std::to_string(i)) /
                                  (stem + ".png"));
            dataset.frames.push_back(
                {{"prefix", stem}, {"pts_us", {x.us, y.us}}});
          }
        } else
          for (int i = -1; i < o.views; i++) {
            auto r = rig(i, o.views, i < 0 ? 2 * o.width : o.width);
            renderer.render(first, second, r,
                            o.preview /
                                (stem +
                                 (i < 0 ? "-pano" : "-v" + std::to_string(i)) +
                                 ".ppm"));
          }
        if (!o.dataset)
          samples.push_back({{"prefix", stem}, {"pts_us", {x.us, y.us}}});
        ++selected;
        if (!o.duration)
          done = true;
      }
      a.queue.pop_front();
      b.queue.pop_front();
    }
  };
  double demuxMs = 0, decodeMs = 0;
  auto send = [&](Decoder &d, AVPacket *packet) {
    auto t = Clock::now();
    d.send(packet);
    decodeMs += ms(t);
  };
  Owner<AVPacket> pkt(av_packet_alloc());
  if (!pkt)
    throw Failure(7, "Packet allocation");
  while (!done) {
    auto t = Clock::now();
    int rc = av_read_frame(&f, pkt.get());
    demuxMs += ms(t);
    if (rc == AVERROR_EOF) {
      send(a, nullptr);
      send(b, nullptr);
      pair();
      if (!done) {
        droppedA += int(a.queue.size());
        droppedB += int(b.queue.size());
        for (auto d : {&a, &b})
          if (d->stream->nb_frames > 0 && d->count < d->stream->nb_frames)
            throw Failure(4, "Incomplete video track");
      }
      break;
    }
    check(rc, 4, "Read packet");
    if (pkt->stream_index == ids[0])
      send(a, pkt.get());
    if (pkt->stream_index == ids[1])
      send(b, pkt.get());
    av_packet_unref(pkt.get());
    pair();
  }
  if (!selected)
    throw Failure(4, "No synchronized images in requested interval");
  int candidates = selected;
  if (o.dataset) {
    renderer.drain();
    dataset.finish();
    samples = dataset.frames;
    selected = int(samples.size());
    if (selected < 3)
      throw Failure(
          5,
          "Too few distinct frames for SfM. Check translation and exposure.");
  }
  return {
      {"candidates", candidates},
      {"backend", o.cuda ? "NVDEC+CUDA" : "CPU"},
      {"decoded", {a.count, b.count}},
      {"pairs", pairs},
      {"selected", selected},
      {"perspective_views", selected * o.views},
      {"projection_downloads", o.cuda ? selected * o.views + candidates : 0},
      {"projection_download_bytes",
       o.cuda ? renderer.bytes + (o.dataset ? candidates * 98304ULL : 0) : 0},
      {"decode_api_ms", decodeMs},
      {"demux_api_ms", demuxMs},
      {"max_skew_us", skew},
      {"dropped", {droppedA, droppedB}},
      {"timestamps", samples},
      {"views", o.views},
      {"view_width", o.width},
      {"focal_px", 1 / rig(0, o.views, o.width).invF},
      {"rgb_bytes", renderer.bytes},
      {"kernel_ms", renderer.kernel},
      {"projection_including_transfer_ms", renderer.projectTime},
      {"write_ms", renderer.write},
      {"total_ms", ms(begin)},
      {"demux_bytes", f.pb->bytes_read}};
}
} // namespace s360
