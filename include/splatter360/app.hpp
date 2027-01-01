#pragma once
#include <atomic>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <json.hpp>
#include <memory>
#include <stdexcept>
#include <vector>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/display.h>
#include <libavutil/pixdesc.h>
#include <libavutil/sha.h>
}
namespace s360 {
namespace fs = std::filesystem;
#ifdef S360_EMBED_COLMAP
fs::path currentExecutable();
int runEmbedded(std::vector<std::string> args);
#endif
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
inline std::atomic_bool cancelled = false;
struct Failure : std::runtime_error {
  int code;
  Failure(int c, const std::string &s) : std::runtime_error(s), code(c) {}
};
inline void check(int rc, int code, const char *operation) {
  if (cancelled)
    throw Failure(130, "Cancelled");
  if (rc < 0) {
    char buf[256]{};
    av_strerror(rc, buf, sizeof buf);
    throw Failure(code, std::string(operation) + ": " + buf);
  }
}
inline double ms(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start)
      .count();
}
inline std::string utf8(const fs::path &p) {
  auto u = p.u8string();
  return std::string(u.begin(), u.end());
}
struct Options {
  fs::path input, preview, work, output;
  std::string device = "auto", quality = "balanced";
  bool dataset = false, fixed = false;
  double nadir = 36, seam = 2;
  double coneYaw = 0, conePitch = 0, coneRadius = 0;
  bool embeddedColmap = false;
  fs::path colmap, trainer, resume, samModel, samPython;
  std::vector<std::string> samPrompts;
  double samThreshold = .5;
  int samPadding = 4;
  bool samOptions = false;
  bool fromRig = false, native = false, globalMapper = false;
  int stop = 0;
  fs::path depthDir, classesDir, depthModel, labelModel, modelPython;
  bool geometry = false;
  bool vio = false;
  bool paper = false, gyroAlign = false;
  bool sensors = false, gaussian = false, exposure = false;
  std::vector<fs::path> sensorVideos;
  double depthLoss = .025;
  bool enhanced = false;
  int resetInterval = 3000;
  double opacity = .18;
  int hostMiB = 0;
  int cacheMiB = 2048, background = 0;
  int iterations = 3000, cap = 200000;
  int gpu = 0, threads = 0, views = 0, width = 0, sfm = 0;
  double start = 0, duration = 0, fps = 0;
  bool imu = false, gps = false, inspect = false, profile = false,
       overwrite = false, verbose = false, progress = false, cuda = false;
};
struct Close {
  void operator()(AVFormatContext *p) const { avformat_close_input(&p); }
};
using Input = std::unique_ptr<AVFormatContext, Close>;
struct IVideoFormat {
  virtual bool probe(const AVFormatContext &) const = 0;
  virtual std::string describe() const = 0;
  virtual std::vector<int> decodePlan(const AVFormatContext &) const = 0;
  virtual Json projectionModel() const = 0;
  virtual Json metadata(const AVFormatContext &) const = 0;
  virtual ~IVideoFormat() = default;
};
Input openVideo(const Options &);
Json inspect(const AVFormatContext &);
struct MotionPrior;
MotionPrior readMotion(const Options &);
Json exportTrack(const Options &, bool gps);
Json preview(AVFormatContext &, const Options &, std::vector<int>);
Json hardware(Options &);
} // namespace s360

