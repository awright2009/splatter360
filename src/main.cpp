#include "splatter360/trainer.hpp"
#include <cstdlib>
#include "sam3_worker.hpp"
#include "splatter360/dataset.hpp"
#include <algorithm>
#include <charconv>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#include <psapi.h>
#else
#include <sys/resource.h>
#include <sys/utsname.h>
#include <unistd.h>
#endif
#ifdef S360_CUDA
#include <cuda_runtime.h>
#include <nvtx3/nvToolsExt.h>
#endif
namespace s360 {
static uint64_t peak() {
#ifdef _WIN32
  PROCESS_MEMORY_COUNTERS p{};
  return GetProcessMemoryInfo(GetCurrentProcess(), &p, sizeof p)
             ? p.PeakWorkingSetSize
             : 0;
#else
  rusage u{};
  getrusage(RUSAGE_SELF, &u);
  return u.ru_maxrss * 1024ULL;
#endif
}
Json hardware(Options &o) {
  Json h = {{"logical_threads", std::thread::hardware_concurrency()},
            {"storage_available_bytes",
             fs::space(fs::absolute(o.input).parent_path()).available}};
#ifdef _WIN32
  MEMORYSTATUSEX m{};
  m.dwLength = sizeof m;
  GlobalMemoryStatusEx(&m);
  h["os"] = "Windows x64";
  h["ram_bytes"] = m.ullTotalPhys;
  h["ram_free_bytes"] = m.ullAvailPhys;
  char cpu[512]{};
  DWORD len = sizeof cpu;
  if (!RegGetValueA(HKEY_LOCAL_MACHINE,
                    "HARDWARE\\DESCRIPTION\\System\\CentralProcessor\\0",
                    "ProcessorNameString", RRF_RT_REG_SZ, nullptr, cpu, &len))
    h["cpu"] = cpu;
#else
  utsname os{};
  uname(&os);
  h["os"] = std::string(os.sysname) + " " + os.release;
  h["ram_bytes"] = uint64_t(sysconf(_SC_PHYS_PAGES)) * sysconf(_SC_PAGE_SIZE);
  std::ifstream cpu("/proc/cpuinfo");
  std::string l;
  while (std::getline(cpu, l))
    if (l.starts_with("model name")) {
      h["cpu"] = l.substr(l.find(':') + 1);
      break;
    }
#endif
  std::string why = "CPU-only build";
#ifdef S360_CUDA
  if (o.device != "cpu") {
    int n = 0;
    auto rc = cudaGetDeviceCount(&n);
    if (rc == cudaSuccess)
      rc = o.gpu < n ? cudaSetDevice(o.gpu) : cudaErrorInvalidDevice;
    cudaDeviceProp d{};
    size_t freeB = 0, total = 0;
    if (rc == cudaSuccess)
      rc = cudaGetDeviceProperties(&d, o.gpu);
    if (rc == cudaSuccess)
      rc = cudaMemGetInfo(&freeB, &total);
    if (rc == cudaSuccess) {
      int driver = 0, runtime = 0;
      cudaDriverGetVersion(&driver);
      cudaRuntimeGetVersion(&runtime);
      h["gpu"] = {{"name", d.name},
                  {"ordinal", o.gpu},
                  {"cc", d.major * 10 + d.minor},
                  {"free_bytes", freeB},
                  {"total_bytes", total},
                  {"driver_api", driver},
                  {"runtime", runtime}};
      o.cuda = true;
    } else
      why = cudaGetErrorString(rc);
  }
#endif
  if (!o.cuda && o.device == "cuda")
    throw Failure(7, why);
  if (!o.cuda && o.device == "auto") {
    h["fallback"] = why;
    std::cerr << "CPU fallback: " << why << '\n';
  }
  h["device"] = o.cuda ? "cuda" : "cpu";
  return h;
}
std::string fingerprint(const fs::path &path) {
  std::ifstream in(path, std::ios::binary);
  std::unique_ptr<AVSHA, decltype(&av_free)> ctx(av_sha_alloc(), av_free);
  if (!ctx || av_sha_init(ctx.get(), 256))
    throw Failure(7, "SHA256 unavailable");
  std::vector<uint8_t> buf(1 << 20);
  while (in && !cancelled) {
    in.read((char *)buf.data(), buf.size());
    av_sha_update(ctx.get(), buf.data(), in.gcount());
  }
  if (cancelled)
    throw Failure(130, "Cancelled");
  if (!in.eof())
    throw Failure(3, "Hash read failed");
  uint8_t out[32];
  av_sha_final(ctx.get(), out);
  std::ostringstream s;
  for (auto b : out)
    s << std::hex << std::setw(2) << std::setfill('0') << int(b);
  return s.str();
}
static Options parse(const std::vector<std::string> &args) {
  Options o;
  for (size_t i = 1; i < args.size(); i++) {
    auto key = args[i];
    auto value = [&]() {
      if (++i >= args.size() || args[i].empty())
        throw Failure(2, "Missing value for " + key);
      return args[i];
    };
    auto num = [&](auto &v, double lo, double hi) {
      auto s = value();
      auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), v);
      if (ec != std::errc{} || ptr != s.data() + s.size() ||
          !(v >= lo && v <= hi))
        throw Failure(2, "Invalid " + key);
    };
    if (key == "-i")
      o.input = fs::u8path(value());
    else if (key == "-o")
      o.output = fs::u8path(value());
    else if (key == "--dataset-dir") {
      if (!o.preview.empty())
        throw Failure(2, "Choose one output directory");
      o.dataset = true;
      o.preview = fs::u8path(value());
    } else if (key == "--colmap")
      o.colmap = fs::u8path(value());
    else if (key == "--mapper") {
      auto mode = value();
      if (mode != "incremental" && mode != "global")
        throw Failure(2, "Expected incremental or global mapper");
      o.globalMapper = mode == "global";
    } else if (key == "--from-rig")
      o.fromRig = true;
    else if (key == "--resume")
      o.resume = fs::u8path(value());
    else if (key == "--stop-after")
      num(o.stop, 1, 1000000);
    else if (key == "--paper-schedule")
      o.paper = true;
    else if (key == "--vio")
      o.vio = true;
    else if (key == "--gyro-align")
      o.gyroAlign = o.sensors = true;
    else if (key == "--motion")
      o.sensors = true;
    else if (key == "--sensor-video")
      o.sensorVideos.push_back(fs::u8path(value()));
    else if (key == "--ssim")
      o.gaussian = true;
    else if (key == "--exposure")
      o.exposure = true;
    else if (key == "--enhanced")
      o.enhanced = true;
    else if (key == "--reset-interval") {
      num(o.resetInterval, 0, 1000000);
      o.enhanced = true;
    } else if (key == "--depth-loss") {
      num(o.depthLoss, 0, 1);
      o.geometry = true;
    } else if (key == "--depth-anything")
      o.depthModel = fs::u8path(value());
    else if (key == "--yolo")
      o.labelModel = fs::u8path(value());
    else if (key == "--model-python")
      o.modelPython = fs::u8path(value());
    else if (key == "--classes-dir")
      o.classesDir = fs::u8path(value());
    else if (key == "--depth-dir") {
      o.depthDir = fs::u8path(value());
      o.geometry = true;
    } else if (key == "--geometry")
      o.geometry = true;
    else if (key == "--initial-opacity")
      num(o.opacity, .001, .95);
    else if (key == "--trainer")
      o.trainer = fs::u8path(value());
    else if (key == "--background-splats")
      num(o.background, 256, 65536);
    else if (key == "--host-cache-mib")
      num(o.hostMiB, 1, 262144);
    else if (key == "--cache-mib")
      num(o.cacheMiB, 1, 18432);
    else if (key == "--iterations")
      num(o.iterations, 1, 1000000);
    else if (key == "--max-gaussians")
      num(o.cap, 1000, 10000000);
    else if (key == "--adaptive")
      o.fixed = false;
    else if (key == "--sfm-size")
      num(o.sfm, 64, 4096);
    else if (key == "--sfm" || key == "--ba") {
      auto mode = value();
      if (mode != "auto" && mode != (key == "--sfm" ? "perspective" : "ceres"))
        throw Failure(
            2, "Only perspective SfM and Ceres are validated in this build");
    } else if (key == "--fixed" || key == "--no-adaptive")
      o.fixed = true;
    else if (key == "--sam3")
      o.samModel = fs::u8path(value());
    else if (key == "--sam3-python")
      o.samPython = fs::u8path(value());
    else if (key == "--sam3-prompt")
      o.samPrompts.push_back(value());
    else if (key == "--sam3-threshold") {
      o.samOptions = true;
      num(o.samThreshold, .01, .99);
    } else if (key == "--sam3-padding") {
      o.samOptions = true;
      num(o.samPadding, 0, 32);
    } else if (key == "--nadir")
      num(o.nadir, 0, 70);
    else if (key == "--exclude-cone") {
      if (o.coneRadius)
        throw Failure(2, "Only one --exclude-cone is supported");
      num(o.coneYaw, -180, 180);
      num(o.conePitch, -90, 90);
      num(o.coneRadius, .01, 45);
    } else if (key == "--seam")
      num(o.seam, 0, 10);
    else if (key == "--preview-dir") {
      if (!o.preview.empty())
        throw Failure(2, "Choose one output directory");
      o.preview = fs::u8path(value());
    } else if (key == "--start")
      num(o.start, 0, 86400);
    else if (key == "--duration")
      num(o.duration, .000001, 86400);
    else if (key == "--fps")
      num(o.fps, .01, 30);
    else if (key == "--views")
      num(o.views, 6, 12);
    else if (key == "--view-size")
      num(o.width, 32, 4096);
    else if (key == "--imu")
      o.imu = true;
    else if (key == "--gps")
      o.gps = true;
    else if (key == "--inspect")
      o.inspect = true;
    else if (key == "--device")
      o.device = value();
    else if (key == "--gpu")
      num(o.gpu, 0, 255);
    else if (key == "--threads")
      num(o.threads, 1, 256);
    else if (key == "--quality")
      o.quality = value();
    else if (key == "--profile")
      o.profile = true;
    else if (key == "--verbose")
      o.verbose = true;
    else if (key == "--progress-json")
      o.progress = true;
    else if (key == "--overwrite")
      o.overwrite = true;
    else if (key == "--work-dir")
      o.work = fs::u8path(value());
    else
      throw Failure(2, "Unknown or unsupported option " + key);
  }
  if (o.input.empty() || (!o.inspect && o.output.empty() && o.preview.empty()))
    throw Failure(2, "Specify -i and --inspect, --preview-dir or -o");
  if (!o.output.empty()) {
    if (o.inspect || !o.preview.empty())
      throw Failure(2, "Choose one output mode");
    if (!o.fromRig && o.trainer.empty())
      if (auto p = std::getenv("SPLATTER360_TRAINER"))
        o.trainer = fs::u8path(p);
    if (!o.fromRig && o.colmap.empty())
      if (auto p = std::getenv("SPLATTER360_COLMAP"))
        o.colmap = fs::u8path(p);
    o.native = o.trainer.empty() || o.trainer == "native";
    if (o.fromRig && (!o.native || !o.colmap.empty()))
      throw Failure(2, "--from-rig uses native training");
    if (!o.fromRig && o.colmap.empty())
      throw Failure(5, "Specify --colmap EXE or use --from-rig");
    o.dataset = true;
    o.preview = o.work;
    if (o.preview.empty()) {
      o.preview = o.output;
      o.preview += ".work";
    }
    auto rel =
        fs::weakly_canonical(fs::absolute(o.output))
            .lexically_relative(fs::weakly_canonical(fs::absolute(o.preview)));
    if (!rel.empty() && *rel.begin() != "..")
      throw Failure(2, "Keep output outside the work directory");
    checkTrainer(o);
  } else if (!o.trainer.empty())
    throw Failure(2, "--trainer requires -o");
  if (!o.resume.empty() && !o.fromRig)
    throw Failure(2, "Resume from staged --from-rig input");
  if (!o.depthModel.empty() || !o.labelModel.empty()) {
    if (!o.native || o.output.empty())
      throw Failure(2, "Model flags require native training");
    if (!o.depthModel.empty()) {
      if (!o.depthDir.empty())
        throw Failure(2, "Choose --depth-anything or cached --depth-dir");
      for (auto name :
           {"config.json", "preprocessor_config.json", "model.safetensors"})
        if (!fs::is_regular_file(o.depthModel / name))
          throw Failure(
              2,
              "--depth-anything needs a local Metric Outdoor Large snapshot");
      o.depthDir = o.preview / "depth";
      o.geometry = true;
    }
    if (!o.labelModel.empty()) {
      if (!o.classesDir.empty())
        throw Failure(2, "Choose --yolo or cached --classes-dir");
      if (!fs::is_regular_file(o.labelModel) ||
          o.labelModel.extension() != ".pt")
        throw Failure(2, "--yolo needs local segmentation weights (.pt)");
      o.classesDir = o.preview / "labels";
    }
    if (!fs::is_regular_file(o.modelPython))
      throw Failure(2, "Supply --model-python pointing to a Python executable");
  } else if (!o.modelPython.empty())
    throw Failure(2, "--model-python requires --depth-anything or --yolo");
  if (!o.classesDir.empty() && o.depthDir.empty())
    throw Failure(2, "Class labels require --depth-anything or --depth-dir");

  if (o.vio && o.gyroAlign)
    throw Failure(2, "Use --vio or --gyro-align separately");
  if (o.vio && o.fromRig && o.sensorVideos.empty())
    throw Failure(2, "VIO requires --sensor-video for staged rigs");
  if (!o.sensorVideos.empty()) {
    if (!o.fromRig)
      throw Failure(2, "--sensor-video requires --from-rig");
    if (!o.vio)
      o.sensors = true;
  } else if (o.fromRig && o.sensors)
    throw Failure(2, "Specify --sensor-video for a staged rig");
  if (o.enhanced)
    o.gaussian = o.exposure = true;
  if (!o.native && (o.vio || o.paper || o.sensors || o.gaussian || o.exposure ||
                    o.enhanced || o.fromRig || !o.resume.empty() || o.stop ||
                    o.background || o.geometry))
    throw Failure(2, "Native output required");
  if (o.device != "auto" && o.device != "cuda" && o.device != "cpu")
    throw Failure(2, "Invalid device");
  if (o.quality != "draft" && o.quality != "balanced" && o.quality != "high")
    throw Failure(2, "Invalid preset");
  if (o.inspect && !o.preview.empty())
    throw Failure(2, "Choose inspect or preview");
  if (!o.views)
    o.views = o.output.empty() && o.quality == "high" ? 12 : 6;
  if (o.views != 6 && o.views != 12)
    throw Failure(2, "Use 6 or 12 views");
  if (!o.width)
    o.width = o.quality == "draft" ? 768 : o.quality == "high" ? 1920 : 1536;
  if (!o.fps)
    o.fps = o.quality == "draft" ? 1 : o.quality == "high" ? 4 : 2;
  if (!o.threads)
    o.threads = std::clamp(int(std::thread::hardware_concurrency()), 1, 32);
  if (!o.samModel.empty()) {
    if (!o.dataset || o.fromRig || !fs::is_directory(o.samModel))
      throw Failure(2,
                    "--sam3 requires a local model directory and new dataset");
    if (!fs::is_regular_file(o.samPython))
      throw Failure(
          2, "--sam3 requires --sam3-python pointing to a Python executable");
    if (o.samPrompts.empty())
      o.samPrompts = {"person", "bicycle"};
  } else if (!o.samPython.empty() || !o.samPrompts.empty() || o.samOptions)
    throw Failure(2, "SAM 3 options require --sam3 MODEL_DIR");
  if (o.coneRadius && (!o.dataset || o.fromRig))
    throw Failure(2, "--exclude-cone requires a new six-view dataset");
  if (o.globalMapper && o.colmap.empty())
    throw Failure(2, "Global mapping requires --colmap");
  if (!o.colmap.empty() && (!o.dataset || !fs::is_regular_file(o.colmap)))
    throw Failure(2, "Specify --dataset-dir and a valid --colmap executable");
  if (o.dataset) {
    if (!o.sfm)
      o.sfm = o.width;
    if (o.sfm > o.width)
      throw Failure(2, "SfM size exceeds image width");
    if (o.work.empty())
      o.work = o.preview;
    if (o.views != 6 || (!o.duration && o.output.empty()))
      throw Failure(2, "Dataset requires --views 6 and --duration");
    if (fs::exists(o.preview) && !fs::is_empty(o.preview))
      throw Failure(2, "Dataset directory must be empty");
  }
  if ((o.gps || o.imu) && (o.fromRig || o.work.empty()))
    throw Failure(2, "--gps and --imu require a video and work directory");
  return o;
}
static Json maskObjects(const Options &o) {
  Json cfg = {{"model", utf8(fs::absolute(o.samModel))},
              {"device", o.cuda ? "cuda:" + std::to_string(o.gpu) : "cpu"},
              {"prompts", o.samPrompts},
              {"threshold", o.samThreshold},
              {"padding", o.samPadding}};
  auto write = [&](const char *name, const std::string &contents) {
    std::ofstream file(o.preview / name, std::ios::binary);
    file << contents;
    file.close();
    if (!file)
      throw Failure(7, "Cannot prepare SAM 3 worker");
  };
  write("sam3-config.json", cfg.dump());
  write("sam3_masks.py", samWorker);
  double elapsed = runProcess(o, o.samPython, "sam3", "-I sam3_masks.py", 7);
  auto stats = Json::parse(std::ifstream(o.preview / "sam3-result.json"));
  stats["elapsed_ms"] = elapsed;
  return stats;
}

int run(const std::vector<std::string> &a) {
  try {
    if (a.size() == 2 && a[1] == "--version") {
      std::cout << "Splatter360 0.7.2 FFmpeg " << av_version_info() << '\n';
      return 0;
    }
    if (a.size() == 2 && a[1] == "--help") {
      std::cout
          << "splatter360 -i path (-o scene.ply (--colmap EXE | --from-rig) "
             "[--trainer native|EXE] [--resume FILE] [--stop-after N] "
             "[--geometry] [--depth-loss WEIGHT] [--enhanced] [--ssim] "
             "[--exposure] [--paper-schedule] [--motion] [--gyro-align | "
             "--vio] "
             "[--sensor-video FILE] "
             "[--reset-interval N] [--depth-anything LOCAL_DIR | --depth-dir "
             "DIR] "
             "[--yolo LOCAL_SEG.pt | --classes-dir DIR] [--model-python EXE] "
             "[--initial-opacity F] "
             "[--background-splats N] [--cache-mib N] [--host-cache-mib N] "
             "[--iterations N] "
             "[--max-gaussians N] | --inspect "
             "| --dataset-dir "
             "DIR "
             "--duration SEC [--colmap EXE] [--adaptive|--no-adaptive] "
             "[--mapper incremental|global] [--sfm-size N] [--sfm perspective] "
             "[--ba ceres] [--nadir DEG] "
             "[--sam3 MODEL_DIR --sam3-python EXE [--sam3-prompt TEXT] "
             "[--sam3-threshold N] [--sam3-padding PX]] "
             "[--exclude-cone YAW PITCH RADIUS] [--seam DEG] | --preview-dir "
             "DIR [--start SEC] "
             "[--duration SEC] [--fps N] [--views 6|12] [--view-size N] "
             "[--threads N] [--quality draft|balanced|high]) [--device "
             "auto|cpu|cuda] [--gpu N] [--profile] [--progress-json] "
             "[--work-dir DIR] [--gps] [--imu] [--overwrite] [--verbose]\n";
      return 0;
    }
    auto begin = Clock::now();
    auto o = parse(a);
    std::signal(SIGINT, [](int) { cancelled = true; });
    av_log_set_level(o.verbose ? AV_LOG_INFO : AV_LOG_ERROR);
    if (o.fromRig ? !fs::is_directory(o.input) : !fs::is_regular_file(o.input))
      throw Failure(3, "Input is not a local regular file");
    Json result;
    result["settings"] = {
        {"quality", o.quality}, {"threads", o.threads},
        {"start_s", o.start},   {"duration_s", o.duration},
        {"fps", o.fps},         {"requested_device", o.device},
        {"gpu", o.gpu},         {"profile", o.profile}};
    result["hardware"] = hardware(o);
    std::cerr << "Inspecting " << utf8(o.input) << " on "
              << (o.cuda ? "CUDA-capable" : "CPU") << " build\n";
    if (o.fromRig) {
      result["training"] = NativeTrainer{}.train(o, Json{});
    } else {
      auto t = Clock::now();
#ifdef S360_CUDA
      nvtxRangePushA("inspect");
#endif
      auto f = openVideo(o);
      if (!o.output.empty() && !o.duration) {
        o.duration = f->duration / 1e6 - o.start;
        if (o.duration <= 0)
          throw Failure(2, "Specify a valid clip duration");
        result["settings"]["duration_s"] = o.duration;
      }
      result["input"] = inspect(*f);
      result["bytes_read_probe"] = f->pb->bytes_read;
      result["input_bytes"] = fs::file_size(o.input);
      result["timings_ms"]["inspect"] = ms(t);
#ifdef S360_CUDA
      nvtxRangePop();
#endif
      if (o.profile) {
        t = Clock::now();
        result["sha256"] = fingerprint(o.input);
        result["timings_ms"]["hash"] = ms(t);
      }
      if (!o.preview.empty()) {
        auto ids = result["input"]["video_indices"].get<std::vector<int>>();
        std::cerr << "Sampling synchronized views...\n";
        try {
          result["preview"] = preview(*f, o, ids);
        } catch (const Failure &e) {
          if (!o.cuda || o.device != "auto" || e.code != 7 ||
              !fs::is_empty(o.preview))
            throw;
          std::cerr << "GPU unavailable, retrying CPU: " << e.what() << '\n';
          result["hardware"]["fallback"] = e.what();
          result["hardware"]["device"] = "cpu";
          o.cuda = false;
          f = openVideo(o);
          result["preview"] = preview(*f, o, ids);
        }
      }
      if (o.gps)
        result["gps"] = exportTrack(o, true);
      if (o.imu)
        result["imu"] = exportTrack(o, false);
      if (o.dataset)
        result["settings"]["sfm_size"] = o.sfm;
      if (!o.samModel.empty()) {
        f.reset();
        result["sam3"] = maskObjects(o);
      }
      if (!o.colmap.empty()) {
        f.reset();
        result["sfm"] = reconstruct(o);
        if (!o.output.empty())
          result["training"] = o.native
                                   ? NativeTrainer{}.train(o, result["sfm"])
                                   : SpirulaReference{}.train(o, result["sfm"]);
      }
    }
    result["peak_ram_bytes"] = peak();
    result["timings_ms"]["total"] = ms(begin);
    result["event"] =
        result.contains("training") && result["training"].value("paused", false)
            ? "paused"
            : "complete";
    std::string report = result.dump(o.progress ? -1 : 2, ' ', false,
                                     Json::error_handler_t::replace);
    if (!o.work.empty()) {
      fs::create_directories(o.work);
      auto out = o.work / "report.json";
      if (fs::exists(out) && (!o.overwrite || fs::equivalent(out, o.input)))
        throw Failure(2, "Refusing to overwrite report");
      std::ofstream file(out, std::ios::binary);
      file << report << '\n';
      file.close();
      if (!file)
        throw Failure(7, "Cannot write report");
    }
    if (o.profile && o.native) {
      std::ofstream csv(o.work / "profile.csv");
      csv << "stage,elapsed_ms\n";
      auto write = [&](const std::string &name, const Json &j) {
        if (j.is_number())
          csv << name << ',' << j << '\n';
      };
      for (auto &[key, val] : result.at("timings_ms").items())
        write(key, val);
      if (result.contains("preview"))
        write("preview", result.at("preview").at("total_ms"));
      if (result.contains("sfm"))
        for (auto &[key, val] : result.at("sfm").at("timings_ms").items())
          write("sfm." + key, val);
      auto &training = result.at("training");
      for (auto &[key, val] : training.items())
        if (key.ends_with("_ms"))
          write("training." + key.substr(0, key.size() - 3), val);
      if (training.contains("gpu_ms")) {
        int i = 0;
        for (std::string stage :
             {"projection", "sort", "forward", "backward_loss", "optimizer"})
          write("gpu." + stage, training.at("gpu_ms").at(i++));
      }
      csv.close();
      if (!csv)
        throw Failure(7, "Cannot write profile CSV");

      auto &t = result.at("training");
      std::cerr << "Native training (ms)  setup " << t.at("setup_ms")
                << "  training " << t.at("train_ms") << "  evaluation "
                << t.value("evaluation_ms", 0.) << "  export "
                << t.value("export_ms", 0.) << '\n';
    }
    std::cerr << "Wall " << result["timings_ms"]["total"] << " ms, peak RAM "
              << peak() / 1048576 << " MiB\n";
    std::cout << report << std::endl;
    return std::cout ? 0 : 7;
  } catch (const Failure &e) {
    std::cerr << e.what() << '\n';
    return e.code;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 7;
  }
}
} // namespace s360
#ifdef _WIN32
int wmain(int n, wchar_t **a) {
  std::vector<std::string> args;
  for (int i = 0; i < n; i++)
    args.push_back(s360::utf8(a[i]));
  return s360::run(args);
}
#else
int main(int n, char **a) {
  return s360::run(std::vector<std::string>(a, a + n));
}
#endif
