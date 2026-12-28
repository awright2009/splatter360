#include "splatter360/trainer.hpp"
#include "splatter360/ply.hpp"
#include <fstream>
#include <map>
#include <sstream>
#include <set>
#ifdef _WIN32
#include <windows.h>
#endif
namespace s360 {

constexpr char digest[] =
    "34c0c75a9d7567f5da3f59e354f05c3b358d8b3c04b13d6bb128a3f7f0ffdd0b";
void ensure(bool ok, const std::string &why) {
  if (!ok)
    throw Failure(6, why);
}
// Camera names carry the split so no pose contributes both train and eval
// views. SfM sees all frames. Only the photometric optimizer is held out.
int stage(const fs::path &root, const Json &sfm) {
  auto input = root / "input", sparse = input / "sparse" / "0";
  ensure(fs::create_directories(sparse), "Training workspace already exists");
  auto &poses = sfm.at("trajectory");
  ensure(poses.size() >= 4,
         "Training requires at least four registered timestamps");
  std::map<std::string, bool> splits;
  int held = 0;
  for (size_t i = 0; i < poses.size(); i++) {
    bool eval = poses.size() < 8 ? i == poses.size() / 2 : i % 8 == 4;
    held += eval;
    splits.emplace("frame-" +
                       std::to_string(poses[i]["pts_us"][0].get<int64_t>()) +
                       ".png",
                   eval);
  }
  for (auto name : {"cameras.txt", "points3D.txt"})
    fs::copy_file(root / "model" / name, sparse / name);
  std::ifstream in(root / "model" / "images.txt");
  std::ofstream out(sparse / "images.txt");
  std::string line;
  std::set<std::string> seen;
  while (std::getline(in, line)) {
    if (cancelled)
      throw Failure(130, "Cancelled");
    if (line.empty() || line[0] == '#')
      continue;
    auto space = line.rfind(' ');
    ensure(space != std::string::npos, "Bad COLMAP image record");
    std::string path = line.substr(space + 1), cam = path.substr(0, 5);
    ensure(cam.size() == 5 && cam.starts_with("cam") && cam[3] >= '0' &&
               cam[3] <= '5' && cam[4] == '/',
           "Unexpected camera");
    auto name = path.substr(5);
    ensure(splits.contains(name) && seen.insert(path).second,
           "Bad or duplicate frame");
    auto renamed = cam + (splits.at(name) ? "eval-" : "train-") + name;
    for (std::string sub : {"images", "masks"}) {
      auto dst = input / sub / renamed;
      auto src = root / sub / (path + (sub == "masks" ? ".png" : ""));
      fs::create_directories(dst.parent_path());
      // This dataset was generated in this workspace and is immutable after
      // mapping.
      std::error_code ec;
      fs::create_hard_link(src, dst, ec);
      if (ec)
        fs::copy_file(src, dst);
    }
    out << line.substr(0, space + 1) << renamed << '\n';
    ensure(bool(std::getline(in, line)), "Missing COLMAP observations");
    out << line << '\n';
  }
  out.close();
  ensure(out && in.eof() && seen.size() == 6 * poses.size(),
         "Training split incomplete");
  return held * 6;
}
void publish(const fs::path &source, const Options &o) {
  auto parent = fs::absolute(o.output).parent_path();
  fs::create_directories(parent);
  auto temp = parent / (o.output.filename().wstring() + L".partial");
  ensure(fs::copy_file(source, temp), "Cannot stage trained PLY");
  try {
    ensure(fingerprint(temp) == fingerprint(source), "PLY transfer mismatch");
    if (cancelled)
      throw Failure(130, "Cancelled");
#ifdef _WIN32
    ensure(MoveFileExW(temp.c_str(), o.output.c_str(),
                       MOVEFILE_WRITE_THROUGH |
                           (o.overwrite ? MOVEFILE_REPLACE_EXISTING : 0)) != 0,
           "Cannot publish output");
#else
    if (o.overwrite)
      fs::rename(temp, o.output);
    else {
      fs::create_hard_link(temp, o.output);
      fs::remove(temp);
    }
#endif
  } catch (...) {
    std::error_code ec;
    fs::remove(temp, ec);
    throw;
  }
}
void checkTrainer(const Options &o) {
  if (!o.native) {
    if (o.device == "cpu")
      throw Failure(7, "Reference training requires a Vulkan GPU. CPU SfM "
                       "remains available separately.");
    if (!fs::is_regular_file(o.trainer) || fingerprint(o.trainer) != digest)
      throw Failure(
          7, "Expected verified Spirula 2026.12.15 Windows Vulkan executable");
  }
  if (o.output.extension() != ".ply" || fs::is_symlink(o.output) ||
      (fs::exists(o.output) &&
       (!o.overwrite || !fs::is_regular_file(o.output) ||
        fs::equivalent(o.output, o.input) ||
        (!o.native && fs::equivalent(o.output, o.trainer)) ||
        (!o.fromRig && fs::equivalent(o.output, o.colmap)))))
    throw Failure(2, "Choose an unused .ply file or specify --overwrite");
  auto partial = o.output;
  partial += ".partial";
  if (fs::exists(partial))
    throw Failure(2, "A partial output already exists");
}
Json SpirulaReference::train(const Options &o, const Json &sfm) {
  try {
    auto t = Clock::now();
    ensure(sfm.at("points").get<uint64_t>() <= uint64_t(o.cap),
           "Sparse seed exceeds --max-gaussians");
    int held = stage(o.preview, sfm);
    double preparation = ms(t);
    std::string args =
        "train 3dgs --data input --data-format colmap --disable-viewer 1 "
        "--keep-viewer-alive 0 --output-dir-prefix results --output-dir-name "
        "run --mask-mode ignore --eval-lpips 0 --save-eval-images 1 "
        "--eval-mode filename --random-init never --steps-per-save -1 "
        "--log-performance 1 --use-ppisp 0 --use-bilateral-grid 0 "
        "--orientation-method none --scene-center none --auto-scale-poses 0 "
        "--cache-images cpu --train-resolution-divisor 1 --sampling-seed 42 "
        "--device " +
        std::to_string(o.gpu) + " --num-iterations " +
        std::to_string(o.iterations) + " --cap-max " + std::to_string(o.cap);
    double wall = runProcess(o, o.trainer, "trainer", args, 6);
    auto root = o.preview / "results" / "run";
    Json run = Json::parse(std::ifstream(root / "run.json"));
    ensure(run.at("status") == "completed" &&
               run.at("final_step") == o.iterations &&
               run.at("final_checkpoint") == true &&
               run.at("backend") == "vulkan",
           "Trainer did not finish");
    auto count = run.at("num_splats").get<uint64_t>();
    ensure(count > 0 && count <= uint64_t(o.cap), "Invalid Gaussian count");
    Json metrics = Json::parse(std::ifstream(root / "metrics.json"));
    Json averages;
    for (std::string key : {"psnr", "ssim", "masked_psnr", "masked_ssim"}) {
      auto &values = metrics.at(key);
      ensure(values.is_array() && values.size() == size_t(held),
             "Missing held-out views");
      double sum = 0;
      for (auto &x : values) {
        auto value = x.get<double>();
        ensure(std::isfinite(value), "Invalid evaluation");
        sum += value;
      }
      averages[key] = sum / held;
    }
    auto ply = root / "run.ply";
    std::ifstream stream(ply, std::ios::binary);
    verifyPly(stream, count);
    stream.close();
    Json result = {
        {"trainer", run.at("spirula_version")},
        {"backend", run.at("backend")},
        {"device", run.at("device")},
        {"iterations", o.iterations},
        {"gaussians", count},
        {"cap", o.cap},
        {"training_s", run.at("training_time_s")},
        {"process_ms", wall},
        {"staging_ms", preparation},
        {"held_out_views", held},
        {"training_views", sfm.at("registered_images").get<int>() - held},
        {"evaluation", averages},
        {"ply_sha256", fingerprint(ply)},
        {"bytes", fs::file_size(ply)}};
    publish(ply, o);
    return result;
  } catch (const Failure &) {
    throw;
  } catch (const std::exception &e) {
    throw Failure(6, std::string("Training or export failed: ") + e.what());
  }
}
} // namespace s360