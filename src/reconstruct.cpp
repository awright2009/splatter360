#include "splatter360/dataset.hpp"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <map>
#include <set>
namespace s360 {
double backend(const Options &, std::string, std::string);
namespace {
using Vec = std::array<double, 3>;
Vec sub(Vec a, Vec b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(Vec a, Vec b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
Vec cross(Vec a, Vec b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}
// Center = -R^T t, with COLMAP world-to-camera quaternion wxyz.
Vec center(double w, Vec v, Vec t) {
  auto d = cross(v, t), e = cross(v, d);
  for (int i = 0; i < 3; i++)
    t[i] = -t[i] + 2 * w * d[i] - 2 * e[i];
  return t;
}
// These flags are inspection aids. Real turns, stops and variable sampling
// can also cause large displacements or a reversal between samples.
Json inspectPath(const Json &poses) {
  std::vector<double> steps;
  std::vector<Vec> delta;
  for (size_t i = 1; i < poses.size(); ++i) {
    auto d = sub(poses[i].at("center").get<Vec>(),
                 poses[i - 1].at("center").get<Vec>());
    delta.push_back(d);
    steps.push_back(std::sqrt(dot(d, d)));
  }
  auto sorted = steps;
  std::sort(sorted.begin(), sorted.end());
  double median = (sorted[sorted.size() / 2] +
                   sorted[(sorted.size() - 1) / 2]) / 2;
  Json jumps = Json::array(), reversals = Json::array();
  for (size_t i = 0; i < steps.size(); ++i) {
    if (median > 0 && steps[i] > 4 * median)
      jumps.push_back(poses[i + 1].at("pts_us")[0]);
    if (i && dot(delta[i - 1], delta[i]) < 0)
      reversals.push_back(poses[i].at("pts_us")[0]);
  }
  return {{"median_step_scene_units", median},
          {"max_step_scene_units", sorted.back()},
          {"over_4x_median_pts_us", jumps},
          {"turn_over_90_deg_pts_us", reversals}};
}
Json analyze(const fs::path &root, const Json &manifest) {
  std::ifstream images(root / "images.txt"), points(root / "points3D.txt");
  std::map<int, Vec> centers;
  std::map<std::string, Vec> path;
  std::set<std::string> names;
  std::string line;
  while (std::getline(images, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    int id, cam;
    double w;
    Vec v, t;
    std::string name;
    std::istringstream row(line);
    if (!(row >> id >> w >> v[0] >> v[1] >> v[2] >> t[0] >> t[1] >> t[2] >>
          cam >> name))
      throw Failure(5, "Invalid pose");
    auto pos = center(w, v, t);
    centers[id] = pos;
    names.insert(name);
    auto frame = fs::path(name).stem().string();
    auto [it, added] = path.emplace(frame, pos);
    auto diff = sub(pos, it->second);
    if (dot(diff, diff) > 1e-12)
      throw Failure(5, "Virtual camera centers diverged");
    std::getline(images, line);
  }
  Json missing = Json::array(), trajectory = Json::array();
  for (auto &frame : manifest.at("frames")) {
    auto stem = frame["prefix"].get<std::string>();
    if (path.count(stem))
      trajectory.push_back(
          {{"pts_us", frame["pts_us"]}, {"center", path.at(stem)}});
    for (int i = 0; i < 6; i++) {
      auto name = "cam" + std::to_string(i) + "/" + stem + ".png";
      if (!names.count(name))
        missing.push_back(name);
    }
  }
  std::vector<double> angles;
  double error = 0, observations = 0;
  while (std::getline(points, line)) {
    if (line.empty() || line[0] == '#')
      continue;
    std::istringstream row(line);
    int id, r, g, b;
    Vec p;
    double err;
    if (!(row >> id >> p[0] >> p[1] >> p[2] >> r >> g >> b >> err) ||
        !std::isfinite(err))
      throw Failure(5, "Invalid sparse point");
    error += err;
    int image, index;
    Vec first{};
    double minCos = 1;
    int n = 0;
    while (row >> image >> index) {
      auto ray = sub(p, centers.at(image));
      double length = sqrt(dot(ray, ray));
      if (!(length > 0))
        throw Failure(5, "Invalid viewing ray");
      for (auto &x : ray)
        x /= length;
      if (n++ == 0)
        first = ray;
      minCos = std::min(minCos, fabs(dot(first, ray)));
    }
    observations += n;
    angles.push_back(acos(minCos) * 180 / pi);
  }
  if (path.size() < 3 || angles.size() < 30 || names.size() != path.size() * 6)
    throw Failure(5, "Insufficient complete rigs or sparse points");
  std::sort(angles.begin(), angles.end());
  double median = angles[angles.size() / 2];
  if (!(median > 1.0))
    throw Failure(5, "Weak translational parallax. Use a moving capture.");
  if (trajectory.size() != path.size())
    throw Failure(5, "Pose timestamps do not match manifest");
  auto diagnostics = inspectPath(trajectory);
  if (!diagnostics["over_4x_median_pts_us"].empty() ||
      !diagnostics["turn_over_90_deg_pts_us"].empty())
    std::cerr << "Check abrupt camera movements in sfm.path_diagnostics\n";
  return {{"path_diagnostics", diagnostics},
          {"registered_frames", path.size()},
          {"registered_images", names.size()},
          {"unregistered", missing},
          {"trajectory", trajectory},
          {"points", angles.size()},
          {"mean_point_error_px", error / angles.size()},
          {"mean_track_length", observations / angles.size()},
          {"median_first_ray_parallax_deg", median}};
}
} // namespace
Json reconstruct(const Options &o) {
  auto root = o.preview;
  Json manifest = Json::parse(std::ifstream(root / "manifest.json"));
  Json times;
  auto run = [&](std::string name, std::string args) {
    times[name] = backend(o, name, args);
  };
  auto gpu = std::to_string(o.gpu);
  std::ostringstream intr;
  intr.precision(16);
  for (auto &n : manifest["cameras"][0]["camera_params"])
    intr << n.get<double>() << ',';
  auto params = intr.str();
  params.pop_back();
  std::string db = " --database_path database.db";
  auto compute = [&](std::string base) {
    return " --" + base + ".num_threads " + std::to_string(o.threads) + " --" +
           base + ".use_gpu " + (o.cuda ? "1" : "0") + " --" + base +
           ".gpu_index " + gpu;
  };
  run("features",
      "feature_extractor" + db +
          " --image_path images --ImageReader.mask_path masks "
          "--ImageReader.single_camera_per_folder 1 --ImageReader.camera_model "
          "PINHOLE --ImageReader.camera_params " +
          params +
          " --SiftExtraction.max_num_features 4096 "
          "--FeatureExtraction.max_image_size " +
          std::to_string(o.sfm) + compute("FeatureExtraction"));
  run("rig", "rig_configurator" + db + " --rig_config_path rig.json");
  run("matching", "matches_importer" + db +
                      " --match_list_path pairs.txt "
                      "--FeatureMatching.max_num_matches 8192" +
                      compute("FeatureMatching"));
  fs::create_directory(root / "sparse");
  // Reduce repeated global BA on long rigs. Preserve all pose and
  // reprojection checks and the default final refinement count.
  bool longRig = manifest.at("frames").size() >= 100;
  std::string cadence = longRig
                            ? " --Mapper.ba_global_frames_ratio 1.25 "
                              "--Mapper.ba_global_points_ratio 1.25 "
                              "--Mapper.ba_global_function_tolerance 0.00001 "
                              "--Mapper.ba_local_function_tolerance 0.00001"
                            : "";
  if (o.globalMapper) {
    // Solve the full view graph jointly. Keep the factory virtual rig fixed.
    run("mapping", "global_mapper" + db +
        " --image_path images --output_path sparse "
        "--GlobalMapper.refine_sensor_from_rig 0 "
        "--GlobalMapper.ba_refine_focal_length 0 "
        "--GlobalMapper.ba_refine_extra_params 0 "
        "--GlobalMapper.ba_ceres_use_gpu 0 --GlobalMapper.gp_use_gpu 0 "
        "--GlobalMapper.min_num_matches 10 "
        "--GlobalMapper.ba_ceres_max_num_iterations 50 "
        "--GlobalMapper.num_threads " + std::to_string(o.threads));
  } else {
    run("mapping",
        "mapper" + db +
            " --image_path images --output_path sparse "
            "--Mapper.ba_refine_sensor_from_rig 0 "
            "--Mapper.ba_refine_focal_length 0 --Mapper.ba_refine_extra_params 0 "
            "--Mapper.min_model_size 3 --Mapper.ba_use_gpu 0 "
            "--Mapper.num_threads " +
            std::to_string(o.threads) + cadence);
  }
  int components = 0;
  for (auto &p : fs::directory_iterator(root / "sparse"))
    if (p.is_directory())
      ++components;
  if (components != 1)
    throw Failure(5, components
                         ? "Disconnected reconstruction. Split the interval."
                         : "No reconstruction. Check translation and texture.");
  fs::create_directory(root / "model");
  run("export", "model_converter --input_path sparse/0 --output_path model "
                "--output_type TXT");
  auto result = analyze(root / "model", manifest);
  run("cloud", "model_converter --input_path sparse/0 --output_path "
               "sparse-points.ply --output_type PLY");
  result["timings_ms"] = times;
  result["backend"] = o.embeddedColmap ? "embedded COLMAP 4.2.1" : "external COLMAP";
  result["mapper"] = o.globalMapper ? "global" : "incremental";
  if (!o.globalMapper)
    result["ba_global_ratio"] = longRig ? 1.25 : 1.1;
  result["candidate_pairs"] = manifest.at("candidate_pairs");
  result["bundle_adjustment"] = "CPU Ceres";
  if (!result["unregistered"].empty())
    std::cerr << "Warning: incomplete registration, see report\n";
  return result;
}
} // namespace s360
