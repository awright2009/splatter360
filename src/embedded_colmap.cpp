/** @file embedded_colmap.cpp
 * @brief Dispatch the six reconstruction operations inside Splatter360.
 * Each invocation uses an isolated copy of the same executable so that upstream
 * global state, signals, working directory and cancellation stay stage-local.
 */
#include "splatter360/app.hpp"
#include <cstdlib>
#include <iostream>
#include <string_view>
#ifdef _WIN32
#include <windows.h>
#endif

// Narrow ABI surface of the pinned COLMAP 4.2.1 static libraries. Do not pull
// their Qt, Boost and Ceres headers into the FFmpeg and CUDA translation units.
namespace colmap {
void InitializeGlog(char **);
void EnsureOpenImageIOInitialized();
int RunFeatureExtractor(int, char **);

int RunMatchesImporter(int, char **);
int RunMapper(int, char **);
int RunGlobalMapper(int, char **);
int RunModelConverter(int, char **);
}

namespace s360 {
int configureEmbeddedRig(int, char **);
fs::path currentExecutable() {
#ifdef _WIN32
  std::wstring name(32768, L'\0');
  auto n = GetModuleFileNameW(nullptr, name.data(), DWORD(name.size()));
  if (n && n < name.size()) {
    name.resize(n);
    return fs::path(name);
  }
#elif defined(__linux__)
  return fs::read_symlink("/proc/self/exe");
#endif
  throw Failure(5, "Cannot locate the Splatter360 executable");
}

int runEmbedded(std::vector<std::string> args) {
  using Stage = int (*)(int, char **);
  static const std::pair<std::string_view, Stage> stages[] = {
      {"feature_extractor", colmap::RunFeatureExtractor},
      {"rig_configurator", configureEmbeddedRig},
      {"matches_importer", colmap::RunMatchesImporter},
      {"mapper", colmap::RunMapper},
      {"global_mapper", colmap::RunGlobalMapper},
      {"model_converter", colmap::RunModelConverter}};
  if (args.size() < 3) return 2;
  for (const auto &[name, stage] : stages) {
    if (args[2] != name) continue;
    std::vector<char *> argv{args.front().data()};
    for (size_t i = 3; i < args.size(); ++i) argv.push_back(args[i].data());
    argv.push_back(nullptr);
#ifdef _WIN32
    // The Windows package uses LLVM OpenMP. MKL's Intel threading DLL
    // requires unavailable exports. Keep parallelism in COLMAP's workers
    // and run each worker's BLAS calls sequentially in this child only.
    if (_putenv_s("MKL_THREADING_LAYER", "SEQUENTIAL") != 0 ||
        !SetEnvironmentVariableW(L"MKL_THREADING_LAYER", L"SEQUENTIAL"))
      return 5;
#endif
    colmap::InitializeGlog(argv.data());
    colmap::EnsureOpenImageIOInitialized();
    std::cerr << "Splatter360 embedded COLMAP 4.2.1 / " << name << '\n';
    return stage(static_cast<int>(argv.size()-1), argv.data());
  }
  return 2;
}
} // namespace s360

