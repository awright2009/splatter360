#pragma once
#include "app.hpp"
namespace s360 {
struct IGaussianTrainer {
  virtual ~IGaussianTrainer() = default;
  virtual Json train(const Options &, const Json &sfm) = 0;
};
struct NativeTrainer final : IGaussianTrainer {
  Json train(const Options &, const Json &) override;
};
int stage(const fs::path &, const Json &);
void publish(const fs::path &, const Options &);
struct SpirulaReference final : IGaussianTrainer {
  Json train(const Options &, const Json &) override;
};
std::string fingerprint(const fs::path &);
void checkTrainer(const Options &);
double runProcess(const Options &, const fs::path &, std::string, std::string,
                  int);
} // namespace s360