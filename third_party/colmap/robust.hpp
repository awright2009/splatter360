#pragma once
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <unordered_set>
namespace colmap {
template<class T> using FlatHashSet = std::unordered_set<T>;
inline int GetEffectiveNumThreads(int) { return 1; }
}

// Adapted from math/random.h at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



#include <memory>
#include <random>

namespace colmap {

extern thread_local std::unique_ptr<std::mt19937> PRNG;

extern int kDefaultPRNGSeed;

// Initialize the PRNG with the given seed.
//
// @param seed   The seed for the PRNG. If the seed is -1, the current time
//               is used as the seed.
void SetPRNGSeed(unsigned seed = kDefaultPRNGSeed);

// Generate uniformly distributed random integer number.
//
// This implementation is unbiased and thread-safe in contrast to `rand()`.
template <typename T>
T RandomUniformInteger(T min, T max);

// Generate uniformly distributed random real number.
//
// This implementation is unbiased and thread-safe in contrast to `rand()`.
template <typename T>
T RandomUniformReal(T min, T max);

// Generate Gaussian distributed random real number.
//
// This implementation is unbiased and thread-safe in contrast to `rand()`.
template <typename T>
T RandomGaussian(T mean, T stddev);

// Fisher-Yates shuffling.
//
// Note that the vector may not contain more values than UINT32_MAX. This
// restriction comes from the fact that the 32-bit version of the
// Mersenne Twister PRNG is significantly faster.
//
// @param elems            Vector of elements to shuffle.
// @param num_to_shuffle   Optional parameter, specifying the number of first
//                         N elements in the vector to shuffle.
template <typename T>
void Shuffle(uint32_t num_to_shuffle, std::vector<T>* elems);

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

template <typename T>
T RandomUniformInteger(const T min, const T max) {
  if (PRNG == nullptr) {
    SetPRNGSeed();
  }

  std::uniform_int_distribution<T> distribution(min, max);
  return distribution(*PRNG);
}

template <typename T>
T RandomUniformReal(const T min, const T max) {
  if (PRNG == nullptr) {
    SetPRNGSeed();
  }

  std::uniform_real_distribution<T> distribution(min, max);
  return distribution(*PRNG);
}

template <typename T>
T RandomGaussian(const T mean, const T stddev) {
  if (PRNG == nullptr) {
    SetPRNGSeed();
  }

  std::normal_distribution<T> distribution(mean, stddev);
  return distribution(*PRNG);
}

template <typename T>
void Shuffle(const uint32_t num_to_shuffle, std::vector<T>* elems) {
  if (!(num_to_shuffle <= elems->size())) throw std::logic_error("COLMAP precondition failed");
  const uint32_t last_idx = static_cast<uint32_t>(elems->size() - 1);
  for (uint32_t i = 0; i < num_to_shuffle; ++i) {
    const auto j = RandomUniformInteger<uint32_t>(i, last_idx);
    std::swap((*elems)[i], (*elems)[j]);
  }
}

}  // namespace colmap


// Adapted from math/random.cc at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include <mutex>

namespace colmap {

thread_local std::unique_ptr<std::mt19937> PRNG;

int kDefaultPRNGSeed = 0;

void SetPRNGSeed(unsigned seed) {
  PRNG = std::make_unique<std::mt19937>(seed);
  // srand is not thread-safe.
  static std::mutex mutex;
  std::unique_lock<std::mutex> lock(mutex);
  srand(seed);
}

}  // namespace colmap


// Adapted from optim/sampler.h at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



#include <cstddef>
#include <vector>

namespace colmap {

// Abstract base class for sampling methods.
class Sampler {
 public:
  Sampler() = default;
  explicit Sampler(size_t num_samples);
  virtual ~Sampler() = default;

  // Initialize the sampler, before calling the `Sample` method.
  virtual void Initialize(size_t total_num_samples) = 0;

  // Maximum number of unique samples that can be generated.
  virtual size_t MaxNumSamples() = 0;

  // Sample `num_samples` elements from all samples.
  virtual void Sample(std::vector<size_t>* sampled_idxs) = 0;

  // Sample elements from `X` into `X_rand`.
  //
  // Note that `X.size()` should equal `num_total_samples` and `X_rand.size()`
  // should equal `num_samples`.
  template <typename X_t>
  void SampleX(const X_t& X, X_t* X_rand);

  // Sample elements from `X` and `Y` into `X_rand` and `Y_rand`.
  //
  // Note that `X.size()` should equal `num_total_samples` and `X_rand.size()`
  // should equal `num_samples`. The same applies for `Y` and `Y_rand`.
  template <typename X_t, typename Y_t>
  void SampleXY(const X_t& X, const Y_t& Y, X_t* X_rand, Y_t* Y_rand);
};

template <typename T>
struct is_randomized_sampler : std::false_type {};

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

template <typename X_t>
void Sampler::SampleX(const X_t& X, X_t* X_rand) {
  thread_local std::vector<size_t> sampled_idxs;
  Sample(&sampled_idxs);
  for (size_t i = 0; i < X_rand->size(); ++i) {
    (*X_rand)[i] = X[sampled_idxs[i]];
  }
}

template <typename X_t, typename Y_t>
void Sampler::SampleXY(const X_t& X, const Y_t& Y, X_t* X_rand, Y_t* Y_rand) {
  if (!(X.size() == Y.size())) throw std::logic_error("COLMAP precondition failed");
  if (!(X_rand->size() == Y_rand->size())) throw std::logic_error("COLMAP precondition failed");
  thread_local std::vector<size_t> sampled_idxs;
  Sample(&sampled_idxs);
  for (size_t i = 0; i < X_rand->size(); ++i) {
    (*X_rand)[i] = X[sampled_idxs[i]];
    (*Y_rand)[i] = Y[sampled_idxs[i]];
  }
}

}  // namespace colmap


// Adapted from optim/random_sampler.h at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



namespace colmap {

// Random sampler for RANSAC-based methods.
//
// Note that a separate sampler should be instantiated per thread.
class RandomSampler : public Sampler {
 public:
  explicit RandomSampler(size_t num_samples);

  void Initialize(size_t total_num_samples) override;

  size_t MaxNumSamples() override;

  void Sample(std::vector<size_t>* sampled_idxs) override;

 private:
  const size_t num_samples_;
  std::vector<size_t> sample_idxs_;
};

template <>
struct is_randomized_sampler<RandomSampler> : std::true_type {};

}  // namespace colmap


// Adapted from optim/random_sampler.cc at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



#include <numeric>

namespace colmap {

RandomSampler::RandomSampler(const size_t num_samples)
    : num_samples_(num_samples) {}

void RandomSampler::Initialize(const size_t total_num_samples) {
  if (!(num_samples_ <= total_num_samples)) throw std::logic_error("COLMAP precondition failed");
  sample_idxs_.resize(total_num_samples);
  std::iota(sample_idxs_.begin(), sample_idxs_.end(), 0);
}

size_t RandomSampler::MaxNumSamples() {
  return std::numeric_limits<size_t>::max();
}

void RandomSampler::Sample(std::vector<size_t>* sampled_idxs) {
  Shuffle(static_cast<uint32_t>(num_samples_), &sample_idxs_);

  sampled_idxs->resize(num_samples_);
  for (size_t i = 0; i < num_samples_; ++i) {
    (*sampled_idxs)[i] = sample_idxs_[i];
  }
}

}  // namespace colmap


// Adapted from optim/support_measurement.h at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include <cstddef>
#include <limits>
#include <vector>

namespace colmap {

// Measure the support of a model by counting the number of inliers and
// summing all inlier residuals. The support is better if it has more inliers
// and a smaller residual sum.
struct InlierSupportMeasurer {
  struct Support {
    // The number of inliers.
    size_t num_inliers = 0;

    // The sum of all inlier residuals.
    double residual_sum = std::numeric_limits<double>::max();
  };

  // Compute the support of the residuals.
  Support Evaluate(const std::vector<double>& residuals, double max_residual);

  // Compare the two supports.
  bool IsLeftBetter(const Support& left, const Support& right);
};

// Measure the support of a model by counting the number of unique inliers
// (e.g., visible 3D points), number of inliers, and summing all inlier
// residuals. Each sample should have an associated id. Samples with the same id
// are only counted once in num_unique_inliers. The support is better if it has
// more unique inliers, more inliers, and a smaller residual sum.
struct UniqueInlierSupportMeasurer {
  struct Support {
    // The number of unique inliers;
    size_t num_unique_inliers = 0;

    // The number of inliers.
    // This is still needed for determining the dynamic number of iterations.
    size_t num_inliers = 0;

    // The sum of all inlier residuals.
    double residual_sum = std::numeric_limits<double>::max();
  };

  explicit UniqueInlierSupportMeasurer(std::vector<size_t> unique_sample_ids);

  // Compute the support of the residuals.
  Support Evaluate(const std::vector<double>& residuals, double max_residual);

  // Compare the two supports.
  bool IsLeftBetter(const Support& left, const Support& right);

 private:
  std::vector<size_t> unique_sample_ids_;
};

// Measure the support of a model by its fitness to the data as used in MSAC.
// A support is better if it has a smaller MSAC score.
struct MEstimatorSupportMeasurer {
  struct Support {
    // The number of inliers.
    size_t num_inliers = 0;

    // The MSAC score, defined as the truncated sum of residuals.
    double score = std::numeric_limits<double>::max();
  };

  // Compute the support of the residuals.
  Support Evaluate(const std::vector<double>& residuals, double max_residual);

  // Compare the two supports.
  bool IsLeftBetter(const Support& left, const Support& right);
};

}  // namespace colmap


// Adapted from optim/support_measurement.cc at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



namespace colmap {

InlierSupportMeasurer::Support InlierSupportMeasurer::Evaluate(
    const std::vector<double>& residuals, const double max_residual) {
  Support support;
  support.num_inliers = 0;
  support.residual_sum = 0;

  for (const auto residual : residuals) {
    if (residual <= max_residual) {
      support.num_inliers += 1;
      support.residual_sum += residual;
    }
  }

  return support;
}

bool InlierSupportMeasurer::IsLeftBetter(const Support& left,
                                         const Support& right) {
  if (left.num_inliers > right.num_inliers) {
    return true;
  } else {
    return left.num_inliers == right.num_inliers &&
           left.residual_sum < right.residual_sum;
  }
}

UniqueInlierSupportMeasurer::UniqueInlierSupportMeasurer(
    std::vector<size_t> unique_sample_ids)
    : unique_sample_ids_(std::move(unique_sample_ids)) {}

UniqueInlierSupportMeasurer::Support UniqueInlierSupportMeasurer::Evaluate(
    const std::vector<double>& residuals, const double max_residual) {
  if (!(residuals.size() == unique_sample_ids_.size())) throw std::logic_error("COLMAP precondition failed");
  Support support;
  support.num_inliers = 0;
  support.num_unique_inliers = 0;
  support.residual_sum = 0;

  FlatHashSet<size_t> inlier_point_ids;
  for (size_t idx = 0; idx < residuals.size(); ++idx) {
    if (residuals[idx] <= max_residual) {
      support.num_inliers += 1;
      inlier_point_ids.insert(unique_sample_ids_[idx]);
      support.residual_sum += residuals[idx];
    }
  }
  support.num_unique_inliers = inlier_point_ids.size();
  return support;
}

bool UniqueInlierSupportMeasurer::IsLeftBetter(const Support& left,
                                               const Support& right) {
  if (left.num_unique_inliers > right.num_unique_inliers) {
    return true;
  } else if (left.num_unique_inliers == right.num_unique_inliers) {
    if (left.num_inliers > right.num_inliers) {
      return true;
    } else {
      return left.num_inliers == right.num_inliers &&
             left.residual_sum < right.residual_sum;
    }
  } else {
    return false;
  }
}

MEstimatorSupportMeasurer::Support MEstimatorSupportMeasurer::Evaluate(
    const std::vector<double>& residuals, const double max_residual) {
  Support support;
  support.num_inliers = 0;
  support.score = 0;

  for (const auto residual : residuals) {
    if (residual <= max_residual) {
      support.num_inliers += 1;
      support.score += residual;
    } else {
      support.score += max_residual;
    }
  }

  return support;
}

bool MEstimatorSupportMeasurer::IsLeftBetter(const Support& left,
                                             const Support& right) {
  return left.score < right.score;
}

}  // namespace colmap


// Adapted from optim/ransac.h at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



#include <atomic>
#include <cfloat>
#include <mutex>
#include <optional>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace colmap {

struct RANSACOptions {
  // Maximum error for a sample to be considered as an inlier. Note that
  // the residual of an estimator corresponds to a squared error.
  double max_error = 0.0;

  // A priori assumed minimum inlier ratio, which determines the maximum number
  // of iterations. Only applies if smaller than `max_num_trials`.
  double min_inlier_ratio = 0.1;

  // Abort the iteration if minimum probability that one sample is free from
  // outliers is reached.
  double confidence = 0.99;

  // The num_trials_multiplier to the dynamically computed maximum number of
  // iterations based on the specified confidence value.
  double dyn_num_trials_multiplier = 3.0;

  // Number of random trials to estimate model from random subset.
  int min_num_trials = 0;
  int max_num_trials = std::numeric_limits<int>::max();

  // PRNG seed for randomized samplers. Set to -1 for nondeterministic behavior,
  // or a fixed value to make results reproducible.
  int random_seed = -1;

  // Number of threads for parallel RANSAC. 1 = serial (default).
  // -1 uses all available hardware threads.
  int num_threads = 1;

  void Check() const {
    if (!(max_error > 0)) throw std::logic_error("COLMAP precondition failed");
    if (!(min_inlier_ratio >= 0)) throw std::logic_error("COLMAP precondition failed");
    if (!(min_inlier_ratio <= 1)) throw std::logic_error("COLMAP precondition failed");
    if (!(confidence >= 0)) throw std::logic_error("COLMAP precondition failed");
    if (!(confidence <= 1)) throw std::logic_error("COLMAP precondition failed");
    if (!(min_num_trials <= max_num_trials)) throw std::logic_error("COLMAP precondition failed");
    if (!(random_seed >= -1)) throw std::logic_error("COLMAP precondition failed");
    if (!(num_threads >= -1)) throw std::logic_error("COLMAP precondition failed");
    if (!(num_threads != 0)) throw std::logic_error("COLMAP precondition failed");
  }
};

template <typename Estimator,
          typename SupportMeasurer = InlierSupportMeasurer,
          typename Sampler = RandomSampler>
class RANSAC {
 public:
  struct Report {
    // Whether the estimation was successful.
    bool success = false;

    // The number of RANSAC trials / iterations.
    size_t num_trials = 0;

    // The support of the estimated model.
    typename SupportMeasurer::Support support;

    // Boolean mask which is true if a sample is an inlier.
    std::vector<char> inlier_mask;

    // The estimated model.
    typename Estimator::M_t model;
  };

  explicit RANSAC(const RANSACOptions& options,
                  Estimator estimator = Estimator(),
                  SupportMeasurer support_measurer = SupportMeasurer(),
                  Sampler sampler = Sampler(Estimator::kMinNumSamples));

  // Determine the maximum number of trials required to sample at least one
  // outlier-free random set of samples with the specified confidence,
  // given the inlier ratio.
  //
  // @param num_inliers The number of inliers.
  // @param num_samples The total number of samples.
  // @param confidence Confidence that one sample is outlier-free.
  // @param num_trials_multiplier Multiplication factor to number of trials.
  //
  // @return The required number of iterations.
  static size_t ComputeNumTrials(size_t num_inliers,
                                 size_t num_samples,
                                 double confidence,
                                 double num_trials_multiplier);

  // Robustly estimate model with RANSAC (RANdom SAmple Consensus).
  //
  // @param X              Independent variables.
  // @param Y              Dependent variables.
  //
  // @return               The report with the results of the estimation.
  Report Estimate(const std::vector<typename Estimator::X_t>& X,
                  const std::vector<typename Estimator::Y_t>& Y);

  Estimator estimator;
  SupportMeasurer support_measurer;
  Sampler sampler;

 protected:
  RANSACOptions options_;
};

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

template <typename Estimator, typename SupportMeasurer, typename Sampler>
RANSAC<Estimator, SupportMeasurer, Sampler>::RANSAC(
    const RANSACOptions& options,
    Estimator estimator,
    SupportMeasurer support_measurer,
    Sampler sampler)
    : estimator(std::move(estimator)),
      support_measurer(std::move(support_measurer)),
      sampler(std::move(sampler)),
      options_(options) {
  options.Check();

  // Determine max_num_trials based on assumed `min_inlier_ratio`.
  const size_t kNumSamples = 100000;
  const size_t dyn_max_num_trials = ComputeNumTrials(
      static_cast<size_t>(options_.min_inlier_ratio * kNumSamples),
      kNumSamples,
      options_.confidence,
      options_.dyn_num_trials_multiplier);
  options_.max_num_trials =
      std::min<size_t>(options_.max_num_trials, dyn_max_num_trials);
}

template <typename Estimator, typename SupportMeasurer, typename Sampler>
size_t RANSAC<Estimator, SupportMeasurer, Sampler>::ComputeNumTrials(
    const size_t num_inliers,
    const size_t num_samples,
    const double confidence,
    const double num_trials_multiplier) {
  const double prob_failure = 1 - confidence;
  if (prob_failure <= 0) {
    return std::numeric_limits<size_t>::max();
  }

  // Not using pow(inlier_ratio, Estimator::kMinNumSamples).
  // See "Fixing the RANSAC stopping criterion"
  // by Schönberger, Larsson, Pollefeys, 2025.
  double prob_inlier = 1.0;
  for (int i = 0; i < Estimator::kMinNumSamples; ++i) {
    prob_inlier *= static_cast<double>(num_inliers - i) /
                   static_cast<double>(num_samples - i);
  }

  const double prob_outlier = 1 - prob_inlier;
  if (prob_outlier <= 0) {
    return 1;
  }

  // Prevent division by zero below.
  if (prob_outlier == 1.0) {
    return std::numeric_limits<size_t>::max();
  }

  return static_cast<size_t>(std::ceil(
      std::log(prob_failure) / std::log(prob_outlier) * num_trials_multiplier));
}

template <typename Estimator, typename SupportMeasurer, typename Sampler>
typename RANSAC<Estimator, SupportMeasurer, Sampler>::Report
RANSAC<Estimator, SupportMeasurer, Sampler>::Estimate(
    const std::vector<typename Estimator::X_t>& X,
    const std::vector<typename Estimator::Y_t>& Y) {
  if (!(X.size() == Y.size())) throw std::logic_error("COLMAP precondition failed");

  const size_t num_samples = X.size();

  Report report;
  report.success = false;
  report.num_trials = 0;

  if (num_samples < Estimator::kMinNumSamples) {
    return report;
  }

  typename SupportMeasurer::Support best_support;
  std::optional<typename Estimator::M_t> best_model;

  const double max_residual = options_.max_error * options_.max_error;
  const size_t min_num_trials = options_.min_num_trials;

  sampler.Initialize(num_samples);
  const size_t max_num_trials =
      std::min<size_t>(options_.max_num_trials, sampler.MaxNumSamples());

  [[maybe_unused]] const int num_threads =
      GetEffectiveNumThreads(options_.num_threads);
  if constexpr (!std::is_same_v<Sampler, RandomSampler>) {
    if (!(num_threads == 1)) throw std::logic_error("COLMAP precondition failed");
  }

  std::atomic<size_t> trial_counter(0);
  std::atomic<size_t> dyn_max_num_trials(max_num_trials);
  std::atomic<bool> abort_flag(false);

  // Guards updates to the shared best model/support in the parallel case. We
  // deliberately avoid `#pragma omp critical`, which maps to a single
  // process-global lock and would serialize concurrent single-threaded RANSAC
  // calls (e.g. during multi-threaded geometric verification, where many
  // matches are estimated in parallel with num_threads == 1). A per-call mutex
  // is only contended among this call's own threads and is not even locked in
  // the serial case.
  std::mutex best_mutex;

// This creates a parallel region that runs with num_threads threads (or
// serially when num_threads == 1 via the if-clause). Without OpenMP, the
// pragma is absent and the block runs once serially.
#ifdef _OPENMP
#pragma omp parallel num_threads(num_threads) if (num_threads > 1)
#endif
  {
    // Per-thread copies of mutable objects. Each thread needs its own sampler
    // (see random_sampler.h) and its own estimator/support_measurer instances.
    Sampler thread_sampler(Estimator::kMinNumSamples);
    thread_sampler.Initialize(num_samples);
    Estimator thread_estimator = estimator;
    SupportMeasurer thread_support_measurer = support_measurer;

    // Seed per-thread PRNG with distinct seed.
    if constexpr (is_randomized_sampler<Sampler>::value) {
      if (options_.random_seed != -1) {
#ifdef _OPENMP
        SetPRNGSeed(options_.random_seed + omp_get_thread_num());
#else
        SetPRNGSeed(options_.random_seed);
#endif
      }
    }

    // Per-thread working buffers.
    std::vector<double> residuals;
    std::vector<typename Estimator::X_t> X_rand(Estimator::kMinNumSamples);
    std::vector<typename Estimator::Y_t> Y_rand(Estimator::kMinNumSamples);
    std::vector<typename Estimator::M_t> sample_models;

    while (true) {
      const size_t curr_thread_trial =
          trial_counter.fetch_add(1, std::memory_order_relaxed);
      if (curr_thread_trial >= max_num_trials ||
          abort_flag.load(std::memory_order_relaxed)) {
        break;
      }

      thread_sampler.SampleXY(X, Y, &X_rand, &Y_rand);

      // Estimate model for current subset.
      sample_models.clear();
      thread_estimator.Estimate(X_rand, Y_rand, &sample_models);

      // Iterate through all estimated models.
      for (const auto& sample_model : sample_models) {
        thread_estimator.Residuals(X, Y, sample_model, &residuals);
        if (!(residuals.size() == num_samples)) throw std::logic_error("COLMAP precondition failed");

        const auto support =
            thread_support_measurer.Evaluate(residuals, max_residual);

        // Save as best subset if better than all previous subsets.
        {
          std::unique_lock<std::mutex> lock(best_mutex, std::defer_lock);
          if (num_threads > 1) {
            lock.lock();
          }
          if (thread_support_measurer.IsLeftBetter(support, best_support)) {
            best_support = support;
            best_model = sample_model;

            dyn_max_num_trials.store(
                ComputeNumTrials(best_support.num_inliers,
                                 num_samples,
                                 options_.confidence,
                                 options_.dyn_num_trials_multiplier),
                std::memory_order_relaxed);
          }
        }

        if (curr_thread_trial >=
                dyn_max_num_trials.load(std::memory_order_relaxed) &&
            curr_thread_trial >= min_num_trials) {
          abort_flag.store(true, std::memory_order_relaxed);
          break;
        }
      }

      if (abort_flag.load(std::memory_order_relaxed)) {
        break;
      }
    }
  }

  report.num_trials = trial_counter.load();

  if (!best_model.has_value()) {
    return report;
  }

  report.support = best_support;
  report.model = best_model.value();

  // No valid model was found.
  if (report.support.num_inliers < estimator.kMinNumSamples) {
    return report;
  }

  report.success = true;

  // Determine inlier mask. Note that this calculates the residuals for the
  // best model twice, but saves to copy and fill the inlier mask for each
  // evaluated model. Some benchmarking revealed that this approach is faster.

  std::vector<double> residuals(num_samples);
  estimator.Residuals(X, Y, report.model, &residuals);
  if (!(residuals.size() == num_samples)) throw std::logic_error("COLMAP precondition failed");

  report.inlier_mask.resize(num_samples);
  for (size_t i = 0; i < residuals.size(); ++i) {
    report.inlier_mask[i] = residuals[i] <= max_residual;
  }

  return report;
}

}  // namespace colmap


// Adapted from optim/loransac.h at bd1fcf654d2dd8fefa1466999c190a246f83f4b9
// Copyright (c), ETH Zurich and UNC Chapel Hill.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//
//     * Neither the name of ETH Zurich and UNC Chapel Hill nor the names of
//       its contributors may be used to endorse or promote products derived
//       from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.



#include <atomic>
#include <cfloat>
#include <mutex>
#include <optional>
#include <type_traits>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace colmap {

namespace internal {

// Detects whether a local estimator provides a Refine method that takes an
// initial model: `Refine(X, Y, initial_model, models)`. If so, LO-RANSAC passes
// the current best model as the initial value for the local optimization (e.g.
// a nonlinear refiner that starts from the current model). Estimators without a
// Refine method use `Estimate(X, Y, models)` and are unaffected.
template <typename Estimator, typename = void>
struct SupportsRefineWithInitialModel : std::false_type {};

template <typename Estimator>
struct SupportsRefineWithInitialModel<
    Estimator,
    std::void_t<decltype(std::declval<Estimator&>().Refine(
        std::declval<const std::vector<typename Estimator::X_t>&>(),
        std::declval<const std::vector<typename Estimator::Y_t>&>(),
        std::declval<typename Estimator::M_t*>()))>> : std::true_type {};

}  // namespace internal

// Implementation of LO-RANSAC (Locally Optimized RANSAC).
//
// "Locally Optimized RANSAC" Ondrej Chum, Jiri Matas, Josef Kittler, DAGM 2003.
template <typename Estimator,
          typename LocalEstimator,
          typename SupportMeasurer = InlierSupportMeasurer,
          typename Sampler = RandomSampler>
class LORANSAC : public RANSAC<Estimator, SupportMeasurer, Sampler> {
 public:
  using typename RANSAC<Estimator, SupportMeasurer, Sampler>::Report;

  explicit LORANSAC(const RANSACOptions& options,
                    Estimator estimator = Estimator(),
                    LocalEstimator local_estimator = LocalEstimator(),
                    SupportMeasurer support_measurer = SupportMeasurer(),
                    Sampler sampler = Sampler(Estimator::kMinNumSamples));

  // Robustly estimate model with RANSAC (RANdom SAmple Consensus).
  //
  // @param X              Independent variables.
  // @param Y              Dependent variables.
  //
  // @return               The report with the results of the estimation.
  Report Estimate(const std::vector<typename Estimator::X_t>& X,
                  const std::vector<typename Estimator::Y_t>& Y);

  using RANSAC<Estimator, SupportMeasurer, Sampler>::estimator;
  using RANSAC<Estimator, SupportMeasurer, Sampler>::support_measurer;
  using RANSAC<Estimator, SupportMeasurer, Sampler>::sampler;
  LocalEstimator local_estimator;

 private:
  using RANSAC<Estimator, SupportMeasurer, Sampler>::options_;
};

////////////////////////////////////////////////////////////////////////////////
// Implementation
////////////////////////////////////////////////////////////////////////////////

template <typename Estimator,
          typename LocalEstimator,
          typename SupportMeasurer,
          typename Sampler>
LORANSAC<Estimator, LocalEstimator, SupportMeasurer, Sampler>::LORANSAC(
    const RANSACOptions& options,
    Estimator estimator,
    LocalEstimator local_estimator,
    SupportMeasurer support_measurer,
    Sampler sampler)
    : RANSAC<Estimator, SupportMeasurer, Sampler>(options,
                                                  std::move(estimator),
                                                  std::move(support_measurer),
                                                  std::move(sampler)),
      local_estimator(std::move(local_estimator)) {}

template <typename Estimator,
          typename LocalEstimator,
          typename SupportMeasurer,
          typename Sampler>
typename LORANSAC<Estimator, LocalEstimator, SupportMeasurer, Sampler>::Report
LORANSAC<Estimator, LocalEstimator, SupportMeasurer, Sampler>::Estimate(
    const std::vector<typename Estimator::X_t>& X,
    const std::vector<typename Estimator::Y_t>& Y) {
  if (!(X.size() == Y.size())) throw std::logic_error("COLMAP precondition failed");

  const size_t num_samples = X.size();

  typename RANSAC<Estimator, SupportMeasurer, Sampler>::Report report;
  report.success = false;
  report.num_trials = 0;

  if (num_samples < Estimator::kMinNumSamples) {
    return report;
  }

  const double max_residual = options_.max_error * options_.max_error;
  const size_t min_num_trials = options_.min_num_trials;

  sampler.Initialize(num_samples);
  const size_t max_num_trials =
      std::min<size_t>(options_.max_num_trials, sampler.MaxNumSamples());

  typename SupportMeasurer::Support best_support;
  std::optional<typename Estimator::M_t> best_model;
  bool best_model_is_local = false;

  [[maybe_unused]] const int num_threads =
      GetEffectiveNumThreads(options_.num_threads);
  if constexpr (!std::is_same_v<Sampler, RandomSampler>) {
    if (!(num_threads == 1)) throw std::logic_error("COLMAP precondition failed");
  }

  std::atomic<size_t> trial_counter(0);
  std::atomic<size_t> dyn_max_num_trials(max_num_trials);
  std::atomic<bool> abort_flag(false);

  // Guards updates to the shared best model/support in the parallel case. We
  // deliberately avoid `#pragma omp critical`, which maps to a single
  // process-global lock and would serialize concurrent single-threaded RANSAC
  // calls (e.g. during multi-threaded geometric verification, where many
  // matches are estimated in parallel with num_threads == 1). A per-call mutex
  // is only contended among this call's own threads and is not even locked in
  // the serial case.
  std::mutex best_mutex;

// This creates a parallel region that runs with num_threads threads (or
// serially when num_threads == 1 via the if-clause). Without OpenMP, the
// pragma is absent and the block runs once serially.
#ifdef _OPENMP
#pragma omp parallel num_threads(num_threads) if (num_threads > 1)
#endif
  {
    // Per-thread copies of mutable objects. Each thread needs its own sampler
    // (see random_sampler.h) and its own estimator/support_measurer instances.
    Sampler thread_sampler(Estimator::kMinNumSamples);
    thread_sampler.Initialize(num_samples);
    Estimator thread_estimator = estimator;
    LocalEstimator thread_local_estimator = local_estimator;
    SupportMeasurer thread_support_measurer = support_measurer;

    // Seed per-thread PRNG with distinct seed.
    if constexpr (is_randomized_sampler<Sampler>::value) {
      if (options_.random_seed != -1) {
#ifdef _OPENMP
        SetPRNGSeed(options_.random_seed + omp_get_thread_num());
#else
        SetPRNGSeed(options_.random_seed);
#endif
      }
    }

    // Per-thread working buffers.
    std::vector<double> residuals;
    std::vector<double> best_local_residuals;

    std::vector<typename LocalEstimator::X_t> X_inlier;
    std::vector<typename LocalEstimator::Y_t> Y_inlier;

    std::vector<typename Estimator::X_t> X_rand(Estimator::kMinNumSamples);
    std::vector<typename Estimator::Y_t> Y_rand(Estimator::kMinNumSamples);
    std::vector<typename Estimator::M_t> sample_models;
    std::vector<typename LocalEstimator::M_t> local_models;

    while (true) {
      const size_t curr_thread_trial =
          trial_counter.fetch_add(1, std::memory_order_relaxed);
      if (curr_thread_trial >= max_num_trials ||
          abort_flag.load(std::memory_order_relaxed)) {
        break;
      }

      thread_sampler.SampleXY(X, Y, &X_rand, &Y_rand);

      // Estimate model for current subset.
      sample_models.clear();
      thread_estimator.Estimate(X_rand, Y_rand, &sample_models);

      // Iterate through all estimated models.
      for (const auto& sample_model : sample_models) {
        thread_estimator.Residuals(X, Y, sample_model, &residuals);
        if (!(residuals.size() == num_samples)) throw std::logic_error("COLMAP precondition failed");

        const auto support =
            thread_support_measurer.Evaluate(residuals, max_residual);

        // Speculatively check if better than global best. In the parallel
        // case, multiple threads may pass this check concurrently — the
        // authoritative update below re-checks under the same lock.
        bool is_better = false;
        {
          std::unique_lock<std::mutex> lock(best_mutex, std::defer_lock);
          if (num_threads > 1) {
            lock.lock();
          }
          is_better =
              thread_support_measurer.IsLeftBetter(support, best_support);
        }

        if (is_better) {
          // Do local optimization (per-thread, outside critical section).
          typename SupportMeasurer::Support local_best_support = support;
          std::optional<typename Estimator::M_t> local_best_model =
              sample_model;
          bool local_best_is_local = false;

          // Estimate locally optimized model from inliers.
          if (support.num_inliers > Estimator::kMinNumSamples &&
              support.num_inliers >= LocalEstimator::kMinNumSamples) {
            // Recursive local optimization to expand inlier set.
            const size_t kMaxNumLocalTrials = 10;
            for (size_t local_num_trials = 0;
                 local_num_trials < kMaxNumLocalTrials;
                 ++local_num_trials) {
              X_inlier.clear();
              Y_inlier.clear();
              X_inlier.reserve(num_samples);
              Y_inlier.reserve(num_samples);
              for (size_t i = 0; i < residuals.size(); ++i) {
                if (residuals[i] <= max_residual) {
                  X_inlier.push_back(X[i]);
                  Y_inlier.push_back(Y[i]);
                }
              }

              // With support measures such as MSAC, a better model can have
              // fewer inliers. Stop recursive refinement if the updated
              // inlier set is too small for the local estimator.
              if (X_inlier.size() < LocalEstimator::kMinNumSamples) {
                break;
              }

              local_models.clear();
              if constexpr (internal::SupportsRefineWithInitialModel<
                                LocalEstimator>::value) {
                // Initialize the local optimization with the current best model
                // and refine it in place.
                typename LocalEstimator::M_t refined_model = *local_best_model;
                if (thread_local_estimator.Refine(
                        X_inlier, Y_inlier, &refined_model)) {
                  local_models.push_back(refined_model);
                }
              } else {
                thread_local_estimator.Estimate(
                    X_inlier, Y_inlier, &local_models);
              }

              bool improved_support = false;
              for (const auto& local_model : local_models) {
                thread_local_estimator.Residuals(X, Y, local_model, &residuals);
                if (!(residuals.size() == num_samples)) throw std::logic_error("COLMAP precondition failed");

                const auto local_support =
                    thread_support_measurer.Evaluate(residuals, max_residual);

                // Check if locally optimized model is better.
                if (thread_support_measurer.IsLeftBetter(local_support,
                                                         local_best_support)) {
                  local_best_support = local_support;
                  local_best_model = local_model;
                  local_best_is_local = true;
                  improved_support = true;
                  std::swap(residuals, best_local_residuals);
                }
              }

              // Keep expanding only while the refit improves the support.
              if (!improved_support) {
                break;
              }

              // Swap back the residuals, so we can extract the best inlier
              // set in the next recursion of local optimization.
              std::swap(residuals, best_local_residuals);
            }
          }

          // Commit local optimization result to global best under lock.
          {
            std::unique_lock<std::mutex> lock(best_mutex, std::defer_lock);
            if (num_threads > 1) {
              lock.lock();
            }
            if (thread_support_measurer.IsLeftBetter(local_best_support,
                                                     best_support)) {
              best_support = local_best_support;
              best_model = local_best_model;
              best_model_is_local = local_best_is_local;

              dyn_max_num_trials.store(
                  RANSAC<Estimator, SupportMeasurer, Sampler>::ComputeNumTrials(
                      best_support.num_inliers,
                      num_samples,
                      options_.confidence,
                      options_.dyn_num_trials_multiplier),
                  std::memory_order_relaxed);
            }
          }
        }

        if (curr_thread_trial >=
                dyn_max_num_trials.load(std::memory_order_relaxed) &&
            curr_thread_trial >= min_num_trials) {
          abort_flag.store(true, std::memory_order_relaxed);
          break;
        }
      }

      if (abort_flag.load(std::memory_order_relaxed)) {
        break;
      }
    }
  }

  report.num_trials = trial_counter.load();

  if (!best_model.has_value()) {
    return report;
  }

  report.support = best_support;
  report.model = best_model.value();

  // No valid model was found.
  if (report.support.num_inliers < estimator.kMinNumSamples) {
    return report;
  }

  report.success = true;

  // Determine inlier mask. Note that this calculates the residuals for the
  // best model twice, but saves to copy and fill the inlier mask for each
  // evaluated model. Some benchmarking revealed that this approach is faster.

  std::vector<double> residuals(num_samples);
  if (best_model_is_local) {
    local_estimator.Residuals(X, Y, report.model, &residuals);
  } else {
    estimator.Residuals(X, Y, report.model, &residuals);
  }

  if (!(residuals.size() == num_samples)) throw std::logic_error("COLMAP precondition failed");

  report.inlier_mask.resize(num_samples);
  for (size_t i = 0; i < residuals.size(); ++i) {
    report.inlier_mask[i] = residuals[i] <= max_residual;
  }

  return report;
}

}  // namespace colmap

