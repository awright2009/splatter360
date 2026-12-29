#pragma once
#include <cuda_runtime.h>
#include "splatter360/gaussian.hpp"

namespace s360::gs {
// Exchange one component and keep the other, then add the matching
// component received from the paired lane. Each round halves the
// component count and doubles the number of pixels represented.
template <int Bit> __device__ float fold(float low, float high) {
  bool upper = threadIdx.x & Bit;
  float other = __shfl_xor_sync(0xffffffff, upper ? low : high, Bit);
  return (upper ? high : low) + other;
}
__device__ inline void accumulate(Screen *dst, Screen g) {
  // Keep the original 16,8,4,2,1 summation tree. Lanes 0,4,...,28
  // own distinct fields. This uses 16 shuffles for eight reductions.
  float a = fold<16>(g.x, g.c);
  float b = fold<16>(g.y, g.alpha);
  float c = fold<16>(g.a, g.color.x);
  float d = fold<16>(g.b, g.color.y);
  float x = fold<4>(fold<8>(a, c), fold<8>(b, d));
  float depth = g.inverse;
  for (int k = 16; k; k /= 2)
    depth += __shfl_down_sync(0xffffffff, depth, k);
  float mass = g.mass;
  for (int k = 16; k; k /= 2)
    mass += __shfl_down_sync(0xffffffff, mass, k);
  if (threadIdx.x % 32 == 0 && mass > 0)
    atomicAdd(&dst->mass, mass);
  float z = g.color.z;
  for (int k = 16; k; k /= 2)
    z += __shfl_down_sync(0xffffffff, z, k);
  x += __shfl_down_sync(0xffffffff, x, 2);
  x += __shfl_down_sync(0xffffffff, x, 1);
  int lane = threadIdx.x % 32;
  if (lane % 4 == 0) {
    static_assert(sizeof(Screen) == 15 * sizeof(float));
    auto *base = reinterpret_cast<unsigned char *>(dst);
    atomicAdd(reinterpret_cast<float *>(base + (lane / 4) * sizeof(float)), x);
  }
  if (lane == 0 && depth != 0)
    atomicAdd(&dst->inverse, depth);
  if (lane == 0)
    atomicAdd(&dst->color.z, z);
}
} // namespace s360::gs
