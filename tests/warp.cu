#include "accumulate.cuh"
#include <cstdio>
using namespace s360::gs;

// Use exact integer sums to catch any component or lane permutation.
__host__ __device__ Screen input(int t) {
  float v = float(t + 1);
  return {v,       -2 * v, 3 * v, -4 * v, 5 * v, -6 * v, {7 * v, -8 * v, 9 * v},
          -10 * v, 11 * v, 0,     {}};
}
__global__ void exercise(Screen *out) {
  int t = threadIdx.x;
  int active = blockIdx.x;
  accumulate(out + active, t % 32 < active ? input(t) : Screen{});
}
int main() {
  int devices = 0;
  if (cudaGetDeviceCount(&devices) != cudaSuccess || !devices)
    return 77;
  Screen *out = nullptr, result[33];
  if (cudaMalloc(&out, sizeof result) != cudaSuccess ||
      cudaMemset(out, 0, sizeof result) != cudaSuccess)
    return 1;
  exercise<<<33, 256>>>(out);
  if (cudaMemcpy(result, out, sizeof result, cudaMemcpyDeviceToHost) !=
      cudaSuccess)
    return 2;
  cudaFree(out);
  for (int n = 0; n <= 32; ++n) {
    int total = 0;
    for (int t = 0; t < 256; ++t)
      if (t % 32 < n)
        total += t + 1;
    auto a = result[n], b = input(total - 1);
    if (a.mass != b.mass || a.inverse != b.inverse || a.x != b.x ||
        a.y != b.y || a.a != b.a || a.b != b.b || a.c != b.c ||
        a.alpha != b.alpha || a.color.x != b.color.x ||
        a.color.y != b.color.y || a.color.z != b.color.z) {
      std::fprintf(stderr, "Gradient mismatch at %d active lanes\n", n);
      return 3;
    }
  }
}
