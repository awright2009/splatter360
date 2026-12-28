#include "splatter360/projection.hpp"
#include <cuda_runtime.h>
#include <memory>
#include <stdexcept>
namespace s360 {
static void checked(cudaError_t e) {
  if (e != cudaSuccess)
    throw std::runtime_error(cudaGetErrorString(e));
}
struct State {
  cudaStream_t stream = nullptr;
  cudaEvent_t start = nullptr, stop = nullptr;
  uint8_t *out = nullptr;
  size_t capacity = 0;
  ~State() {
    if (stream)
      cudaStreamSynchronize(stream);
    if (out)
      cudaFree(out);
    if (start)
      cudaEventDestroy(start);
    if (stop)
      cudaEventDestroy(stop);
    if (stream)
      cudaStreamDestroy(stream);
  }
};
GpuRenderer::GpuRenderer() {
  auto p = std::make_unique<State>();
  checked(cudaStreamCreate(&p->stream));
  checked(cudaEventCreate(&p->start));
  checked(cudaEventCreate(&p->stop));
  state = p.release();
}
GpuRenderer::~GpuRenderer() { delete static_cast<State *>(state); }
__global__ void projectPixels(Source a, Source b, Rig r, uint8_t *out) {
  int x = blockIdx.x * blockDim.x + threadIdx.x,
      y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x < r.width && y < r.height)
    sample(a, b, r, x, y, out + 3 * (y * r.width + x));
}
double GpuRenderer::render(Source a, Source b, Rig r, uint8_t *dest) {
  auto &s = *static_cast<State *>(state);
  size_t n = size_t(r.width) * r.height * 3;
  if (n > s.capacity) {
    if (s.out) {
      checked(cudaFree(s.out));
      s.out = nullptr;
    }
    checked(cudaMalloc(&s.out, n));
    s.capacity = n;
  }
  checked(cudaEventRecord(s.start, s.stream));
  projectPixels<<<dim3((r.width + 31) / 32, (r.height + 7) / 8), dim3(32, 8), 0,
                  s.stream>>>(a, b, r, s.out);
  checked(cudaGetLastError());
  checked(cudaEventRecord(s.stop, s.stream));
  checked(cudaMemcpyAsync(dest, s.out, n, cudaMemcpyDeviceToHost, s.stream));
  checked(cudaStreamSynchronize(s.stream));
  float ms;
  checked(cudaEventElapsedTime(&ms, s.start, s.stop));
  return ms;
}
} // namespace s360
