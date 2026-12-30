#include "splatter360/gaussian.hpp"
#include <cuda_runtime.h>
#include <cstdio>
using namespace s360::gs;
#include "ssim.cuh"
int main() {
  int devices = 0;
  if (cudaGetDeviceCount(&devices) != cudaSuccess || !devices)
    return 77;
  for (int w : {1, 7, 32, 67}) {
    int n = w * w;
    V *im, *grad, *buffer;
    Pixel *p;
    if (cudaMallocManaged(&im, n * sizeof(V)) ||
        cudaMallocManaged(&grad, n * sizeof(V)) ||
        cudaMallocManaged(&buffer, n * sizeof(V)) ||
        cudaMallocManaged(&p, n * sizeof(Pixel)))
      return 1;
    for (int i = 0; i < n; i++) {
      p[i] = {uint8_t(i * 113), uint8_t(i * 97), uint8_t(i * 2),
              uint8_t(i % 9 != 5 && i % w < 50)};
      im[i] = {.25f + (i % 8) * .1f, (i % 17) * .045f, .31f};
    }
    Exposure e{{.96f, 1.15f, .99f}, {-.01f, .03f, .02f}};
    gaussianLoss(p, im, grad, buffer, w, e, 1);
    if (cudaDeviceSynchronize() != cudaSuccess)
      return 2;
    std::vector<Moments> rows(n);
    std::vector<V> center(n), horizontal(n), ref(n);
    float worst = 0;
    for (int h = 0; h < 3; h++) {
      for (int i = 0; i < n; i++)
        rows[i] = rowStats(i, w, p, im, h, e);
      for (int i = 0; i < n; i++)
        center[i] = columnStats(i, w, p, rows.data());
      for (int i = 0; i < n; i++)
        horizontal[i] = filter(i, w, center.data(), false);
      for (int i = 0; i < n; i++) {
        photoGrad(i, w, p, im, ref.data(), horizontal.data(), h, e, 1);
        float x = channel(grad[i], h), y = channel(ref[i], h);
        if (!std::isfinite(x) || (!p[i].m && x != 0))
          return 3;
        worst = fmaxf(worst, fabsf(x - y) / (1 + fabsf(y)));
      }
    }
    printf("%d square max normalized gradient error %g\n", w, worst);
    if (worst > .001f)
      return 4;
    cudaFree(im);
    cudaFree(grad);
    cudaFree(buffer);
    cudaFree(p);
  }
}
