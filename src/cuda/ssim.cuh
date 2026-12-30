#pragma once
// Included within s360::gs. A 32x16 tile has a five-pixel halo on each
// side. Keep horizontal intermediates in shared memory in both passes.
template <bool Back>
__global__ void ssimTile(const Pixel *truth, const V *image, V *loss, V *center,
                         int w, int h, Exposure e, float norm) {
  constexpr int width = 32, height = 16, rows = height + 10, pitch = width + 10;
  __shared__ V input[rows * pitch];
  __shared__ float horizontal[Back ? 3 : 6][rows * width];
  int tid = threadIdx.x, x0 = blockIdx.x * width, y0 = blockIdx.y * height;
  for (int k = tid; k < rows * pitch; k += 256) {
    int x = x0 + k % pitch - 5, y = y0 + k / pitch - 5;
    V value{};
    if (x >= 0 && x < w && y >= 0 && y < w) {
      int i = y * w + x;
      if constexpr (Back)
        value = center[i];
      else if (truth[i].m)
        value = {predicted(image[i], e, h), channel(truth[i], h), 1};
    }
    input[k] = value;
  }
  __syncthreads();
  for (int k = tid; k < rows * width; k += 256) {
    int pos = k / width * pitch + k % width;
    V first{};
    [[maybe_unused]] V second{};
#pragma unroll
    for (int d = 0; d < 11; d++) {
      auto v = input[pos + d];
      float t = gaussian(d - 5);
      first = first + v * t;
      if constexpr (!Back)
        second = second + V{v.x * v.x, v.x * v.y, v.y * v.y} * t;
    }
    horizontal[0][k] = first.x;
    horizontal[1][k] = first.y;
    horizontal[2][k] = first.z;
    if constexpr (!Back) {
      horizontal[3][k] = second.x;
      horizontal[4][k] = second.y;
      horizontal[5][k] = second.z;
    }
  }
  __syncthreads();
  for (int k = tid; k < width * height; k += 256) {
    int x = x0 + k % width, y = y0 + k / width;
    if (x >= w || y >= w)
      continue;
    int i = y * w + x;
    float sums[Back ? 3 : 6] = {};
#pragma unroll
    for (int j = 0; j < (Back ? 3 : 6); j++) {
#pragma unroll
      for (int d = 0; d < 11; d++)
        sums[j] += horizontal[j][k + d * width] * gaussian(d - 5);
    }
    if constexpr (Back) {
      float v =
          truth[i].m
              ? photoDerivative(predicted(image[i], e, h), channel(truth[i], h),
                                {sums[0], sums[1], sums[2]}, norm * e.gain[h])
              : 0;
      if (h == 0)
        loss[i].x = v;
      else if (h == 1)
        loss[i].y = v;
      else
        loss[i].z = v;
    } else {
      center[i] = truth[i].m ? coefficients({sums[2], sums[0], sums[1], sums[3],
                                             sums[4], sums[5]})
                             : V{};
    }
  }
}
inline void gaussianLoss(const Pixel *truth, const V *image, V *loss, V *center,
                         int w, Exposure e, float norm) {
  dim3 grid((w + 31) / 32, (w + 15) / 16);
  for (int h = 0; h < 3; h++) {
    ssimTile<false><<<grid, 256>>>(truth, image, loss, center, w, h, e, norm);
    ssimTile<true><<<grid, 256>>>(truth, image, loss, center, w, h, e, norm);
  }
}
