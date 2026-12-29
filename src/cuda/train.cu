#include "accumulate.cuh"
#include <algorithm>
#include <cstring>
#include <cuda_runtime.h>
#include <cub/cub.cuh>
#include "splatter360/gaussian.hpp"
#include <stdexcept>
#include <chrono>
#include <string>
namespace s360::gs {
namespace {
void ck(cudaError_t r) {
  if (r != cudaSuccess)
    throw std::runtime_error(cudaGetErrorString(r));
}
template <class T> struct Buffer {
  T *p = nullptr;
  size_t size = 0;
  Buffer() = default;
  Buffer(const Buffer &) = delete;
  ~Buffer() { cudaFree(p); }
  void reserve(size_t n) {
    if (n > size) {
      ck(cudaFree(p));
      p = nullptr;
      size = 0;
      ck(cudaMalloc(&p, n * sizeof(T)));
      size = n;
    }
  }
  void upload(const T *src, size_t n) {
    reserve(n);
    ck(cudaMemcpy(p, src, n * sizeof(T), cudaMemcpyHostToDevice));
  }
  void read(T *dst, size_t n) {
    ck(cudaMemcpy(dst, p, n * sizeof(T), cudaMemcpyDeviceToHost));
  }
};
__global__ void projectAll(const State *s, Camera c, Params a, Screen *out,
                           Box *box, uint64_t *counts) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < a.n) {
    Box b = project(c, s[i].p, a.bands, out[i], a.enhanced);
    box[i] = b;
    counts[i] = b.count();
  }
}
__global__ void emit(const Box *box, const uint64_t *offset, int n, int tiles,
                     uint64_t *key, int *id) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n)
    return;
  Box b = box[i];
  int j = i ? int(offset[i - 1]) : 0;
  for (int y = b.t; y < b.b; y++)
    for (int x = b.l; x < b.r; x++) {
      key[j] = (uint64_t(y * tiles + x) << 32) | __float_as_uint(b.z);
      id[j++] = i;
    }
}
__global__ void ranges(const uint64_t *key, int n, Range *r) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= n)
    return;
  int tile = key[i] >> 32;
  if (i == 0 || int(key[i - 1] >> 32) != tile)
    r[tile].start = i;
  if (i == n - 1 || int(key[i + 1] >> 32) != tile)
    r[tile].end = i + 1;
}
template <bool Back>
__global__ void raster(const Screen *screen, const int *ids, const Range *range,
                       int w, int tiles, V *image, const V *loss, Screen *grad,
                       float *depth, const float *derivative) {
  __shared__ Screen batch[256];
  __shared__ int index[256];
  int t = threadIdx.x, tile = blockIdx.x;
  // Each warp shades an 8x4 patch, reducing partially covered warps.
  int x = (tile % tiles) * 16 + (t / 32 % 2) * 8 + t % 8,
      y = (tile / tiles) * 16 + (t / 64) * 4 + t / 8 % 4, i = y * w + x;
  Range r = range[tile];
  Ray ray;
  bool valid = x < w && y < w;
  V ref{}, dl{};
  float z = 0, dz = 0;
  if (Back && valid) {
    ref = image[i];
    dl = loss[i];
    if (depth) {
      z = depth[i];
      dz = derivative[i];
    }
  }
  for (int base = r.start; base < r.end; base += 256) {
    if (!__syncthreads_count(valid && ray.T > .0001f))
      break;
    if (base + t < r.end) {
      int id = ids[base + t];
      index[t] = id;
      batch[t] = screen[id];
    }
    __syncthreads();
    for (int j = 0; j < min(256, r.end - base); j++) {
      bool live = valid && ray.T > .0001f;
      if (!__any_sync(0xffffffff, live))
        break;
      Screen g{};
      bool hit =
          live && ray.hit<Back>(batch[j], x + .5f, y + .5f, ref, dl, g, z, dz);
      if (Back && __any_sync(0xffffffff, hit)) {
        accumulate(grad + index[j], g);
      }
    }
  }
  if (!Back && valid)
    image[i] = ray.rgb;
  if (!Back && valid && depth)
    depth[i] = ray.depth;
}
__global__ void compact(const Pixel *src, Pixel *dst, int w, int stride) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= w * w)
    return;
  unsigned r = 0, g = 0, b = 0, m = 255;
  for (int dy = 0; dy < stride; ++dy)
    for (int dx = 0; dx < stride; ++dx) {
      Pixel p = src[(i / w * stride + dy) * w * stride + i % w * stride + dx];
      r += p.r;
      g += p.g;
      b += p.b;
      m &= p.m;
    }
  unsigned n = stride * stride;
  dst[i] = {(unsigned char)((r + n / 2) / n), (unsigned char)((g + n / 2) / n),
            (unsigned char)((b + n / 2) / n), (unsigned char)m};
}
__global__ void depthLoss(const Pixel *p, const float *z, float *grad,
                          const float *prior, int w, float gain) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < w * w)
    grad[i] = p[i].m ? depthGradient(z[i], prior, i % w, i / w, w, gain) : 0;
}
__device__ float sum64(float a) {
  __shared__ float partial[2];
  for (int k = 16; k; k /= 2)
    a += __shfl_down_sync(0xffffffff, a, k);
  __syncthreads();
  if (threadIdx.x % 32 == 0)
    partial[threadIdx.x / 32] = a;
  __syncthreads();
  return partial[0] + partial[1];
}
__global__ void objective(const Pixel *truth, const V *image, V *loss, int w,
                          float inv) {
  int t = threadIdx.x, x = blockIdx.x * 8 + t % 8, y = blockIdx.y * 8 + t / 8,
      i = y * w + x;
  bool inside = x < w && y < w;
  Pixel p = inside ? truth[i] : Pixel{};
  V a = inside ? image[i] : V{};
  float d[3];
  for (int j = 0; j < 3; j++) {
    float u = channel(a, j), v = channel(p, j);
    Moments m;
    if (p.m)
      m.add(u, v);
    m.n = sum64(m.n);
    m.x = sum64(m.x);
    m.y = sum64(m.y);
    m.xx = sum64(m.xx);
    m.xy = sum64(m.xy);
    m.yy = sum64(m.yy);
    d[j] = p.m ? inv * m.derivative(u, v) : 0;
  }
  if (inside)
    loss[i] = {d[0], d[1], d[2]};
}
__global__ void fit(const V *image, const Pixel *truth, int n, Exposure e,
                    Exposure *out) {
  __shared__ float scratch[6 * 128];
  int t = threadIdx.x;
  for (int h = 0; h < 3; h++) {
    Moments m = sampleChannel(image, truth, n, h, t, 128);
    for (int k = 64; k; k /= 2) {
      if (t >= k && t < 2 * k) {
        int i = (t - k) * 6;
        scratch[i] = m.n;
        scratch[i + 1] = m.x;
        scratch[i + 2] = m.y;
        scratch[i + 3] = m.xx;
        scratch[i + 4] = m.xy;
      }
      __syncthreads();
      if (t < k) {
        int i = t * 6;
        m.n += scratch[i];
        m.x += scratch[i + 1];
        m.y += scratch[i + 2];
        m.xx += scratch[i + 3];
        m.xy += scratch[i + 4];
      }
      __syncthreads();
    }
    if (t == 0)
      fitChannel(e, h, m);
  }
  if (t == 0)
    *out = e;
}
template <int Pass>
__global__ void photo(const Pixel *p, const V *image, V *loss, int w, int h,
                      Exposure e, float norm, Moments *rows, V *center,
                      V *horizontal) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i >= w * w)
    return;
  if constexpr (Pass == 0)
    rows[i] = rowStats(i, w, p, image, h, e);
  if constexpr (Pass == 1)
    center[i] = columnStats(i, w, p, rows);
  if constexpr (Pass == 2)
    horizontal[i] = filter(i, w, center, false);
  if constexpr (Pass == 3)
    photoGrad(i, w, p, image, loss, horizontal, h, e, norm);
}
__global__ void optimize(State *s, Camera c, Params a, const Screen *grad,
                         const Box *b, int *bad, const Screen *screen) {
  int i = blockIdx.x * blockDim.x + threadIdx.x;
  if (i < a.n && b[i].count()) {
    State &v = s[i];
    update(v, c, grad[i], a, i < a.background, &screen[i]);
    for (int j = 0; j < 11 + 3 * a.bands; j++)
      if (!isfinite(v.p[j] + v.m[j] + v.v[j]))
        atomicExch(bad, 1);
  }
}
struct GPU : Engine {
  const std::vector<View> &views;
  Buffer<State> state;
  Buffer<Screen> screen, grad;
  Buffer<Box> box;
  Buffer<uint64_t> count, offset, key, sorted;
  Buffer<int> id, order, bad;
  Buffer<unsigned char> scratch;
  Buffer<Range> range;
  Buffer<V> image, loss, center, horizontal;
  Buffer<Moments> rows;
  Buffer<Exposure> exposure;
  Buffer<Pixel> data, small;
  Buffer<float> depth, derivative, prior;
  std::vector<float> inv;
  // The host owns packed RGB/mask images. Only training targets visit
  // device memory. Reuse one pinned staging page after each completed draw.
  struct Transfer {
    Pixel *host = nullptr;
    cudaStream_t stream = nullptr;
    cudaEvent_t ready = nullptr;
    ~Transfer() {
      if (stream) {
        cudaStreamSynchronize(stream);
        cudaStreamDestroy(stream);
      }
      if (ready)
        cudaEventDestroy(ready);
      if (host)
        cudaFreeHost(host);
    }
  } copy;
  std::vector<int> slot, owner;
  std::vector<uint64_t> age;
  uint64_t clock = 0;
  size_t pixels;
  GPU(const std::vector<View> &v, int cap, int mib)
      : views(v), slot(v.size(), -1), pixels(v.front().pixels.size()) {
    size_t freeBytes, total;
    ck(cudaMemGetInfo(&freeBytes, &total));
    const size_t reserve = (size_t(1536) << 20) +
                           size_t(cap) * (sizeof(State) + 128) +
                           pixels * 2 * sizeof(V);
    size_t budget = std::min(size_t(mib) << 20,
                             freeBytes > reserve ? freeBytes - reserve : 0);
    size_t count = 0;
    for (auto &view : v) {
      if (!view.eval)
        count++;
      int valid = 0;
      for (auto x : view.pixels)
        valid += bool(x.m);
      inv.push_back(1.f / (3 * std::max(1, valid)));
    }
    count = std::min(count, budget / (pixels * sizeof(Pixel)));
    state.reserve(cap);
    while (count) {
      auto rc = cudaMalloc(&data.p, count * pixels * sizeof(Pixel));
      if (rc == cudaSuccess)
        break;
      if (rc != cudaErrorMemoryAllocation)
        ck(rc);
      cudaGetLastError();
      count /= 2;
    }
    if (!count)
      throw std::runtime_error("Insufficient CUDA image cache for one view. "
                               "Check --cache-mib and free VRAM.");
    data.size = count * pixels;
    cacheBytes = data.size * sizeof(Pixel);
    owner.resize(count, -1);
    age.resize(count);
    ck(cudaStreamCreateWithFlags(&copy.stream, cudaStreamNonBlocking));
    ck(cudaEventCreateWithFlags(&copy.ready, cudaEventDisableTiming));
    ck(cudaMallocHost(&copy.host, pixels * sizeof(Pixel)));
    bad.reserve(1);
    ck(cudaMemset(bad.p, 0, sizeof(int)));
  }
  const Pixel *target(int idx) {
    int &loc = slot[idx];
    if (loc < 0) {
      loc = int(std::min_element(age.begin(), age.end()) - age.begin());
      if (owner[loc] >= 0)
        slot[owner[loc]] = -1;
      owner[loc] = idx;
      size_t bytes = pixels * sizeof(Pixel);
      std::memcpy(copy.host, views[idx].pixels.data(), bytes);
      ck(cudaMemcpyAsync(data.p + loc * pixels, copy.host, bytes,
                         cudaMemcpyHostToDevice, copy.stream));
      ck(cudaEventRecord(copy.ready, copy.stream));
      uploads++;
      uploadBytes += bytes;
    }
    age[loc] = ++clock;
    return data.p + loc * pixels;
  }
  void load(const std::vector<State> &s) override {
    state.upload(s.data(), s.size());
  }
  void save(std::vector<State> &s) override {
    state.read(s.data(), s.size());
    int failed;
    bad.read(&failed, 1);
    if (failed)
      throw std::runtime_error("Invalid CUDA state");
  }
  struct Event {
    cudaEvent_t e;
    Event() { ck(cudaEventCreate(&e)); }
    ~Event() { cudaEventDestroy(e); }
    void mark() { ck(cudaEventRecord(e)); }
  } events[6];
  void draw(int idx, Params a, std::vector<V> *render) override {
    Camera c = views[idx].cam;
    int n = a.n, w = c.w, tiles = (w + 15) / 16, blocks = (n + 127) / 128;
    int pix = w * w;
    const auto &targetDepth = views[idx].depth;
    bool regularize = !render && !targetDepth.empty() && a.depthWeight > 0;
    if (regularize) {
      depth.reserve(pix);
      derivative.reserve(pix);
      prior.upload(targetDepth.data(), targetDepth.size());
    }
    float *z = regularize ? depth.p : nullptr;
    screen.reserve(n);
    grad.reserve(n);
    box.reserve(n);
    count.reserve(n);
    offset.reserve(n);
    image.reserve(pix);
    loss.reserve(pix);
    range.reserve(tiles * tiles);
    auto truth = render ? nullptr : target(idx);
    events[0].mark();
    projectAll<<<blocks, 128>>>(state.p, c, a, screen.p, box.p, count.p);
    events[1].mark();
    size_t bytes = 0;
    ck(cub::DeviceScan::InclusiveSum(nullptr, bytes, count.p, offset.p, n));
    scratch.reserve(bytes);
    ck(cub::DeviceScan::InclusiveSum(scratch.p, bytes, count.p, offset.p, n));
    uint64_t total;
    ck(cudaMemcpy(&total, offset.p + n - 1, sizeof(total),
                  cudaMemcpyDeviceToHost));
    if (total > 16000000)
      throw std::runtime_error("Tile intersection budget exceeded");
    peakPairs = std::max(total, peakPairs);
    int m = int(total);
    ck(cudaMemset(range.p, 0, sizeof(Range) * tiles * tiles));
    if (m) {
      size_t alloc = std::min(16000000, m + m / 4 + 256);
      key.reserve(alloc);
      sorted.reserve(alloc);
      id.reserve(alloc);
      order.reserve(alloc);
      emit<<<blocks, 128>>>(box.p, offset.p, n, tiles, key.p, id.p);
      int bits = 32;
      while ((1ULL << (bits - 32)) <= unsigned(tiles * tiles))
        bits++;
      ck(cub::DeviceRadixSort::SortPairs(nullptr, bytes, key.p, sorted.p, id.p,
                                         order.p, m, 0, bits));
      scratch.reserve(bytes);
      ck(cub::DeviceRadixSort::SortPairs(scratch.p, bytes, key.p, sorted.p,
                                         id.p, order.p, m, 0, bits));
      ranges<<<(m + 127) / 128, 128>>>(sorted.p, m, range.p);
    }
    events[2].mark();
    raster<false><<<tiles * tiles, 256>>>(screen.p, order.p, range.p, w, tiles,
                                          image.p, nullptr, nullptr, z,
                                          nullptr);
    if (render) {
      render->resize(pix);
      image.read(render->data(), pix);
      return;
    }
    events[3].mark();
    ck(cudaStreamWaitEvent(nullptr, copy.ready, 0));
    float norm = inv[idx] * a.stride * a.stride;
    if (a.stride > 1) {
      small.reserve(pix);
      compact<<<(pix + 255) / 256, 256>>>(truth, small.p, w, a.stride);
      truth = small.p;
    }
    if (z)
      depthLoss<<<(pix + 255) / 256, 256>>>(truth, z, derivative.p, prior.p, w,
                                            3 * norm * a.depthWeight);
    if (a.enhanced) {
      center.reserve(pix);
      horizontal.reserve(pix);
      rows.reserve(pix);
      exposure.reserve(1);
      fit<<<1, 128>>>(image.p, truth, pix, a.exposure, exposure.p);
      for (int h = 0; h < 3; h++) {
        photo<0><<<(pix + 255) / 256, 256>>>(truth, image.p, loss.p, w, h,
                                             a.exposure, norm, rows.p, center.p,
                                             horizontal.p);
        photo<1><<<(pix + 255) / 256, 256>>>(truth, image.p, loss.p, w, h,
                                             a.exposure, norm, rows.p, center.p,
                                             horizontal.p);
        photo<2><<<(pix + 255) / 256, 256>>>(truth, image.p, loss.p, w, h,
                                             a.exposure, norm, rows.p, center.p,
                                             horizontal.p);
        photo<3><<<(pix + 255) / 256, 256>>>(truth, image.p, loss.p, w, h,
                                             a.exposure, norm, rows.p, center.p,
                                             horizontal.p);
      }
    } else
      objective<<<dim3((w + 7) / 8, (w + 7) / 8), 64>>>(truth, image.p, loss.p,
                                                        w, norm);
    ck(cudaMemset(grad.p, 0, n * sizeof(Screen)));
    raster<true><<<tiles * tiles, 256>>>(screen.p, order.p, range.p, w, tiles,
                                         image.p, loss.p, grad.p, z,
                                         derivative.p);
    events[4].mark();
    optimize<<<blocks, 128>>>(state.p, c, a, grad.p, box.p, bad.p, screen.p);
    events[5].mark();
    ck(cudaGetLastError());
    ck(cudaEventSynchronize(events[5].e));
    if (a.enhanced)
      exposure.read(&fitted, 1);
    for (int i = 0; i < 5; i++) {
      float dt;
      ck(cudaEventElapsedTime(&dt, events[i].e, events[i + 1].e));
      times[i] += dt;
    }
  }
};
} // namespace
std::unique_ptr<Engine> gpu(const std::vector<View> &v, int cap, int mib) {
  return std::make_unique<GPU>(v, cap, mib);
}
} // namespace s360::gs
