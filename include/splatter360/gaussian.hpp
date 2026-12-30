#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include <memory>
#ifdef __CUDACC__
#define GS __host__ __device__ inline
#else
#define GS inline
#endif
namespace s360::gs {
struct V {
  float x, y, z;
};
GS V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
GS V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
GS V operator*(V a, float s) { return {a.x * s, a.y * s, a.z * s}; }
GS float dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
GS V cross(V a, V b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
GS float limit(float x, float l, float h) { return fminf(h, fmaxf(l, x)); }
GS V rotate(float w, V v, V p) { return p + cross(v, p * w + cross(v, p)) * 2; }
struct Camera {
  V r[3], t;
  float f, cx, cy;
  int w;
};
struct Pixel {
  unsigned char r, g, b, m;
};
struct View {
  Camera cam;
  std::vector<Pixel> pixels;
  bool eval;
  std::vector<float> depth;
};
// 3 means, 3 log scales, wxyz, opacity logit, 16 RGB SH triples.
constexpr int D = 59;
struct State {
  float p[D], m[D], v[D], score, seen;
  float maxRadius, mass;
  int updates, firstView, diverse;
};
struct Screen {
  float x, y, a, b, c, alpha;
  V color;
  float inverse, mass, rawAlpha;
  V compensation;
};
struct Box {
  int l, r, t, b;
  float z;
  GS int count() const { return (r - l) * (b - t); }
};
struct Range {
  int start, end;
};
struct Exposure {
  float gain[3] = {1, 1, 1}, bias[3] = {};
};
struct Params {
  int n, step, bands;
  float lr;
  int background = 0;
  float depthWeight = 0;
  int stride = 1;
  bool enhanced = false;
  int view = 0;
  Exposure exposure{};
  bool gaussian = false, fitExposure = false;
  float confidence = 1;
};
struct Engine {
  virtual ~Engine() = default;
  virtual void load(const std::vector<State> &) = 0;
  virtual void save(std::vector<State> &) = 0;
  virtual void draw(int view, Params, std::vector<V> *render) = 0;
  Exposure fitted{};
  double times[5]{};
  uint64_t peakPairs = 0, cacheBytes = 0, uploads = 0, uploadBytes = 0;
};
std::unique_ptr<Engine> cpu(const std::vector<View> &, int);
#ifdef S360_CUDA
std::unique_ptr<Engine> gpu(const std::vector<View> &, int, int);
#endif
// Differentiate the SH basis with respect to the viewing direction.
struct Jet {
  float a;
  V d;
};
GS Jet operator*(Jet a, Jet b) { return {a.a * b.a, a.d * b.a + b.d * a.a}; }
GS Jet operator*(Jet a, float b) { return {a.a * b, a.d * b}; }
GS Jet operator-(Jet a, Jet b) { return {a.a - b.a, a.d - b.d}; }
GS void basis(V u, Jet *h, int k) {
  Jet x{u.x, {1, 0, 0}}, y{u.y, {0, 1, 0}}, z{u.z, {0, 0, 1}}, one{1, {}};
  h[0] = one * .282094792f;
  if (k <= 1)
    return;
  h[1] = y * -.488602512f;
  h[2] = z * .488602512f;
  h[3] = x * -.488602512f;
  if (k <= 4)
    return;
  h[4] = x * y * 1.09254843f;
  h[5] = y * z * -1.09254843f;
  h[6] = (z * z * 3 - one) * .315391565f;
  h[7] = x * z * -1.09254843f;
  h[8] = (x * x - y * y) * .546274215f;
  if (k <= 9)
    return;
  h[9] = y * (x * x * 3 - y * y) * -.59004359f;
  h[10] = x * y * z * 2.89061144f;
  h[11] = y * (z * z * 5 - one) * -.4570458f;
  h[12] = z * (z * z * 5 - one * 3) * .37317633f;
  h[13] = x * (z * z * 5 - one) * -.4570458f;
  h[14] = z * (x * x - y * y) * 1.44530572f;
  h[15] = x * (x * x - y * y * 3) * -.59004359f;
}
GS V triple(const float *p) { return {p[0], p[1], p[2]}; }
GS void put(float *p, V a) {
  p[0] = a.x;
  p[1] = a.y;
  p[2] = a.z;
}
GS V axis(int j) { return {float(j == 0), float(j == 1), float(j == 2)}; }
struct Frame {
  V u, v, dir, q;
  float w, ix, iy, fz, z, len;
  GS Frame(Camera c, const float *p) {
    V mu = triple(p);
    z = dot(c.r[2], mu) + c.t.z;
    float inv = 1 / fmaxf(z, 1e-5f);
    ix = (dot(c.r[0], mu) + c.t.x) * inv;
    iy = (dot(c.r[1], mu) + c.t.y) * inv;
    fz = c.f * inv;
    u = (c.r[0] - c.r[2] * ix) * fz;
    v = (c.r[1] - c.r[2] * iy) * fz;
    dir = c.r[0] * c.t.x + c.r[1] * c.t.y + c.r[2] * c.t.z + mu;
    len = sqrtf(fmaxf(dot(dir, dir), 1e-12f));
    dir = dir * (1 / len);
    w = p[6];
    q = triple(p + 7);
  }
  GS V column(int j, const float *p) const {
    return rotate(w, q, axis(j)) * expf(p[3 + j]);
  }
};
GS Box project(Camera c, const float *p, int k, Screen &s, bool aa = false) {
  Frame f(c, p);
  if (f.z < .005f || fabsf(f.ix) > 3 || fabsf(f.iy) > 3)
    return {};
  float a = .3f, b = 0, d = .3f;
  for (int i = 0; i < 3; i++) {
    V m = f.column(i, p);
    float x = dot(m, f.u), y = dot(m, f.v);
    a += x * x;
    b += x * y;
    d += y * y;
  }
  float det = a * d - b * b;
  if (!(det > 1e-6f))
    return {};
  s.inverse = 1 / f.z;
  s.x = c.f * f.ix + c.cx;
  s.y = c.f * f.iy + c.cy;
  s.a = d / det;
  s.b = -b / det;
  s.c = a / det;
  s.rawAlpha = s.alpha = 1 / (1 + expf(-p[10]));
  s.compensation = {};
  s.mass = 0;
  if (aa) {
    // Preserve integrated opacity under the 0.3 pixel covariance filter.
    // Differentiate log amplitude w.r.t. the two diagonal terms and shared
    // off-diagonal.
    float raw = (a - .3f) * (d - .3f) - b * b;
    float ratio = limit(raw / det, 1e-5f, 1.f);
    s.alpha *= sqrtf(ratio);
    if (ratio > 1e-5f && ratio < 1)
      s.compensation = {.5f * ((d - .3f) / raw - s.a), -b / raw - s.b,
                        .5f * ((a - .3f) / raw - s.c)};
  }
  int n = (c.w + 15) / 16;
  float rx = 3.6f * sqrtf(a), ry = 3.6f * sqrtf(d);
  Box box{int(limit(floorf((s.x - rx) / 16), 0, n)),
          int(limit(ceilf((s.x + rx) / 16), 0, n)),
          int(limit(floorf((s.y - ry) / 16), 0, n)),
          int(limit(ceilf((s.y + ry) / 16), 0, n)), f.z};
  if (!box.count())
    return {};
  Jet h[16];
  basis(f.dir, h, k);
  s.color = {.5f, .5f, .5f};
  for (int i = 0; i < k; i++)
    s.color = s.color + triple(p + 11 + 3 * i) * h[i].a;
  return box;
}
// g.a,g.b,g.c are adjoints of covariance entries xx, xy (both), yy.
GS void adjoint(Camera c, const float *p, int k, Screen g, float *grad) {
  Frame f(c, p);
  V torque{}, du{}, dv{};
  for (int i = 0; i < 3; i++) {
    V m = f.column(i, p);
    float x = dot(m, f.u), y = dot(m, f.v);
    float dx = 2 * g.a * x + g.b * y, dy = 2 * g.c * y + g.b * x;
    V dm = f.u * dx + f.v * dy;
    grad[3 + i] = dot(m, dm);
    torque = torque + cross(m, dm);
    du = du + m * dx;
    dv = dv + m * dy;
  }
  grad[6] = -2 * dot(torque, f.q);
  put(grad + 7, (torque * f.w + cross(torque, f.q)) * 2);
  grad[10] = g.alpha;
  V rz = c.r[2];
  V pos = f.u * (g.x - dot(du, rz) / f.z) + f.v * (g.y - dot(dv, rz) / f.z) -
          rz * ((dot(du, f.u) + dot(dv, f.v)) / f.z);
  Jet h[16];
  basis(f.dir, h, k);
  V dir{};
  for (int i = 0; i < k; i++) {
    put(grad + 11 + 3 * i, g.color * h[i].a);
    dir = dir + h[i].d * dot(g.color, triple(p + 11 + 3 * i));
  }
  pos = pos - rz * (g.inverse / (f.z * f.z));
  put(grad, pos + (dir - f.dir * dot(dir, f.dir)) * (1 / f.len));
}
struct Ray {
  V rgb{};
  float T = 1, depth = 0;
  // Replaying front-to-back avoids storing per-pixel lists. The residual
  // contains the premultiplied contribution of everything behind this hit.
  template <bool Back>
  GS bool hit(Screen s, float x, float y, V target, V loss, Screen &g,
              float finalDepth = 0, float dDepth = 0) {
    x -= s.x;
    y -= s.y;
    float u = s.a * x + s.b * y, v = s.b * x + s.c * y;
    float t = x * u + y * v;
    if (t > 12)
      return false;
    float alpha = s.alpha * expf(-.5f * t);
    if (alpha < .001f)
      return false;
    float weight = T * alpha;
    rgb = rgb + s.color * weight;
    depth += weight * s.inverse;
    if (Back) {
      float da =
          dot(loss, s.color * weight - (target - rgb) * (alpha / (1 - alpha)));
      // Premultiplied inverse depth has the same transmittance coupling
      // as RGB. Include both occlusion and the direct derivative of 1/z.
      da += dDepth *
            (weight * s.inverse - (finalDepth - depth) * alpha / (1 - alpha));
      g = {da * u,
           da * v,
           .5f * da * u * u,
           da * u * v,
           .5f * da * v * v,
           da * (1 - s.rawAlpha),
           loss * weight,
           dDepth * weight,
           weight,
           0,
           {}};
      g.a += da * s.compensation.x;
      g.b += da * s.compensation.y;
      g.c += da * s.compensation.z;
    }
    T *= 1 - alpha;
    return true;
  }
};
constexpr int priorSide = 96;
GS float depthGradient(float prediction, const float *prior, int x, int y,
                       int w, float gain) {
  if (!prior || gain <= 0)
    return 0;
  int i = ((2 * y + 1) * priorSide / (2 * w)) * priorSide +
          (2 * x + 1) * priorSide / (2 * w);
  float z = prior[i];
  if (!(z > 0))
    return 0;
  // Relative L1 with a bounded denominator for distant surfaces.
  return gain * ((prediction > z) - (prediction < z)) / fmaxf(z, .25f);
}
GS float rate(int i, float lr) {
  return i < 3     ? lr
         : i < 6   ? .009f
         : i < 10  ? .003f
         : i == 10 ? .045f
         : i < 14  ? .018f
                   : .0015f;
}
GS void update(State &s, Camera c, Screen g, Params a, bool fixed = false,
               const Screen *screen = nullptr) {
  if (a.enhanced) {
    if (!(g.mass > 0))
      return;
    a.step = ++s.updates;
    if (!fixed && screen) {
      float det = screen->a * screen->c - screen->b * screen->b;
      if (det > 0)
        s.maxRadius = fmaxf(
            s.maxRadius, 3.6f * sqrtf(fmaxf(screen->a, screen->c) / det) / c.w);
      s.mass += g.mass;
      if (!s.firstView)
        s.firstView = a.view + 1;
      if (s.firstView != a.view + 1)
        s.diverse = 1;
    }
  }
  float grad[D];
  // Background anchors only learn the constant RGB term. No geometry
  // or view-dependent gradients are needed on the distant shell.
  if (fixed)
    put(grad + 11, g.color * .282094792f);
  else {
    adjoint(c, s.p, a.bands, g, grad);
    s.score += sqrtf(g.x * g.x + g.y * g.y);
    s.seen++;
  }
  float correction =
      sqrtf(1 - powf(.999f, float(a.step))) / (1 - powf(.9f, float(a.step)));
  for (int i = fixed ? 11 : 0; i < (fixed ? 14 : 11 + 3 * a.bands); i++) {
    float x = grad[i];
    s.m[i] = .9f * s.m[i] + .1f * x;
    s.v[i] = .999f * s.v[i] + .001f * x * x;
    s.p[i] -= rate(i, a.lr) * correction * s.m[i] / (sqrtf(s.v[i]) + 1e-8f);
    if (i >= 3 && i <= 5)
      s.p[i] = limit(s.p[i], -10, -.4f);
  }
  if (fixed)
    return;
  s.p[10] = limit(s.p[10], -10, 6);
  float norm = 0;
  for (int i = 6; i < 10; i++)
    norm += s.p[i] * s.p[i];
  for (int i = 6; i < 10; i++)
    s.p[i] /= sqrtf(norm);
}
// Masked population moments in non-overlapping 8x8 windows.
struct Moments {
  float n = 0, x = 0, y = 0, xx = 0, xy = 0, yy = 0;
  GS void add(float a, float b) {
    n++;
    x += a;
    y += b;
    xx += a * a;
    xy += a * b;
    yy += b * b;
  }
  GS float derivative(float a, float b) const {
    float u = x / n, v = y / n, A = 2 * u * v + .0001f,
          B = 2 * (xy / n - u * v) + .0009f, C = u * u + v * v + .0001f,
          E = (xx + yy) / n - u * u - v * v + .0009f;
    float ds =
        2 * ((v * B + A * (b - v)) - A * B * (u / C + (a - u) / E)) / (C * E);
    return .8f * ((a > b) - (a < b)) - .1f * ds;
  }
};
GS float channel(V v, int j) { return j == 0 ? v.x : j == 1 ? v.y : v.z; }
GS float channel(Pixel v, int j) {
  return (j == 0 ? v.r : j == 1 ? v.g : v.b) / 255.f;
}
// A separable masked Gaussian. The reverse pass applies the transpose
// of both filters, including centers near clipped image and mask edges.
GS float gaussian(int d) {
  constexpr float kernel[] = {1.f,         .800737403f, .411112291f,
                              .135335283f, .028565501f, .003865920f};
  return kernel[d < 0 ? -d : d];
}
GS void combine(Moments &a, Moments b, float t) {
  a.n += t * b.n;
  a.x += t * b.x;
  a.y += t * b.y;
  a.xx += t * b.xx;
  a.xy += t * b.xy;
  a.yy += t * b.yy;
}
GS float predicted(V v, Exposure e, int h) {
  return channel(v, h) * e.gain[h] + e.bias[h];
}
GS Moments rowStats(int i, int w, const Pixel *truth, const V *image, int h,
                    Exposure e) {
  Moments m;
  for (int d = -5; d <= 5; d++) {
    if (i % w + d < 0 || i % w + d >= w || !truth[i + d].m)
      continue;
    Moments p;
    p.add(predicted(image[i + d], e, h), channel(truth[i + d], h));
    combine(m, p, gaussian(d));
  }
  return m;
}
GS V coefficients(Moments m) {
  float u = m.x / m.n, v = m.y / m.n, A = 2 * u * v + .0001f,
        B = 2 * (m.xy / m.n - u * v) + .0009f, C = u * u + v * v + .0001f,
        E = (m.xx + m.yy) / m.n - u * u - v * v + .0009f;
  float s = A * B / (C * E);
  return V{(v * B - A * v) / (C * E) - s * (u / C - u / E), -s / E,
           A / (C * E)} *
         (2 / m.n);
}
// At each center dSSIM/dx_j = K_j * (c0 + c1*x_j + c2*y_j).
GS V columnStats(int i, int w, const Pixel *truth, const Moments *rows) {
  if (!truth[i].m)
    return {};
  Moments m;
  for (int d = -5; d <= 5; d++)
    if (i + d * w >= 0 && i + d * w < w * w)
      combine(m, rows[i + d * w], gaussian(d));
  return coefficients(m);
}
GS V filter(int i, int w, const V *src, bool vertical) {
  int pos = vertical ? i / w : i % w;
  V sum{};
  for (int d = -5; d <= 5; d++)
    if (pos + d >= 0 && pos + d < w)
      sum = sum + src[i + d * (vertical ? w : 1)] * gaussian(d);
  return sum;
}
GS float photoDerivative(float x, float y, V coeff, float scale) {
  return scale * (.8f * ((x > y) - (x < y)) -
                  .2f * (coeff.x + x * coeff.y + y * coeff.z));
}
GS void photoGrad(int i, int w, const Pixel *truth, const V *image, V *loss,
                  const V *rows, int h, Exposure e, float inv) {
  float grad = 0;
  if (truth[i].m) {
    V coeff = filter(i, w, rows, true);
    float x = predicted(image[i], e, h), y = channel(truth[i], h);
    grad = photoDerivative(x, y, coeff, inv * e.gain[h]);
  }
  if (h == 0)
    loss[i].x = grad;
  else if (h == 1)
    loss[i].y = grad;
  else
    loss[i].z = grad;
}
// Damped ridge regression on a uniform sample, with an identity prior.
// Each training view owns its own RGB transform. Held-outs stay untouched.
GS void fitChannel(Exposure &e, int h, Moments m) {
  if (m.n < 32)
    return;
  float x = m.x / m.n, y = m.y / m.n;
  float gain = limit(
      (m.xy / m.n - x * y + .015f) / (m.xx / m.n - x * x + .015f), .8f, 1.2f);
  float bias = limit((y - x * gain) * .6f, -.05f, .05f);
  e.gain[h] += .15f * (gain - e.gain[h]);
  e.bias[h] += .15f * (bias - e.bias[h]);
}
GS Moments sampleChannel(const V *image, const Pixel *p, int n, int h,
                         int start, int stride) {
  Moments m;
  int count = n < 4096 ? n : 4096;
  for (int j = start; j < count; j += stride) {
    int i = int(((2LL * j + 1) * n) / (2 * count));
    if (p[i].m)
      m.add(channel(image[i], h), channel(p[i], h));
  }
  return m;
}
GS int bands(int step) {
  return step < 500 ? 1 : step < 1200 ? 4 : step < 2000 ? 9 : 16;
}
} // namespace s360::gs
#undef GS
