/** @file engine.cpp Browser short-baseline reconstruction and native Gaussian
 * training. */
#include "splatter360/gaussian.hpp"
#include "splatter360/projection.hpp"
#include <Eigen/Dense>
#include <emscripten.h>
#include <algorithm>
#include <random>
#include "colmap/geometry.hpp"
#include "colmap/robust.hpp"
using namespace s360::gs;
using namespace Eigen;
using M = Matrix3d;
using P = Vector3d;
using Q = Vector2d;
using std::vector;
#define API extern "C" EMSCRIPTEN_KEEPALIVE
static vector<View> views;
static vector<State> cloud;
static std::unique_ptr<Engine> engine;
static vector<Pixel> render;
static vector<float> output;
static int w, steps;
static float f;
static Params params;
static int tracked, inliers;
static V vec(P p) { return {float(p.x()), float(p.y()), float(p.z())}; }
static P ray(double x, double y) {
  return {(x - (w - 1) * .5) / f, (y - (w - 1) * .5) / f, 1};
}
static Q pixel(P p) {
  return p.head<2>() * (f / p.z()) + Q::Constant((w - 1) * .5);
}
API Pixel *frame(int size, float degrees) {
  if (size < 128 || size > 768 || views.size() >= 90 || degrees < 15 ||
      degrees > 125)
    return nullptr;
  w = size;
  f = .5 * w / std::tan(degrees * s360::pi / 360);
  views.emplace_back();
  views.back().pixels.resize(w * w);
  return views.back().pixels.data();
}
// Packed MAX2 strips are downsampled by the decoder canvas before resampling.
static vector<Pixel> strips;
API Pixel *strip(int row) {
  strips.resize(2 * 1472 * 480);
  return strips.data() + row * 1472 * 480;
}
API void rectify(float yaw, float pitch) {
  s360::Rig rig{w, w, 0, cosf(yaw), sinf(yaw), cosf(pitch), sinf(pitch), 1 / f};
  auto data = reinterpret_cast<uint8_t *>(strips.data());
  for (int y = 0; y < w; y++)
    for (int x = 0; x < w; x++) {
      auto q = s360::project(s360::direction(rig, x, y));
      auto &p = views.back().pixels[y * w + x];
      for (int k = 0; k < 3; k++) {
        auto sample = [&](float u) {
          return s360::interp(data + q.row * 1472 * 480 * 4 + k, 1472 * 4, 4,
                              1472, 480, (u + .5f) / 4 - .5f,
                              (q.y + .5f) / 4 - .5f);
        };
        reinterpret_cast<uint8_t *>(&p)[k] = std::lround(
            sample(q.x) * (1 - q.weight) + sample(q.second) * q.weight);
      }
      p.m = 255;
    }
}
struct Image {
  int n;
  vector<float> a;
  float at(double x, double y) const {
    int i = int(y) * n + int(x);
    double u = x - int(x), v = y - int(y);
    return (1 - v) * (a[i] * (1 - u) + a[i + 1] * u) +
           v * (a[i + n] * (1 - u) + a[i + n + 1] * u);
  }
  bool inside(Q p, int m = 5) const {
    return p.minCoeff() >= m && p.maxCoeff() < n - m - 1;
  }
};
using Pyramid = vector<Image>;
static Pyramid pyramid(const View &v) {
  Pyramid levels;
  Image im{w, {}};
  for (auto p : v.pixels)
    im.a.push_back((p.r + 2 * p.g + p.b) * .25f);
  levels.push_back(std::move(im));
  while (levels.back().n >= 96) {
    auto &a = levels.back();
    Image b{a.n / 2, {}};
    for (int y = 0; y < b.n; y++)
      for (int x = 0; x < b.n; x++)
        b.a.push_back(a.at(2 * x + .5, 2 * y + .5));
    levels.push_back(std::move(b));
  }
  return levels;
}
// Pyramidal Lucas-Kanade with forward/backward rejection.
static bool flow(const Pyramid &a, const Pyramid &b, Q p, Q &q) {
  Q shift = Q::Zero();
  for (int l = int(a.size()) - 1; l >= 0; l--) {
    Q c = (p.array() + .5) / (1 << l) - .5;
    shift *= 2;
    if (!a[l].inside(c))
      continue;
    for (int k = 0; k < 12; k++) {
      if (!b[l].inside(c + shift))
        return false;
      double xx = 0, xy = 0, yy = 0, xr = 0, yr = 0, e = 0;
      for (int y = -3; y <= 3; y++)
        for (int x = -3; x <= 3; x++) {
          double u = c.x() + x, v = c.y() + y;
          double dx = (a[l].at(u + 1, v) - a[l].at(u - 1, v)) * .5;
          double dy = (a[l].at(u, v + 1) - a[l].at(u, v - 1)) * .5;
          double r = a[l].at(u, v) - b[l].at(u + shift.x(), v + shift.y());
          xx += dx * dx;
          xy += dx * dy;
          yy += dy * dy;
          xr += dx * r;
          yr += dy * r;
          e += std::abs(r);
        }
      double det = xx * yy - xy * xy;
      if (det < 100 || det < 3 * (xx + yy))
        return false;
      Q d((yy * xr - xy * yr) / det, (xx * yr - xy * xr) / det);
      shift += d;
      if (!l && (k == 11 || d.norm() < .04) && e > 49 * 12)
        return false;
      if (d.norm() < .04)
        break;
    }
  }
  q = p + shift;
  return b.front().inside(q);
}
struct Pair {
  P a, b;
};
static vector<Pair> tracks(const Pyramid &a, const Pyramid &b) {
  vector<Pair> matches;
  for (int y = 8; y < w - 8; y += std::max(5, w / 55))
    for (int x = 8; x < w - 8; x += std::max(5, w / 55)) {
      Q p(x, y), q, r;
      if (flow(a, b, p, q) && flow(b, a, q, r) && (r - p).norm() < .85)
        matches.push_back({ray(x, y), ray(q.x(), q.y())});
    }
  return matches;
}
// Calibrated endpoint estimator for COLMAP's local-optimization RANSAC.
struct EndpointEstimator {
  using X_t = P;
  using Y_t = P;
  using M_t = M;
  static constexpr int kMinNumSamples = 8;
  void Estimate(const vector<P> &a, const vector<P> &b, vector<M> *models) {
    colmap::EstimateEightPoint(a,b,models);
    for (auto &E : *models) {
      JacobiSVD<M> svd(E, ComputeFullU | ComputeFullV);
      E = svd.matrixU().leftCols<2>() * svd.matrixV().leftCols<2>().transpose();
    }
  }
  void Residuals(const vector<P> &a, const vector<P> &b, const M &E,
                 vector<double> *errors) {
    errors->resize(a.size());
    for (size_t i=0; i<a.size(); ++i)
      (*errors)[i] = colmap::ComputeSquaredSampsonError(a[i],b[i],E)*f*f;
  }
};
static double depth(P a, P b, M R, P t) {
  P u = (R * a).cross(b);
  if (u.norm() < 1.5 / f)
    return 0;
  double z = -u.dot(t.cross(b)) / u.squaredNorm();
  P proj = R * a * z + t;
  if (z <= 0 || proj.z() < .01 || (pixel(proj) - pixel(b)).norm() > 2.4)
    return 0;
  return z;
}
struct Pose {
  M R;
  P t;
};
static bool solvePose(const vector<Pair> &m, Pose &best,
                      vector<double> &depths) {
  tracked = m.size();
  if (tracked < 24)
    return false;
  colmap::RANSACOptions options;
  options.max_error = 1.2;
  options.min_num_trials = 64;
  options.max_num_trials = 700;
  options.random_seed = 778;
  vector<P> a,b;
  for (auto &pair : m) {
    a.push_back(pair.a);
    b.push_back(pair.b);
  }
  colmap::LORANSAC<EndpointEstimator, EndpointEstimator> solver(options);
  auto report = solver.Estimate(a,b);
  if (!report.success || report.support.num_inliers < std::max<size_t>(22,m.size()/3))
    return false;
  vector<int> ids;
  for (size_t i=0; i<m.size(); ++i)
    if (report.inlier_mask[i]) ids.push_back(i);
  const auto &E = report.model;
  M R1, R2;
  P direction;
  colmap::DecomposeEssentialMatrix(E, &R1, &R2, &direction);
  for (int k = 0; k < 4; k++) {
    M R = k & 1 ? R1 : R2;
    P t = direction * (k & 2 ? -1 : 1);
    vector<double> z;
    for (int i : ids) {
      double d = depth(m[i].a, m[i].b, R, t);
      if (d > 0)
        z.push_back(d);
    }
    if (z.size() > depths.size()) {
      depths = z;
      best = {R, t};
    }
  }
  inliers = depths.size();
  if (inliers < 18 || inliers < .55 * ids.size())
    return false;
  std::sort(depths.begin(), depths.end());
  return depths[depths.size() / 2] < f / 2;
}
#include "sparse.hpp"
static void camera(View &v, Pose p) {
  float c = (w - 1) * .5f;
  v.cam = {{vec(p.R.row(0)), vec(p.R.row(1)), vec(p.R.row(2))},
           vec(p.t),
           f,
           c,
           c,
           w};
}
// Sweep inverse depth in the first camera using three-view photometric cost.
static vector<float> gpu, depthMap;
static int activeFace;
static void addSeed(const P &point, int x, int y, int spacing) {
  double z = point.z();
  State s{};
  auto px = views[activeFace].pixels[y * w + x];
  P world=sensorRotation(activeFace).transpose()*point;
  s.p[0]=world.x(); s.p[1]=world.y(); s.p[2]=world.z();
  s.p[3] = s.p[4] = s.p[5] = std::log(.76 * spacing * z / f);
  s.p[6] = 1;
  s.p[10] = .5;
  s.p[11] = (px.r / 255.f - .5f) / .28209479f;
  s.p[12] = (px.g / 255.f - .5f) / .28209479f;
  s.p[13] = (px.b / 255.f - .5f) / .28209479f;
  cloud.push_back(s);
}
static void seed(const vector<Pose> &poses, const vector<Image> &imgs,
                 double nearZ, double farZ, int spacing) {
  // Anchor the dense lattice with one refined landmark per occupied cell.
  vector<bool> occupied(w * w);
  for (const auto &X : sparseSeeds) {
    Q p = pixel(X);
    int x = std::lround(p.x()), y = std::lround(p.y());
    if (x < 0 || y < 0 || x >= w || y >= w)
      continue;
    int cx = 3 + int(std::lround((x - 3.) / spacing)) * spacing;
    int cy = 3 + int(std::lround((y - 3.) / spacing)) * spacing;
    if (cx < 0 || cy < 0 || cx >= w || cy >= w || occupied[cy * w + cx])
      continue;
    occupied[cy * w + cx] = true;
    addSeed(X, x, y, spacing);
  }
  auto &a = imgs[0];
  for (int y = 3; y < w - 3; y += spacing)
    for (int x = 3; x < w - 3; x += spacing) {
      if (occupied[y * w + x])
        continue;
      P d = ray(x, y);
      double best = 1e9, z = 0;
      if (!depthMap.empty()) {
        z = depthMap[y * w + x];
        if (!(z >= nearZ * .999 && z <= farZ * 1.001))
          continue;
        best = 0;
      } else
        for (int k = 0; k < 64; k++) {
          double inv = 1 / farZ + (1 / nearZ - 1 / farZ) * k / 63.;
          double err = 0;
          for (int i : {int(poses.size() / 2), int(poses.size() - 1)}) {
            P h = poses[i].R * d + poses[i].t * inv;
            if (h.z() <= 0 || !a.inside(pixel(h), 3)) {
              err += 5000;
              continue;
            }
            Q q = pixel(h);
            for (int j = -1; j <= 1; j++)
              for (int l = -1; l <= 1; l++)
                err += std::abs(a.a[(y + j) * w + x + l] -
                                imgs[i].at(q.x() + l, q.y() + j));
          }
          if (err < best) {
            best = err;
            z = 1 / inv;
          }
        }
      if (best > 18 * 24)
        continue;
      addSeed(d * z, x, y, spacing);
    }
}
API int countTracks() { return tracked; }
API int countInliers() { return inliers; }
static vector<Pose> path;
static vector<Image> imgs;
static float nearZ, farZ;
static vector<Pose> body;
static M worldR=M::Identity();
static P worldT=P::Zero();
static double worldScale=1;
static Pose previous[2];
static bool linked=false;
static P centerOf(const Pose& p){return -p.R.transpose()*p.t;}
#include "loops.hpp"
API void resetWindow(int faces){
  sensors=faces==6?6:1;
  engine.reset(); views.clear(); cloud.clear(); path.clear(); body.clear();
  depthMap.clear(); imgs.clear(); sparseSeeds.clear();
  for(auto &seeds:faceSeeds)seeds.clear();
  steps=tracked=inliers=registered=numSift=numPoints=0;
  beforeBA=afterBA=0;
}
API int supportedFaces(){
  int n=0;
  for(auto& seeds:faceSeeds)n+=seeds.size()>=4;
  return n;
}
API int prepare() {
  int n=int(views.size())/sensors;
  if(n<3 || views.size()!=size_t(n*sensors))return -1;
  vector<vector<Pair>> matches(sensors);
  vector<vector<Feature>> keys(sensors);
  int anchor=-1,total=0,score=0;
  Pose p;
  vector<double> z;
  for(int face=0;face<sensors;++face){
    auto a=pyramid(views[face]),b=pyramid(views[(n-1)*sensors+face]);
    auto& pairs=matches[face];
    keys[face]=sift(a[0]);
    pairs=match(keys[face],sift(b[0]));
    numSift+=pairs.size();
    auto flow=tracks(a,b);
    pairs.insert(pairs.end(),flow.begin(),flow.end());
    total+=pairs.size();
    Pose trial;
    vector<double> depths;
    if(!solvePose(pairs,trial,depths))continue;
    // Prefer a textured lateral face over a near-stationary forward view.
    if(inliers>score) {
      anchor=face; score=inliers; z=std::move(depths);
      M C=sensorRotation(face);
      p={C.transpose()*trial.R*C,C.transpose()*trial.t};
    }
  }
  tracked=total;inliers=score;
  if(anchor<0)return -2;
  double scale=3/z[z.size()/2];
  p.t*=scale;
  for(int i=0;i<n;++i) {
    double t=double(i)/(n-1);
    body.push_back({Quaterniond::Identity().slerp(t,Quaterniond(p.R)).toRotationMatrix(),p.t*t});
  }
  if(!refine(matches,body,anchor))return -4;
  for(int i=0;i<n;++i)for(int j=0;j<sensors;++j){
    M C=sensorRotation(j);
    camera(views[i*sensors+j],{C*body[i].R,C*body[i].t});
  }
  // Two shared timestamps determine rotation, translation and metric ratio.
  if(linked) {
    P a=centerOf(previous[1])-centerOf(previous[0]);
    P b=centerOf(body[1])-centerOf(body[0]);
    M R=previous[0].R.transpose()*body[0].R;
    if(a.norm()<1e-5 || b.norm()<1e-5 ||
       a.normalized().dot(R*b.normalized())<.7 ||
       (previous[1].R*R-body[1].R).norm()>.25)return -5;
    double ratio=a.norm()/b.norm();
    if(!std::isfinite(ratio)||ratio<.1||ratio>10)return -5;
    worldT+=worldScale*worldR*(centerOf(previous[0])-ratio*R*centerOf(body[0]));
    worldR=(worldR*R).eval();
    worldScale*=ratio;
    if(!worldT.allFinite()||worldScale<1e-8||worldScale>1e8)return -5;
  }
  if(loopEnabled) remember(keys);
  previous[0]=body[n-2]; previous[1]=body[n-1];linked=true;
  nearZ=std::max(.25,z[z.size()/20]*scale*.65);
  farZ=std::min(80.,z[z.size()*19/20]*scale*1.6);
  return 1;
}
API void selectFace(int face){
  activeFace=face;
  path.clear();imgs.clear();depthMap.clear();
  sparseSeeds=faceSeeds[face];
  for(size_t i=0;i<body.size();++i){
    path.push_back(relative(body[i],face));
    imgs.push_back(pyramid(views[i*sensors+face])[0]);
  }
}
// Layout shared with depth.js: camera parameters, two row-major 3x4 transforms,
// three planes.
API float *gpuInput() {
  gpu = {float(w), f, nearZ, farZ};
  for (int i : {int(path.size() / 2), int(path.size() - 1)}) {
    auto &p = path[i];
    for (int j = 0; j < 3; j++)
      gpu.insert(gpu.end(), {float(p.R(j, 0)), float(p.R(j, 1)),
                             float(p.R(j, 2)), float(p.t[j])});
  }
  for (int i : {0, int(path.size() / 2), int(path.size() - 1)})
    gpu.insert(gpu.end(), imgs[i].a.begin(), imgs[i].a.end());
  return gpu.data();
}
API float *gpuOutput() {
  depthMap.resize(w * w);
  return depthMap.data();
}
API void seedFace(int spacing) {
  seed(path,imgs,nearZ,farZ,spacing);
}
API int initialize() {
  if (cloud.size() < 100)
    return -3;
  engine = cpu(views, 1);
  engine->load(cloud);
  params = {int(cloud.size()), 0, 1, .0015f};
  params.enhanced = true;
  return cloud.size();
}
API int train(int n) {
  try {
    for (int k = 0; k < n; k++) {
      params.view = steps % views.size();
      params.step = ++steps;
      engine->draw(params.view, params, nullptr);
    }
    return steps;
  } catch (...) {
    return -1;
  }
}
API Pixel *preview(int idx) {
  vector<V> image;
  engine->draw(idx, params, &image);
  render.resize(w * w);
  auto byte = [](float a) { return uint8_t(limit(a * 255, 0, 255)); };
  for (int i = 0; i < w * w; i++)
    render[i] = {byte(image[i].x), byte(image[i].y), byte(image[i].z), 255};
  return render.data();
}
API float *exportData() {
  engine->save(cloud);
  output.clear();
  for (auto &s : cloud) {
    auto p = s.p;
    P x=worldT+worldScale*worldR*P(p[0],p[1],p[2]);
    Quaterniond q=Quaterniond(worldR)*Quaterniond(p[6],p[7],p[8],p[9]);
    if(!x.allFinite()||!q.coeffs().allFinite()||q.norm()<1e-8)return nullptr;
    q.normalize();
    for(int i=0;i<3;i++){p[i]=x[i];p[i+3]+=std::log(worldScale);}
    p[6]=q.w();p[7]=q.x();p[8]=q.y();p[9]=q.z();
    output.insert(output.end(),
                  {p[0], p[1], p[2], 0, 0, 0, p[11], p[12], p[13], p[10], p[3],
                   p[4], p[5], p[6], p[7], p[8], p[9]});
  }
  return output.data();
}
