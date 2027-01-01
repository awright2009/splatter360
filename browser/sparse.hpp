/** @file sparse.hpp Short-sequence feature matching and joint fixed-intrinsics
 * refinement. */
#include "colmap/geometry.hpp"
#include "colmap/VLFeat/sift.h"
#include "colmap/matching.hpp"
#include "colmap/epnp.hpp"
#include <array>
struct Feature {
  Q xy;
  std::array<float, 128> desc;
};
// COLMAP's bundled CPU SIFT implementation, RootSIFT normalization.
static vector<Feature> sift(const Image &im) {
  std::unique_ptr<VlSiftFilt, decltype(&vl_sift_delete)> filter(
      vl_sift_new(w, w, -1, 3, -1), vl_sift_delete);
  auto *h = filter.get();
  vl_sift_set_peak_thresh(h, 2.0);
  vector<Feature> keys;
  for (int err = vl_sift_process_first_octave(h, im.a.data()); !err;
       err = vl_sift_process_next_octave(h)) {
    vl_sift_detect(h);
    const auto *k = vl_sift_get_keypoints(h);
    int n = vl_sift_get_nkeypoints(h);
    // Bound descriptor matching time while retaining points from each octave.
    for (int i = 0; i < n && keys.size() < 900;
         i += std::max(1, (n + 449) / 450)) {
      double angles[4];
      if (!vl_sift_calc_keypoint_orientations(h, angles, k + i))
        continue;
      Feature key{{k[i].x, k[i].y}, {}};
      vl_sift_calc_keypoint_descriptor(h, key.desc.data(), k + i, angles[0]);
      double sum = 0;
      for (auto v : key.desc)
        sum += v;
      if (sum <= 0)
        continue;
      for (auto &v : key.desc)
        v = std::min(255., std::round(512.f * std::sqrt(v / sum)));
      keys.push_back(key);
    }
  }
  return keys;
}
static vector<Pair> match(const vector<Feature> &a, const vector<Feature> &b) {
  // VLFeat applies the same bin permutation to both descriptor sets.
  // The 900-keypoint cap bounds the matrix to 3.24 MB per direction.
  colmap::DotMatrix dots(a.size(), b.size());
  using D128 = Eigen::Matrix<float, 128, 1>;
  for (size_t i = 0; i < a.size(); ++i)
    for (size_t j = 0; j < b.size(); ++j)
      dots(i,j) = Map<const D128>(a[i].desc.data()).dot(
          Map<const D128>(b[j].desc.data()));
  colmap::FeatureMatches pairs;
  colmap::FindBestMatchesBruteForce(dots, .8f, .7f, true, &pairs);
  vector<Pair> result;
  for (auto [i,j] : pairs)
    result.push_back({ray(a[i].xy.x(), a[i].xy.y()),
                      ray(b[j].xy.x(), b[j].xy.y())});
  return result;
}
struct Observation {
  int view;
  Q xy;
};
struct Landmark {
  P point;
  vector<Observation> obs;
  int face=0;
};
static Matrix3x4d transform(const Pose &pose) {
  Matrix3x4d T;
  T.leftCols<3>() = pose.R;
  T.col(3) = pose.t;
  return T;
}
static int sensors=1;
static M sensorRotation(int face) {
  auto r=s360::rig(face,6,w);
  M R;
  R << r.cy,0,-r.sy, r.sp*r.sy,r.cp,r.sp*r.cy, r.cp*r.sy,-r.sp,r.cp*r.cy;
  return R;
}
static Pose relative(const Pose& p, int face) {
  M R=sensorRotation(face);
  return {R*p.R*R.transpose(),R*p.t};
}
static double beforeBA, afterBA;
static int numSift, numPoints;
static vector<P> sparseSeeds;
API double initialError() { return beforeBA; }
API double finalError() { return afterBA; }
API int siftMatches() { return numSift; }
API int landmarks() { return numPoints; }
#include "bundle.hpp"
static int registered;
API int registeredPoses() { return registered; }

// Estimate a pose from endpoint landmarks independently of the interpolated
// path. Require consensus and a lower truncated cost than the motion prior.
static bool registerView(int view, const vector<Landmark> &tracks, Pose &prior) {
  vector<colmap::Point2DWithRay> xy;
  vector<P> xyz;
  for (const auto &l : tracks)
    for (const auto &o : l.obs)
      if (o.view == view) {
        xy.push_back({o.xy, ray(o.xy.x(),o.xy.y()).normalized()});
        xyz.push_back(l.point);
      }
  if (xy.size() < 12) return false;
  colmap::EPNPEstimator solver([](const P &p) -> std::optional<Q> {
    if (!p.allFinite() || p.z() <= .05) return std::nullopt;
    return pixel(p);
  });
  colmap::RANSACOptions options;
  options.min_num_trials = 16;
  options.max_num_trials = 64;
  options.max_error = 2.;
  options.random_seed = 742 + view;
  colmap::LORANSAC<colmap::EPNPEstimator,colmap::EPNPEstimator> robust(
      options, solver, solver);
  const auto report = robust.Estimate(xy, xyz);
  if (!report.success || report.support.num_inliers < 12 ||
      report.support.num_inliers*2 < xy.size()) return false;
  const auto &T = report.model;
  if (!T.allFinite() || std::abs(T.leftCols<3>().determinant()-1) > 1e-5)
    return false;
  auto score = [&](const Matrix3x4d &candidate) {
    vector<double> errors;
    solver.Residuals(xy,xyz,candidate,&errors);
    double cost = 0;
    for (double e : errors) cost += std::min(e,4.);
    return cost;
  };
  if (!(score(T) < score(transform(prior)))) return false;
  prior = {T.leftCols<3>(), T.col(3)};
  return true;
}

// Build observations for every intermediate view, triangulate using COLMAP
// and reject reconstructions with too few supporting tracks in any camera.
static void collect(const vector<Pair> &matches, const vector<Pose>& body,
                    int face, bool bootstrap, vector<Landmark>& all,
                    vector<Pose>& output) {
  vector<Pyramid> pyramids;
  vector<Pose> poses;
  for(size_t i=0;i<body.size();i++) {
    pyramids.push_back(pyramid(views[i*sensors+face]));
    poses.push_back(relative(body[i],face));
  }
  int last = int(poses.size()) - 1;
  vector<Landmark> points;

  int stride = std::max(1, int(matches.size() / 650));
  for (int i = 0; i < int(matches.size()); i += stride) {
    auto &m = matches[i];
    P X;
    if (!colmap::TriangulatePoint(transform(poses[0]), transform(poses.back()),
                                  m.a.head<2>(), m.b.head<2>(), &X))
      continue;
    P h = poses.back().R * X + poses.back().t;
    if (X.z() < .1 || X.z() > 70 || h.z() < .1 ||
        (pixel(h) - pixel(m.b)).norm() > 1.8 ||
        (pixel(X) - pixel(m.a)).norm() > 1.8)
      continue;
    Q p = pixel(m.a);
    Landmark l{X, {{0, p}, {last, pixel(m.b)}}};
    for (int j = 1; j < last; j++) {
      Q q, r;
      if (flow(pyramids.front(), pyramids[j], p, q) &&
          flow(pyramids[j], pyramids.front(), q, r) && (p - r).norm() < .9 &&
          (pixel(poses[j].R * X + poses[j].t) - q).norm() <
              std::max(8., w * .045))
        l.obs.push_back({j, q});
    }
    if (l.obs.size() < 3)
      continue;
    points.push_back(std::move(l));
  }
  if (bootstrap) {
    M C = sensorRotation(face);
    for (int j=1; j<last; ++j) {
      registered += registerView(j, points, poses[j]);
      output[j] = {C.transpose()*poses[j].R*C,C.transpose()*poses[j].t};
    }
  }
  auto candidates = std::move(points);
  points.clear();
  for (auto &l : candidates) {
    vector<Matrix3x4d> cams;
    vector<Q> xy;
    for (auto &o : l.obs) {
      cams.push_back(transform(poses[o.view]));
      xy.push_back(ray(o.xy.x(), o.xy.y()).head<2>());
    }
    if (!colmap::TriangulateMultiViewPoint(cams, xy, &l.point) ||
        !l.point.allFinite())
      continue;
    bool valid = true;
    for (auto &o : l.obs)
      if ((poses[o.view].R * l.point + poses[o.view].t).z() < .05)
        valid = false;
    if (!valid)
      continue;
    l.point = sensorRotation(face).transpose()*l.point;
    l.face=face;
    all.push_back(std::move(l));
  }
}
static vector<P> faceSeeds[6];
static bool refine(const vector<vector<Pair>>& matches,vector<Pose>& poses,int anchor) {
  vector<Landmark> points;
  vector<int> support(poses.size());
  registered=0;
  collect(matches[anchor],poses,anchor,true,points,poses);
  for(int face=0;face<sensors;++face)
    if(face!=anchor)collect(matches[face],poses,face,false,points,poses);
  for(auto &l:points)for(auto &o:l.obs)++support[o.view];
  numPoints = points.size();
  if (numPoints < 16 || *std::min_element(support.begin(), support.end()) < 12)
    return false;
  if (!adjust(points, poses))
    return false;
  // Only well-supported, finite landmarks seed the trainer.
  for (const auto &l : points) {
    M C=sensorRotation(l.face);
    P local=C*l.point;
    if (!local.allFinite() || local.z() < .1 || local.z() > 70)
      continue;
    bool valid = true;
    for (const auto &o : l.obs) {
      P q = C*(poses[o.view].R * l.point + poses[o.view].t);
      if (q.z() <= .05 || (pixel(q) - o.xy).norm() > 2)
        valid = false;
    }
    if (valid)
      faceSeeds[l.face].push_back(local);
  }
  size_t total=0;
  for(auto &seeds:faceSeeds) total+=seeds.size();
  return total>=12;
}
