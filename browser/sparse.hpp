/** @file sparse.hpp Short-sequence feature matching and joint fixed-intrinsics
 * refinement. */
#include "colmap/geometry.hpp"
#include "colmap/VLFeat/sift.h"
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
        v = std::sqrt(v / sum);
      keys.push_back(key);
    }
  }
  return keys;
}
static vector<Pair> match(const vector<Feature> &a, const vector<Feature> &b) {
  vector<int> reverse(b.size(), -1), forward(a.size(), -1);
  vector<float> best(b.size(), 2);
  for (int i = 0; i < int(a.size()); i++) {
    float first = 2, second = 2;
    for (int j = 0; j < int(b.size()); j++) {
      using D128 = Eigen::Matrix<float, 128, 1>;
      float dist = (Map<const D128>(a[i].desc.data()) -
                    Map<const D128>(b[j].desc.data()))
                       .squaredNorm();
      if (dist < best[j]) {
        best[j] = dist;
        reverse[j] = i;
      }
      if (dist < first) {
        second = first;
        first = dist;
        forward[i] = j;
      } else
        second = std::min(second, dist);
    }
    if (first >= second * .64f || first > .55f)
      forward[i] = -1;
  }
  vector<Pair> result;
  for (int i = 0; i < int(a.size()); i++) {
    int j = forward[i];
    if (j >= 0 && reverse[j] == i)
      result.push_back(
          {ray(a[i].xy.x(), a[i].xy.y()), ray(b[j].xy.x(), b[j].xy.y())});
  }
  return result;
}
struct Observation {
  int view;
  Q xy;
};
struct Landmark {
  P point;
  vector<Observation> obs;
};
static Matrix3x4d transform(const Pose &pose) {
  Matrix3x4d T;
  T.leftCols<3>() = pose.R;
  T.col(3) = pose.t;
  return T;
}
static double cost(const vector<Landmark> &points, const vector<Pose> &path) {
  double err = 0;
  for (const auto &l : points)
    for (const auto &o : l.obs) {
      auto &pose = path[o.view];
      P q = pose.R * l.point + pose.t;
      if (q.z() <= .005)
        return 1e30;
      double r = (pixel(q) - o.xy).norm();
      err += r < 1 ? r * r : 2 * r - 1;
    }
  return err;
}
static double beforeBA, afterBA;
static int numSift, numPoints;
static vector<P> sparseSeeds;
API double initialError() { return beforeBA; }
API double finalError() { return afterBA; }
API int siftMatches() { return numSift; }
API int landmarks() { return numPoints; }
// Schur complement of the 3D point blocks. The first pose is fixed and
// scale is anchored to the length of the endpoint baseline.
static bool adjust(vector<Landmark> &points, vector<Pose> &poses) {
  using J = Matrix<double, 2, 3>;
  using B = Matrix<double, 2, 6>;
  int dim = 6 * (int(poses.size()) - 1);
  double lambda = .001, baseline = poses.back().t.norm();
  double err = cost(points, poses);
  int n = 0;
  for (auto &l : points)
    n += l.obs.size();
  beforeBA = std::sqrt(err / n);
  struct Block {
    M inv;
    P grad;
    MatrixXd cross;
  };
  for (int it = 0; it < 10; ++it) {
    MatrixXd S = MatrixXd::Zero(dim, dim);
    VectorXd b = VectorXd::Zero(dim);
    vector<Block> blocks;
    for (auto &l : points) {
      M H = M::Identity() * lambda;
      Block block{M::Zero(), P::Zero(), MatrixXd::Zero(3, dim)};
      for (auto &o : l.obs) {
        auto &pose = poses[o.view];
        P q = pose.R * l.point + pose.t;
        Q residual = pixel(q) - o.xy;
        double wt = 1 / std::max(1., residual.norm());
        J A;
        A << 1, 0, -q.x() / q.z(), 0, 1, -q.y() / q.z();
        A *= f / q.z();
        J D = A * pose.R;
        H.noalias() += wt * D.transpose() * D;
        block.grad.noalias() += wt * D.transpose() * residual;
        if (!o.view)
          continue;
        M T;
        T << 0, q.z(), -q.y(), -q.z(), 0, q.x(), q.y(), -q.x(), 0;
        B C;
        C.leftCols<3>() = A * T;
        C.rightCols<3>() = A;
        int j = (o.view - 1) * 6;
        S.block<6, 6>(j, j).noalias() += wt * C.transpose() * C;
        b.segment<6>(j).noalias() += wt * C.transpose() * residual;
        block.cross.middleCols<6>(j).noalias() += wt * D.transpose() * C;
      }
      block.inv = H.inverse();
      MatrixXd U = block.cross.transpose() * block.inv;
      S.noalias() -= U * block.cross;
      b.noalias() -= U * block.grad;
      blocks.push_back(std::move(block));
    }
    S.diagonal().array() += lambda;
    VectorXd dx = S.ldlt().solve(-b);
    if (!dx.allFinite())
      return false;
    auto candidate = poses;
    for (int i = 1; i < int(poses.size()); i++) {
      auto &p = candidate[i];
      P v = dx.segment<3>(6 * (i - 1));
      M R = M::Identity();
      if (v.norm() > 1e-12)
        R = AngleAxisd(v.norm(), v.normalized()).toRotationMatrix();
      p.R = R * p.R;
      p.t = R * p.t + dx.segment<3>(6 * i - 3);
    }
    double scale = baseline / candidate.back().t.norm();
    for (auto &p : candidate)
      p.t *= scale;
    auto proposed = points;
    for (int i = 0; i < int(points.size()); i++) {
      auto &k = blocks[i];
      proposed[i].point =
          (points[i].point - k.inv * (k.grad + k.cross * dx)) * scale;
    }
    double next = cost(proposed, candidate);
    if (std::isfinite(next) && next < err) {
      points.swap(proposed);
      poses.swap(candidate);
      lambda *= .4;
      double drop = err - next;
      err = next;
      if (drop < 1e-5 * err)
        break;
    } else
      lambda *= 10;
  }
  afterBA = std::sqrt(err / n);
  return std::isfinite(afterBA) && afterBA < 1.8;
}
// Build observations for every intermediate view, triangulate using COLMAP
// and reject reconstructions with too few supporting tracks in any camera.
static bool refine(const vector<Pair> &matches, vector<Pose> &poses) {
  vector<Pyramid> pyramids;
  for (auto &v : views)
    pyramids.push_back(pyramid(v));
  int last = int(poses.size()) - 1;
  vector<Landmark> points;
  vector<int> support(poses.size());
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
    for (auto &o : l.obs)
      support[o.view]++;
    points.push_back(std::move(l));
  }
  numPoints = points.size();
  if (numPoints < 16 || *std::min_element(support.begin(), support.end()) < 12)
    return false;
  if (!adjust(points, poses))
    return false;
  // Only well-supported, finite landmarks seed the trainer.
  for (const auto &l : points) {
    if (!l.point.allFinite() || l.point.z() < .1 || l.point.z() > 70)
      continue;
    bool valid = true;
    for (const auto &o : l.obs) {
      P q = poses[o.view].R * l.point + poses[o.view].t;
      if (q.z() <= .05 || (pixel(q) - o.xy).norm() > 2)
        valid = false;
    }
    if (valid)
      sparseSeeds.push_back(l.point);
  }
  return sparseSeeds.size() >= 12;
}
