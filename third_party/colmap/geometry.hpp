#pragma once
#include <Eigen/Core>
#include <span>
#include <vector>
namespace Eigen {
using Matrix3x4d = Matrix<double, 3, 4>;
}
namespace colmap {
using M = Eigen::Matrix3d;
using P = Eigen::Vector3d;
using Q = Eigen::Vector2d;
void EstimateEightPoint(const std::vector<P> &, const std::vector<P> &,
                        std::vector<M> *);
void DecomposeEssentialMatrix(const M &, M *, M *, P *);
double ComputeSquaredSampsonError(const P &, const P &, const M &);
bool TriangulatePoint(const Eigen::Matrix3x4d &, const Eigen::Matrix3x4d &,
                      const Q &, const Q &, P *);
bool TriangulateMultiViewPoint(const std::span<const Eigen::Matrix3x4d> &,
                               const std::span<const Q> &, P *);
} // namespace colmap
