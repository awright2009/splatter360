/** Joint calibrated rig adjustment. Pose maps world to the common rig.
 * Each observation has a fixed rotation from the rig into its sensor. */
#include <ceres/ceres.h>
#include <ceres/rotation.h>

struct RigError {
  M sensor;
  Q observed;
  double focal, center;
  template<class T>
  bool operator()(const T *rotation, const T *translation, const T *point,
                  T *error) const {
    T r[3];
    ceres::QuaternionRotatePoint(rotation, point, r);
    Eigen::Matrix<T,3,1> p = sensor.cast<T>() *
        (Map<const Eigen::Matrix<T,3,1>>(r) +
         Map<const Eigen::Matrix<T,3,1>>(translation));
    if (p.z() <= T(.001)) return false;
    for(int i=0;i<2;++i)
      error[i] = T(focal)*p[i]/p.z()+T(center-observed[i]);
    return true;
  }
};

static bool adjust(vector<Landmark>& points, vector<Pose>& poses) {
  vector<std::array<double,4>> rotations;
  for (auto& p:poses) {
    Quaterniond q(p.R);
    rotations.push_back({q.w(),q.x(),q.y(),q.z()});
  }
  ceres::Problem problem;
  auto order = std::make_shared<ceres::ParameterBlockOrdering>();
  for (size_t i=0;i<poses.size();++i) {
    double *q=rotations[i].data(), *t=poses[i].t.data();
    problem.AddParameterBlock(q,4,new ceres::QuaternionManifold);
    problem.AddParameterBlock(t,3);
    order->AddElementToGroup(q,1);
    order->AddElementToGroup(t,1);
  }
  // Fix the seven similarity gauge freedoms without freezing motion direction.
  problem.SetParameterBlockConstant(rotations.front().data());
  problem.SetParameterBlockConstant(poses.front().t.data());
  problem.SetManifold(poses.back().t.data(),new ceres::SphereManifold<3>);
  auto loss=new ceres::HuberLoss(1.);
  size_t count=0;
  for (auto &l:points) {
    order->AddElementToGroup(l.point.data(),0);
    for (auto &o:l.obs) {
      auto fun=new RigError{sensorRotation(l.face),o.xy,f,(w-1)*.5};
      problem.AddResidualBlock(new ceres::AutoDiffCostFunction<RigError,2,4,3,3>(fun),
          loss,rotations[o.view].data(),poses[o.view].t.data(),l.point.data());
      ++count;
    }
  }
  ceres::Solver::Options options;
  options.num_threads=1;
  options.max_num_iterations=18;
  options.linear_solver_type=ceres::DENSE_SCHUR;
  options.linear_solver_ordering=order;
  options.logging_type=ceres::SILENT;
  ceres::Solver::Summary result;
  ceres::Solve(options,&problem,&result);
  if(!result.IsSolutionUsable() || !count) return false;
  beforeBA=std::sqrt(2*result.initial_cost/count);
  afterBA=std::sqrt(2*result.final_cost/count);
  for(size_t i=0;i<poses.size();++i) {
    auto &q=rotations[i];
    poses[i].R=Quaterniond(q[0],q[1],q[2],q[3]).normalized().toRotationMatrix();
    if(!poses[i].R.allFinite() || !poses[i].t.allFinite()) return false;
  }
  return std::isfinite(afterBA) && afterBA<=beforeBA+1e-8 && afterBA<1.8;
}
