"""Refresh the small, pinned BSD source subset used by the WASM build."""
from pathlib import Path
import subprocess, sys, shutil
rev = "bd1fcf654d2dd8fefa1466999c190a246f83f4b9"
root = Path(sys.argv[1]).resolve()
if subprocess.check_output(["git","-C",str(root),"rev-parse","HEAD"], text=True).strip()!=rev:
    raise SystemExit("Use a clean colmap/colmap checkout at "+rev)
out = Path(__file__).resolve().parent
lib = out.parent/"third_party"/"colmap"
vl = lib/"VLFeat"
vl.mkdir(exist_ok=True,parents=True)
src = root/"src"/"thirdparty"/"VLFeat"
for file in ("sift.c sift.h generic.c generic.h host.c host.h imopv.c imopv.h "
             "mathop.c mathop.h random.c random.h float.h mathop_avx.h mathop_sse2.h imopv_sse2.h LICENSE").split():
    shutil.copyfile(src/file,vl/file)
shutil.copyfile(root/"COPYING.txt",lib/"COPYING.txt")
for file,name in [(lib/"COPYING.txt","COLMAP"),(vl/"LICENSE","VLFeat")]:
    shutil.copyfile(file,out/"site"/(name+".txt"))
def source(name):
    return (root/"src"/"colmap"/name).read_text(encoding="utf-8")
def fn(text,signature):
    i=text.index(signature)
    return text[i:text.index("\n}",i)+2]+"\n"
def part(name,body):
    original=source(name)
    return original[:original.index("#include")]+f"// Adapted from src/colmap/{name} at {rev}\n"+body+"\n"
a="geometry/essential_matrix.cc"
b="geometry/triangulation.cc"
c="estimators/solvers/essential_matrix.cc"
t=source(b)
s=fn(source(c),"void EssentialMatrixEightPointEstimator::Estimate(")
s=s.replace("EssentialMatrixEightPointEstimator::Estimate","EstimateEightPoint").replace("X_t","Eigen::Vector3d").replace("Y_t","Eigen::Vector3d").replace("M_t","Eigen::Matrix3d")
body=part(a,fn(source(a),"void DecomposeEssentialMatrix(")+fn(source(a),"double ComputeSquaredSampsonError("))
body+=part(b,fn(t,"bool TriangulatePoint(")+fn(t,"inline Eigen::Matrix4d TriangulationDltTerm(")+fn(t,"inline bool SolveTriangulationDlt(")+fn(t,"bool TriangulateMultiViewPoint("))
body+=part(c,s)
body=body.replace("THROW_CHECK_NOTNULL(models)->clear();","models->clear();").replace("  THROW_CHECK_NOTNULL(xyz);\n","").replace("THROW_CHECK_EQ(cams_from_world.size(), cam_points.size());","if (cams_from_world.size() != cam_points.size()) return false;").replace("THROW_CHECK_EQ(cam_rays1.size(), cam_rays2.size());","if (cam_rays1.size() != cam_rays2.size()) return;").replace("THROW_CHECK_GE(cam_rays1.size(), 8);","if (cam_rays1.size() < 8) return;")
(lib/"geometry.cpp").write_text('#include "geometry.hpp"\n#include <Eigen/Dense>\nnamespace colmap {\nusing std::span;\n'+body+'\n} // namespace colmap\n',encoding="utf-8")


# Keep the EPnP equations, reprojection residuals and SIFT decision rules
# unchanged. Strip unrelated PoseLib solvers and replace glog preconditions.
h="estimators/solvers/absolute_pose.h"
cc="estimators/solvers/absolute_pose.cc"
hdr=source(h)
start=hdr.index("// Function mapping")
decl=hdr[start:hdr.index("class P3PEstimator")]+hdr[hdr.index("// EPNP solver"):]
(lib/"epnp.hpp").write_text(part(h,'''#pragma once
#include "geometry.hpp"
#include <array>
#include <functional>
#include <optional>
namespace colmap {
'''+decl),encoding="utf-8")
impl=source(cc)
impl=impl[impl.index("EPNPEstimator::EPNPEstimator"):]
impl=impl.replace("THROW_CHECK_GE(points2D.size(), 4);","if (points2D.size() < 4) return;").replace("THROW_CHECK_EQ(points2D.size(), points3D.size());","if (points2D.size() != points3D.size()) return;").replace("THROW_CHECK_NOTNULL(cams_from_world);","if (!cams_from_world) return;").replace("THROW_CHECK_EQ(num_points, points3D.size());","if (num_points != points3D.size()) return;")
(lib/"epnp.cpp").write_text(part(cc,'''#include "epnp.hpp"
#include <Eigen/Dense>
namespace colmap {
'''+impl),encoding="utf-8")
sift="feature/sift.cc"
src=source(sift)
rules=fn(src,"size_t FindBestMatchesOneWayBruteForce(")+fn(src,"void FindBestMatchesBruteForce(")
(lib/"matching.hpp").write_text(part(sift,'''#pragma once
#include <Eigen/Core>
#include <vector>
namespace colmap {
using DotMatrix = Eigen::Matrix<float,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
struct FeatureMatch { size_t point2D_idx1, point2D_idx2; };
using FeatureMatches = std::vector<FeatureMatch>;
constexpr int kSqSiftDescriptorNorm = 512 * 512;
'''+rules.replace("Eigen::RowMajorMatrixXf","DotMatrix").replace("\nvoid FindBest","\ninline void FindBest").replace("size_t FindBest","inline size_t FindBest")+"\n} // namespace colmap\n"),encoding="utf-8")

# Compile upstream single-thread LO-RANSAC in one browser translation unit.
# Substitute the desktop logging, threading and hash container dependencies.
import re
modules = ["math/random.h", "math/random.cc", "optim/sampler.h",
           "optim/random_sampler.h", "optim/random_sampler.cc",
           "optim/support_measurement.h", "optim/support_measurement.cc",
           "optim/ransac.h", "optim/loransac.h"]
bundle = '''#pragma once
#include <mutex>
#include <numeric>
#include <stdexcept>
#include <unordered_set>
namespace colmap {
template<class T> using FlatHashSet = std::unordered_set<T>;
inline int GetEffectiveNumThreads(int) { return 1; }
}
'''
for path in modules:
    code=source(path)
    code=re.sub(r'^#include "colmap/.*?"\n|^#pragma once\n','',code,flags=re.M)
    code=code.replace("COLMAP_PREDICT_FALSE(PRNG == nullptr)", "PRNG == nullptr")
    for op,sign in dict(EQ="==",LE="<=",GE=">=",GT=">",NE="!=").items():
        code=re.sub(r'THROW_CHECK_'+op+r'\(([^,]+), ([^\n]+)\)(?:\s+<< "[^"]*")?;',
                    r'if (!(\1 '+sign+r' \2)) throw std::logic_error("COLMAP precondition failed");',code)
    assert 'THROW_CHECK' not in code
    bundle+="\n// Adapted from "+path+" at "+rev+"\n"+code+"\n"
(lib/"robust.hpp").write_text(bundle,encoding="utf-8")
