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

