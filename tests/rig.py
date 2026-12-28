"""Validate composed poses, calibration, masks, matching and actual multiview tracks."""
import json, sys, sqlite3
from pathlib import Path
from PIL import Image
import numpy as np

root=Path(sys.argv[1])
manifest=json.loads((root/'manifest.json').read_text())
report=json.loads((root/'report.json').read_text())
width=report['preview']['view_width']
f=width/2/np.tan(np.deg2rad(50))
def rows(name):
    with (root/'model'/(name+'.txt')).open() as stream:
        for line in stream:
            if not line.startswith('#'):
                yield line.split()

def rotation(q):
    w,x,y,z=map(float,q)
    v=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+2*(w*v+v@v)

images=iter(rows('images'))
poses={}
for row in images:
    poses[row[9]]=(rotation(row[1:5]),np.array(row[5:8],float))
    next(images)
assert len(poses)==report['sfm']['registered_frames']*6
for cam in rows('cameras'):
    assert cam[1]=='PINHOLE' and list(map(int,cam[2:4]))==[width,width]
    np.testing.assert_allclose(np.array(cam[4:],float),[f,f,width/2,width/2])
axes=np.array([[0,0,1],[1,0,0],[0,0,-1],[-1,0,0],[0,-1,0],[0,1,0]])
for name,(R,t) in poses.items():
    cam,file=name.split('/')
    i=int(cam[3:])
    A,b=poses['cam0/'+file]
    np.testing.assert_allclose(R.T@t,A.T@b,atol=1e-6)
    np.testing.assert_allclose((R@A.T)[2],axes[i],atol=2e-6)
    mask=Image.open(root/'masks'/(name+'.png'))
    assert mask.size==(width,width)
    assert bool(mask.getpixel((width//2,width//2)))==(i in (0,2))
    mask.close()
pairs=(root/'pairs.txt').read_text().splitlines()
assert len(set(pairs))==len(pairs)==manifest['candidate_pairs']
assert len(pairs)<96*len(manifest['frames'])
for line in pairs:
    a,b=line.split()
    assert Path(a).name!=Path(b).name
with sqlite3.connect((root/'database.db').resolve().as_uri()+'?mode=ro',uri=True) as db:
    verified=db.execute("select count(*) from two_view_geometries where rows>=15").fetchone()[0]
    keypoints=db.execute("select sum(rows) from keypoints").fetchone()[0]
    assert verified>0
centers=np.array([x['center'] for x in report['sfm']['trajectory']])
for frame,C in zip(report['sfm']['trajectory'],centers):
    A,b=poses[f"cam0/frame-{frame['pts_us'][0]}.png"]
    np.testing.assert_allclose(C,-A.T@b,atol=1e-6)
stats=dict(report['sfm'])
del stats['trajectory']
stats.update(keypoints=keypoints,verified_pairs_15_inliers=verified,
             input=manifest['source'],width=width,backend=report['preview']['backend'],
             prep_ms=report['preview']['total_ms'],wall_ms=report['timings_ms']['total'])
print(json.dumps(stats,indent=2))
Path('benchmarks',root.name+'-rig.json').write_text(json.dumps(stats,indent=2))