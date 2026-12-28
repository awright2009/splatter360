"""Compare a real CPU panorama against independently exported Spirula views."""
from pathlib import Path
import json, subprocess, sys
import cv2
import numpy as np

clip, dataset = map(Path, sys.argv[1:3])
root = Path('out/reference') / clip.stem
subprocess.run(['build/windows-cpu/Release/splatter360.exe','-i',clip,'--device','cpu',
    '--preview-dir',root,'--overwrite','--view-size','1920'],check=True,timeout=45,stdout=subprocess.PIPE)
pan = cv2.imread(str(root/'frame-0-pano.ppm'))
manifest = (dataset/'.spirula_manifest.yaml').read_text()
members = manifest.split('  - prefix: cam')[1:]
assert len(members)==10 and 'focal: 1088' in manifest
n=512
y,x=np.mgrid[:n,:n].astype('f')
rays=np.stack(((x+.5)*2/n-1,(y+.5)*2/n-1,np.ones_like(x)),axis=-1)
results=[]
for i,m in enumerate(members):
    q=np.array([float(line.split('- ',1)[1]) for line in m.split('rotation:')[1].splitlines()[1:5]])
    w,a,b,c=q
    v=np.array([[0,-c,b],[c,0,-a],[-b,a,0]])
    R=np.eye(3)+2*(w*v+v@v)
    path=dataset/'images'/clip.stem/f'cam{i}'/'00000.jpg'
    if not path.exists():path=dataset/'images'/f'cam{i}'/'00000.jpg'
    ref=cv2.imread(str(path))
    h,width=ref.shape[:2]
    rays[:,:,0]=((x+.5)/n-.5)*width/1088
    rays[:,:,1]=((y+.5)/n-.5)*h/1088
    X,Y,Z=np.moveaxis((rays@R).astype('f'),-1,0)
    u=(np.arctan2(X,Z)/(2*np.pi)+.5)*pan.shape[1]-.5
    t=(np.arctan2(Y,np.hypot(X,Z))/np.pi+.5)*pan.shape[0]-.5
    test=cv2.remap(pan,u,t,cv2.INTER_LINEAR,borderMode=cv2.BORDER_WRAP)
    ref=cv2.resize(ref,(n,n),interpolation=cv2.INTER_AREA)
    cv2.imwrite(str(root/f'cam{i}.jpg'),np.hstack((ref,test)))
    corr=np.corrcoef(ref.flatten(),test.flatten())[0,1]
    delta=test.astype(float)-ref
    results.append(dict(view=i,correlation=corr,mae=np.abs(delta).mean(),bias_bgr=delta.mean((0,1)).tolist()))
    print(i,round(corr,3),round(results[-1]['mae'],2))
Path('benchmarks',clip.stem+'-reference.json').write_text(json.dumps(results,indent=2))
assert min(t['correlation'] for t in results)>.85