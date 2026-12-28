"""Local parity run. Requires numpy for image differences, never needed by the application."""
from pathlib import Path
import json,subprocess,sys,statistics
import numpy as np
root=Path('out/compare')
results={}
for k in ['cuda','cpu']:
 path=root/k
 results[k]=[]
 for i in range(3):
  args=[f'build/windows-{k}/Release/splatter360.exe','--device',k,'-i',sys.argv[1],'--duration','4','--view-size','512','--fps','2','--preview-dir',path,'--profile','--overwrite']
  r=subprocess.run(args,stdout=subprocess.PIPE,timeout=150)
  r.check_returncode()
  j=json.loads(r.stdout)
  p=j['preview']
  assert p['decoded']==[100,100] and p['pairs']==100 and p['max_skew_us']==0 and len(p['timestamps'])==7
  results[k].append(j)
  print(k,p['total_ms'],p['kernel_ms'],p['projection_including_transfer_ms'],p['write_ms'],flush=True)
files=sorted((root/'cpu').glob('*.ppm'))
assert len(files)==49
count=bad=0
worst=0
for f in files:
 def image(path):return np.frombuffer(path.read_bytes().split(b'\n',3)[3],np.uint8).astype(np.int16).reshape(-1,3)
 diff=np.abs(image(f)-image(root/'cuda'/f.name)).max(axis=1)
 count+=len(diff);bad+=int((diff>2).sum());worst=max(worst,int(diff.max()))
print('pixels',count,'outside tolerance',bad,'max',worst)
results['comparison']=dict(pixels=count,outside=bad,worst=worst)
Path('benchmarks/parity.json').write_text(json.dumps(results,indent=2))
assert worst<=2