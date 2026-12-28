"""Optional integration test. Only the test harness uses Python."""
import json,sys,subprocess,hashlib,tempfile,shutil
from pathlib import Path
exe,probe,sample=map(Path,sys.argv[1:4])
device=sys.argv[4]
def run(*args,code=0):
 r=subprocess.run([exe,*args],capture_output=True,timeout=120)
 assert r.returncode==code,(r.returncode,r.stderr)
 if code==0:return json.loads(r.stdout)
run('--device','bad','-i',sample,'--inspect',code=2)
run('-i',sample,'-o','no-scene.ply',code=5)
run('-i',sample,'--inspect','--gpu','255','--device','cuda',code=7)
with tempfile.TemporaryDirectory() as tmp:
 root=Path(tmp)
 corrupt=root/'bad.360'
 corrupt.write_bytes(b'not a video')
 run('-i',corrupt,'--inspect',code=3)
 path=root/'test clip ア.dat'
 shutil.copyfile(sample,path)
 for src in [path,*sorted(sample.parent.glob('*.360'),key=lambda f:f.stat().st_size)]:
  small=src.stat().st_size==sample.stat().st_size
  j=run('-i',src,'--inspect','--device',device,*(['--profile'] if small else []))
  assert j['event']=='complete' and j['hardware']['device']==device
  if small:assert j['sha256']==hashlib.sha256(src.read_bytes()).hexdigest()
  expected=json.loads(subprocess.check_output([probe,'-v','error','-show_streams','-show_format','-of','json',src],timeout=60))
  assert j['input']['video_indices']==[0,4]
  for a,b in zip(j['input']['streams'],expected['streams'],strict=True):
   assert a['id']==int(b['id'],16)
   for x,y in dict(index='index',type='codec_type',fourcc='codec_tag_string',width='width',height='height',avg_frame_rate='avg_frame_rate',time_base='time_base',start_pts='start_pts',duration_ts='duration_ts',frames='nb_frames',pixel_format='pix_fmt',matrix='color_space',transfer='color_transfer',primaries='color_primaries',color_range='color_range',chroma='chroma_location').items():
    if y in b:assert str(a[x])==str(b[y]),(x,a[x],b[y])
  if src!=path:Path('benchmarks',device+'-'+src.stem+'.json').write_text(json.dumps(j,indent=2))
  print(device,ascii(src.name),j['timings_ms'])


 dest=root/'sample'
 args=['-i',path,'--device',device,'--preview-dir',dest,'--start','0.5','--views','12','--view-size','64']
 j=run(*args)['preview']
 assert j['timestamps'][0]['pts_us']==[500500,500500] and j['perspective_views']==12
 assert len(list(dest.glob('*.ppm')))==13
 run(*args,code=2)
 run('-i',path,'--preview-dir',dest,'--start','5',code=4)
 print(device,'partial, 12-view, overwrite and interval tests passed')
