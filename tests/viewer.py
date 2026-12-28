"""Create a private, offline inspection page from the actual sparse model."""
import json,sys
from pathlib import Path
root=Path(sys.argv[1])
stats=json.loads((root/'report.json').read_text())['sfm']
path=[f['center'] for f in stats['trajectory']]
points=[]
for row in (root/'model/points3D.txt').read_text().splitlines():
    if not row or row.startswith('#'): continue
    s=row.split()
    points.append([round(float(x),5) for x in s[1:4]]+list(map(int,s[4:7])))
html="""<!doctype html><html lang="en"><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Splatter360 • Sparse model</title>
<style>
body{margin:0;background:#091019;color:#dce7ef;font:15px system-ui}
canvas{width:100vw;height:100vh;display:block;touch-action:none;cursor:grab}
header,footer{position:absolute;left:4vw;padding:16px;background:#091019d9;border-radius:8px}
header{top:4vh}footer{bottom:4vh}b{color:#69f8c2}h1{font-size:21px;margin:0 0 5px}button{background:#213245;border:0;border-radius:5px;color:white;padding:9px;margin-right:7px;cursor:pointer}
</style><canvas aria-label="Sparse model and camera trajectory"></canvas>
<header><h1>Splatter360 / Sparse reconstruction</h1><span id=summary></span><br><b>Camera path</b> · Arbitrary scale</header>
<footer><button id=home>Reset</button><button id=topview>Overhead</button><button id=toggle>Toggle path</button>Drag to orbit · Scroll to zoom</footer>
<script>
const pts=POINTDATA,track=TRACKDATA,c=document.querySelector('canvas'),g=c.getContext('2d');
document.getElementById('summary').textContent=pts.length.toLocaleString()+' points · '+track.length+' rig poses · ERRORVAL px mean error';
let a=.67,b=.35,zoom=1,show=true;
const origin=[0,1,2].map(k=>track.reduce((s,p)=>s+p[k],0)/track.length);
const span=2*Math.max(...track.map(p=>Math.hypot(...p.map((x,i)=>x-origin[i]))));
function draw(){
 const w=c.width=innerWidth*devicePixelRatio,h=c.height=innerHeight*devicePixelRatio;
 const ca=Math.cos(a),sa=Math.sin(a),cb=Math.cos(b),sb=Math.sin(b),s=Math.min(w,h)*zoom/span*.78;
 function project(p){
 let x=p[0]-origin[0],y=p[1]-origin[1],z=p[2]-origin[2],d=sa*x+ca*z;
 return [w/2+s*(ca*x-sa*z),h/2+s*(cb*y-sb*d),sb*y+cb*d,p];
 }
 const size=Math.max(1.5,devicePixelRatio*2);
 for(const [x,y,z,p] of pts.map(project).sort((u,v)=>v[2]-u[2])){
 if(x<0||x>w||y<0||y>h)continue;
 g.fillStyle='rgb('+p[3]+','+p[4]+','+p[5]+')';g.fillRect(x,y,size,size);
 }
 if(show){
 g.strokeStyle=g.fillStyle='#69f8c2';g.lineWidth=size;g.beginPath();
 for(const [x,y] of track.map(project)){g.lineTo(x,y);g.fillRect(x-size,y-size,size*2,size*2)}g.stroke();
 }
}
c.onpointerdown=e=>c.setPointerCapture(e.pointerId);
c.onpointermove=e=>{if(c.hasPointerCapture(e.pointerId)){a+=e.movementX*.008;b+=e.movementY*.008;draw()}};
c.onwheel=e=>{e.preventDefault();zoom=Math.min(50,Math.max(.05,zoom*Math.exp(-e.deltaY*.001)));draw()};
home.onclick=()=>{a=.67;b=.35;zoom=1;draw()};topview.onclick=()=>{a=0;b=Math.PI/2;draw()};toggle.onclick=()=>{show=!show;draw()};
onresize=draw;draw();
</script></html>"""
(root/'viewer.html').write_text(html.replace('POINTDATA',json.dumps(points)).replace('TRACKDATA',json.dumps(path)).replace('ERRORVAL',str(round(stats['mean_point_error_px'],3))),encoding='utf8')