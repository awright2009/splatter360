importScripts('splat.js','max2.js','depth.js')
let m
const progress=(status,percent)=>postMessage({status,percent})
function picture(addr,w,target){
 const rgba=m.HEAPU8.slice(addr,addr+w*w*4)
 postMessage({rgba,w,target},[rgba.buffer])
}
function ply(n){
 const fields='x y z nx ny nz f_dc_0 f_dc_1 f_dc_2 opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3'.split(' ')
 const header=['ply','format binary_little_endian 1.0','comment Splatter360 Web SH0','element vertex '+n,...fields.map(k=>'property float '+k),'end_header',''].join('\n')
 const p=m._exportData()
 return new Blob([header,m.HEAPU8.slice(p,p+n*68)],{type:'application/octet-stream'})
}
onmessage=async({data:o})=>{
 try{
  const {w,n,iterations}=o
  progress('Loading CPU engine',2)
  m=await Splatter()
  if(o.max)await fromMax(o.max,o,m)
  else for(const a of o.frames){
   const p=m._frame(w,o.fov)
   m.HEAPU8.set(a,p)
  }
  progress('Matching SIFT features and refining poses',23)
  let count=m._prepare()
  postMessage({epnp:m._registeredPoses(),sift:m._siftMatches(),points:m._landmarks(),before:m._initialError(),after:m._finalError(),tracks:m._countTracks(),inliers:m._countInliers(),count:0})
  if(count===-4)throw Error('Multi-view refinement rejected this sequence. Try a shorter interval or a better textured scene.')
  if(count>0){
   progress('Estimating depth',28)
   let used=false
   if(o.gpu){
    progress('Starting WebGPU depth estimation',29)
    try{used=await sweepGPU(m,w,o.spacing)}catch(e){console.warn('WebGPU unavailable',e.message)}
   }
   postMessage({backend:used?'WebGPU depth + CPU training':'CPU / WASM'})
   count=m._initialize(o.spacing)
  }
  postMessage({tracks:m._countTracks(),inliers:m._countInliers(),count:Math.max(0,count)})
  if(count<0)throw Error('Insufficient consistent parallax. Use a textured, stationary scene with smooth sideways motion. Try changing the interval or lens angle.')
  const batch=Math.max(1,Math.ceil(iterations/12))
  for(let i=0;i<=iterations;i+=batch){
   const ptr=m._preview(0)
   picture(ptr,w,'output')
   progress('Training · '+i+' / '+iterations,35+63*i/iterations)
   if(i<iterations&&m._train(Math.min(batch,iterations-i))<0)throw Error('Training exceeded numeric or memory limits. Reduce resolution.')
  }
  picture(m._preview(0),w,'output')
  postMessage({file:ply(count),status:'Reconstruction complete',percent:100})
 }catch(e){postMessage({error:e.message||String(e)})}
}



