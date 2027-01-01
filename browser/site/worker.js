importScripts('splat.js','max2.js','depth.js')
let m,k=0,windows=1,finish=false
const progress=(status,percent)=>postMessage({status:(windows>1?'Window '+(k+1)+' / '+windows+' · ':'')+status,percent:(k*100+percent)/windows})
function picture(addr,w,target){
 const rgba=m.HEAPU8.slice(addr,addr+w*w*4)
 postMessage({rgba,w,target},[rgba.buffer])
}
function headerFor(n){
 const fields='x y z nx ny nz f_dc_0 f_dc_1 f_dc_2 opacity scale_0 scale_1 scale_2 rot_0 rot_1 rot_2 rot_3'.split(' ')
 const header=['ply','format binary_little_endian 1.0','comment Splatter360 Web SH0','element vertex '+String(n).padEnd(15),...fields.map(k=>'property float '+k),'end_header',''].join('\n')
 return new TextEncoder().encode(header)
}
onmessage=async({data:o})=>{
 if(o.finish){finish=true;return}
 let file,scratch,dir,name
 const sizes=[]
 try{
  const {w,n,iterations}=o
  const faces=o.rig?6:1
  const seq=o.max?await sequence(o):null
  windows=seq?.windows||1
  let total=0
  if(windows>1&&!o.destination)throw Error('Select a local PLY destination for a long recording.')
  if(o.destination){
   file=await o.destination.createWritable()
   await file.write(headerFor(0))
  }
  if(windows>8){
   dir=await navigator.storage.getDirectory()
   name='s360-'+crypto.randomUUID()+'.tmp'
   postMessage({scratch:name})
   scratch=await (await dir.getFileHandle(name,{create:true})).createSyncAccessHandle()
  }
  progress('Loading CPU engine',2)
  m=await Splatter()
  if(scratch)m._enableLoops()
  for(k=0;k<windows;k++){
   m._resetWindow(faces)
   if(o.max)await fromMax(seq,k,o,m)
   else for(const a of o.frames){
    const p=m._frame(w,o.fov)
    m.HEAPU8.set(a,p)
   }
   progress('Matching SIFT features and refining poses',23)
   let count=m._prepare()
   postMessage({faces,support:m._supportedFaces(),epnp:m._registeredPoses(),sift:m._siftMatches(),points:m._landmarks(),before:m._initialError(),after:m._finalError(),tracks:m._countTracks(),inliers:m._countInliers(),count:total})
   if(count===-5)throw Error('The overlapping poses disagree. Reduce the window duration or use a different start point.')
   if(count===-4)throw Error('Multi-view refinement rejected this sequence. Try a shorter interval or a better textured scene.')
   if(count>0){
    progress('Estimating depth',28)
    let used=false
    for(let face=0;face<faces;face++){
     m._selectFace(face)
     used=false
     if(o.gpu){
     progress('Starting WebGPU depth estimation',29)
     try{used=await sweepGPU(m,w,o.spacing)}catch(e){console.warn('WebGPU unavailable',e.message)}
    }
     m._seedFace(o.spacing)
    }
    postMessage({backend:used?'WebGPU depth + CPU training':'CPU / WASM'})
    count=m._initialize()
   }
   postMessage({tracks:m._countTracks(),inliers:m._countInliers(),count:total+Math.max(0,count)})
   if(count<0)throw Error('Insufficient consistent parallax. Use a textured, stationary scene with smooth sideways motion. Try changing the interval or lens angle.')
   const budget=Math.max(iterations,faces*n)
   const batch=Math.max(1,Math.ceil(budget/12))
   for(let i=0;i<=budget;i+=batch){
    const ptr=m._preview(0)
    picture(ptr,w,'output')
    progress('Training · '+i+' / '+budget,35+63*i/budget)
    if(i<budget&&m._train(Math.min(batch,budget-i))<0)throw Error('Training exceeded numeric or memory limits. Reduce resolution.')
   }
   picture(m._preview(0),w,'output')
   const ptr=m._exportData()
   if(!ptr)throw Error('Invalid global transform.')
   const data=m.HEAPU8.slice(ptr,ptr+count*68)
   total+=count
   if(total>2147483647)throw Error('Output exceeds the portable PLY vertex limit.')
   if(scratch){
    if(scratch.write(data)!==data.length)throw Error('Insufficient temporary space for loop closure.')
    sizes.push(count)
   }else if(file)await file.write(data)
   else postMessage({file:new Blob([headerFor(total),data]),status:'Reconstruction complete',percent:100})
   if(file){
    postMessage({count:total,heap:m.HEAPU8.byteLength})
    if(finish)break
   }
  }
  if(file){
   const loops=m._loopCount()
   if(scratch){
    let offset=0
    for(let i=0;i<sizes.length;i++){
     postMessage({status:'Finalizing window '+(i+1)+' / '+sizes.length+' · '+loops+' verified loops',percent:99})
     for(let left=sizes[i];left>0;left-=65536){
      const n=Math.min(left,65536),ptr=m._loopBuffer(n)
      const buffer=m.HEAPU8.subarray(ptr,ptr+n*68)
      if(!ptr||scratch.read(buffer,{at:offset})!==n*68)throw Error('Incomplete temporary PLY.')
      if(loops&&!m._correctWindow(i))throw Error('Invalid loop correction.')
      await file.write(buffer)
      offset+=n*68
     }
    }
    scratch.close();scratch=null
    await dir.removeEntry(name);name=null
   }
   await file.seek(0);await file.write(headerFor(total));await file.close()
   const saved=Math.min(k+1,windows)
   postMessage({done:true,status:'Saved '+saved+' windows to '+o.destination.name+' · '+loops+' verified loops',percent:100,count:total})
  }
 }catch(e){
  if(scratch)try{scratch.close()}catch{}
  if(name)await dir.removeEntry(name).catch(()=>{})
  if(file)await file.abort().catch(()=>{})
  postMessage({error:(windows>1?'Window '+(k+1)+' failed. ':'')+(e.message||String(e))})
 }
}
