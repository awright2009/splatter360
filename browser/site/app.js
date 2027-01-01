'use strict'
const $=id=>document.getElementById(id)
let files=[],sample=false,job,link
const statusText=t=>$('status').textContent=t
if('serviceWorker'in navigator)navigator.serviceWorker.register('sw.js').then(()=>navigator.serviceWorker.ready).then(()=>$('offline').textContent='● Offline ready').catch(()=>$('offline').textContent='Cache unavailable')
else $('offline').textContent='Online only'
function display(id,rgba,w){
 const cv=$(id)
 cv.height=cv.width=w
 cv.getContext('2d').putImageData(new ImageData(new Uint8ClampedArray(rgba.buffer),w,w),0,0)
}
// A deterministic, translated camera viewing textured surfaces at three depths.
function demo(w,t){
 const cv=document.createElement('canvas');cv.width=cv.height=w
 const ctx=cv.getContext('2d')
 ctx.scale(w/320,w/320)
 let x=45
 function rand(){x=x*16807%2147483647;return x/2147483647}
 function plane(dx,left,top,width,height,base){
  ctx.save();ctx.translate(left-dx*t,top)
  ctx.fillStyle=base;ctx.fillRect(0,0,width,height)
  for(let i=0;i<width*height/60;i++){
   ctx.fillStyle=['#9ae3ff','#f6a864','#fff','#1e3859','#743e70'][i%5]
   ctx.globalAlpha=.3+.7*rand()
   ctx.fillRect(rand()*(width-9),rand()*(height-9),2+rand()*7,2+rand()*7)
  }
  ctx.restore()
 }
 plane(5,0,0,360,320,'#1f3657')
 plane(11,30,50,120,230,'#398794')
 plane(19,182,130,110,200,'#c67153')
 return ctx.getImageData(0,0,w,w).data
}
function clear(){document.querySelector('#quality').textContent=''
 document.querySelector('#backend').textContent='CPU / WASM'
 if(link)URL.revokeObjectURL(link)
 link=null;$('save').hidden=true
 for(const id of ['tracks','inliers','count','elapsed'])$(id).textContent='—'
 $('output').width=320
 document.querySelector('progress').value=0
}
function captureMode(){
 const max=!$('maxOptions').hidden, stream=max&&$('long').checked
 $('angles').hidden=!max||$('rig').checked
 $('streamOptions').hidden=!stream
 $('span').disabled=stream&&$('whole').checked
 if(stream)$('span').removeAttribute('max')
 else $('span').max='5'
 $('fov').disabled=sample||(max&&$('rig').checked)
}
for(const id of ['rig','long','whole'])$(id).onchange=captureMode
function select(list){
 clear()
 files=list;sample=!list.length
 const max=/\.360$/i.test(files[0]?.name||'')
 $('input').width=320
 $('maxOptions').hidden=!max
 $('time').hidden=sample||(!max&&files.length>1)
 $('n').disabled=!max&&files.length>1
 captureMode()
 $('name').textContent=sample?'Sample · Three textured planes':files.length>1?files.length+(max?' MAX2 chapters':' photos')+' · sorted by filename':files[0].name
 if(sample)display('input',demo(320,0),320)
 $('run').disabled=false;statusText('Ready to reconstruct.')
}
$('demo').onclick=()=>select([])
$('open').onclick=()=>$('files').click()
$('files').onchange=e=>{
 if(e.target.files.length)select([...e.target.files].sort((a,b)=>a.name.localeCompare(b.name,undefined,{numeric:true})))
 e.target.value=''
}
function end(){
 if(!job)return
 clearInterval(job.clock);job.worker.terminate();job.cancel.abort()
 const temp=job.scratch
 if(temp)navigator.storage.getDirectory().then(dir=>dir.removeEntry(temp)).catch(()=>{})
 job=null
 $('finish').hidden=true;$('stop').hidden=true;$('run').hidden=false
 for(const el of document.querySelectorAll('aside :disabled'))if(el.dataset.lock){el.disabled=false;delete el.dataset.lock}
}
$('finish').onclick=()=>{
 job?.worker.postMessage({finish:true})
 $('finish').disabled=true
 statusText('Finishing the current window…')
}
$('stop').onclick=()=>{end();statusText('Canceled.')}
function wait(video,event,signal){
 return new Promise((resolve,reject)=>{
  const finish=e=>{
   clearTimeout(timer);video.removeEventListener(event,finish);video.removeEventListener('error',finish);signal.removeEventListener('abort',finish)
   if(e?.type===event)resolve()
   else reject(Error('Could not decode video. Try a browser-supported MP4 or a photo sequence.'))
  }
  const timer=setTimeout(finish,20000)
  video.addEventListener(event,finish);video.addEventListener('error',finish);signal.addEventListener('abort',finish)
 })
}
async function readFrames(o,signal){
 const {w,n}=o
 const cv=document.createElement('canvas');cv.width=cv.height=w
 const ctx=cv.getContext('2d',{willReadFrequently:true})
 const v=document.createElement('video')
 v.muted=true;v.playsInline=true;v.preload='auto'
 let url
 try{
  if(!sample&&files.length===1){
   if(files[0].type.startsWith('image/'))throw Error('Select at least three photos together.')
   url=URL.createObjectURL(files[0])
   const loaded=wait(v,'loadeddata',signal);v.src=url;await loaded
   if(o.start+o.span>=v.duration)throw Error('Choose a segment within '+v.duration.toFixed(2)+' seconds.')
  }
  for(let i=0;i<n;i++){
   signal.throwIfAborted()
   const t=i/(n-1)
   if(sample)o.frames.push(demo(w,t))
   else{
    let img
    if(url){
     const time=o.start+o.span*t
     if(Math.abs(v.currentTime-time)>.00001){
      const seek=wait(v,'seeked',signal);v.currentTime=time;await seek
     }
     img=v
    }else img=await createImageBitmap(files[i])
    const a=img.videoWidth||img.width,b=img.videoHeight||img.height,k=Math.min(a,b)
    ctx.drawImage(img,(a-k)/2,(b-k)/2,k,k,0,0,w,w)
    img.close?.()
    o.frames.push(ctx.getImageData(0,0,w,w).data)
   }
   if(!i)display('input',o.frames[0],w)
  }
 }finally{if(url){v.removeAttribute('src');v.load();URL.revokeObjectURL(url)}}
}
$('run').onclick=async()=>{
 if(job)return
 const o={frames:[],gpu:$('gpu').checked}
 for(const id of ['start','span','window','w','fov','yaw','pitch','n','iterations','spacing']){
  const el=$(id)
  if(el.closest('[hidden]'))continue
  if(!el.reportValidity())return
  o[id]=Number(el.value)
  if(!el.value&&!el.disabled)return statusText('Enter a value for '+id+'.')
 }
 if(files.length>1&&$('maxOptions').hidden)o.n=files.length
 if(o.n<3||o.n>15)return statusText('Select between 3 and 15 photos.')
 if(sample)o.fov=65
 if(!$('maxOptions').hidden){
  if(files.some(file=>!file.name.toLowerCase().endsWith('.360')))return statusText('Select only consecutive MAX2 chapters.')
  o.rig=$('rig').checked
  o.long=$('long').checked
  o.whole=o.long&&$('whole').checked
  if(o.long){
   if(!window.showSaveFilePicker)return statusText('Streaming needs a local save picker. Try desktop Edge or Chrome.')
   try{o.destination=await window.showSaveFilePicker({suggestedName:'Splatter360.ply',types:[{description:'Gaussian PLY',accept:{'application/octet-stream':['.ply']}}]})}
   catch(e){return statusText(e.name==='AbortError'?'Canceled.':e.message)}
   if(!o.destination.name.toLowerCase().endsWith('.ply'))return statusText('Choose a .ply output file.')
  }
 }
 clear()
 const worker=new Worker('worker.js'),cancel=new AbortController(),start=performance.now()
 const clock=setInterval(()=>$('elapsed').textContent=((performance.now()-start)/1000).toFixed(1)+' s',100)
 job={worker,clock,cancel}
 for(const el of document.querySelectorAll('aside :is(input,button,select):enabled'))if(el.id!=='stop'){el.dataset.lock=1;el.disabled=true}
 $('finish').hidden=!o.long
 $('finish').disabled=false
 $('run').hidden=true;$('stop').hidden=false
 statusText('Reading local frames…')
 const fail=t=>{if(job?.worker===worker){end();statusText(t)}}
 worker.onerror=e=>fail(e.message||'Worker could not start.')
 worker.onmessage=({data:d})=>{
  if(job?.worker!==worker)return
  if(d.error)return fail(d.error)
  if(d.backend)document.querySelector('#backend').textContent=d.backend
  if(d.rgba)display(d.target,d.rgba,d.w)
  if(d.scratch)job.scratch=d.scratch
  if(d.status){statusText(d.status);document.querySelector('progress').value=d.percent}
  if(d.sift!=null){
   const metric=d.before>0?' · Robust error '+d.before.toFixed(3)+' → '+d.after.toFixed(3)+' px':''
   $('quality').textContent='Ceres · '+d.support+'/'+d.faces+' faces with tracks · '+d.sift+' SIFT matches · '+d.points+' landmarks'+metric+' · '+d.epnp+' EPnP pose'+(d.epnp===1?'':'s')
  }
  for(const k of ['count','tracks','inliers'])if(d[k]!=null)$(k).textContent=d[k].toLocaleString()
  if(d.done){end();return}
  if(d.file){
   $('save').href=link=URL.createObjectURL(d.file);$('save').hidden=false
   $('elapsed').textContent=((performance.now()-start)/1000).toFixed(1)+' s'
   end()
  }
 }
 try{
  if(!$('maxOptions').hidden)o.max=files
  else await readFrames(o,cancel.signal)
  cancel.signal.throwIfAborted()
  worker.postMessage(o,o.frames.map(a=>a.buffer))
 }catch(e){fail(e.message)}
}
window.addEventListener('pagehide',end)
select([])
