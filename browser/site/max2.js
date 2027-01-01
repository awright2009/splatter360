// Seek directly to two constant-rate H24-5888 tracks without loading the recording.
async function maxTracks(file){
 const check=b=>{if(!b)throw Error('Expected a MAX2 dual-track 5888 × 1920 HEVC recording.')}
 let d
 for(let p=0;p+8<=file.size;){
  const h=new DataView(await file.slice(p,p+16).arrayBuffer())
  const n=h.getUint32(0)===1?Number(h.getBigUint64(8)):h.getUint32(0)
  check(n>=8&&p+n<=file.size)
  if(h.getUint32(4)===0x6d6f6f76){
   check(n<64*1024*1024)
   d=new DataView(await file.slice(p,p+n).arrayBuffer());break
  }
  p+=n
 }
 check(d)
 const u=i=>d.getUint32(i),tag=i=>String.fromCharCode(...new Uint8Array(d.buffer,i,4))
 function children(p,t,skip=8){
  const out=[]
  for(let i=p+skip;i+8<=p+u(p);i+=u(i)){
   check(u(i)>=8&&i+u(i)<=p+u(p))
   if(tag(i+4)===t)out.push(i)
  }
  return out
 }
 const child=(p,t,s)=>children(p,t,s)[0]
 const tracks=[]
 for(const tr of children(0,'trak')){
  const md=child(tr,'mdia'),st=child(child(md,'minf'),'stbl'),desc=child(st,'stsd')+16
  if(tag(desc+4)!=='hvc1'||d.getUint16(desc+32)!==5888||d.getUint16(desc+34)!==1920)continue
  const hv=child(desc,'hvcC',86),sz=child(st,'stsz'),sc=child(st,'stsc'),tt=child(st,'stts'),ss=child(st,'stss')
  const co=child(st,'stco'),off=co||child(st,'co64'),mh=child(md,'mdhd')
  check(hv&&sz&&sc&&tt&&ss&&off&&mh&&u(sc+12)===1&&u(sc+20)===1&&u(tt+12)===1&&!u(sz+12))
  const fps=u(mh+(d.getUint8(mh+8)?28:20))/u(tt+20),n=u(sz+16)
  check(n&&n===u(off+12)&&n<2000000&&u(ss+12)<=n&&fps>0&&fps<=120)
  const keys=new Set(Array.from({length:u(ss+12)},(_,i)=>u(ss+16+i*4)-1))
  tracks.push({fps,n,keys,config:{codec:'hvc1.1.6.L'+d.getUint8(hv+20)+'.B0',codedWidth:5888,codedHeight:1920,description:d.buffer.slice(hv+8,hv+u(hv))},
   async read(i){
    const start=co?u(off+16+4*i):Number(d.getBigUint64(off+16+8*i)),len=u(sz+20+4*i)
    check(len<=16777216&&start+len<=file.size)
    return new EncodedVideoChunk({type:keys.has(i)?'key':'delta',timestamp:i,data:await file.slice(start,start+len).arrayBuffer()})
   }})
 }
 check(tracks.length===2&&tracks[0].fps===tracks[1].fps&&tracks[0].n===tracks[1].n)
 return tracks
}
async function stripsFor(track,ids){
 if(!self.VideoDecoder||!(await VideoDecoder.isConfigSupported(track.config)).supported)
  throw Error('HEVC decoding unavailable. Try Edge with HEVC support or use a perspective export.')
 const canvas=new OffscreenCanvas(1472,480),ctx=canvas.getContext('2d',{willReadFrequently:true})
 const frames=new Map()
 let error
 const dec=new VideoDecoder({error:e=>error=e,output:v=>{
  try{
   if(ids.includes(v.timestamp)){
    ctx.drawImage(v,0,0,1472,480)
    frames.set(v.timestamp,ctx.getImageData(0,0,1472,480).data)
   }
  }catch(e){error=e}finally{v.close()}
 }})
 try{
  dec.configure(track.config)
  let i=ids[0]
  while(i>0&&!track.keys.has(i))i--
  if(ids.at(-1)-i>600)throw Error('Choose a shorter interval.')
  for(;i<=ids.at(-1);i++){
   while(!error&&dec.decodeQueueSize>5)await new Promise(r=>setTimeout(r,5))
   if(error)throw error
   dec.decode(await track.read(i))
  }
  await dec.flush()
  if(error)throw error
  if(frames.size!==ids.length)throw Error('HEVC decoder returned incomplete frames.')
  return frames
 }finally{if(dec.state!=='closed')dec.close()}
}
// Windows share two exact sample IDs. Derive all IDs from a single time grid.
async function sequence(o){
 // Index chapters one at a time. Keep sample tables only for the active one.
 const chapters=[]
 let n=0,fps=0,current,tracks
 for(const file of o.max){
  tracks=await maxTracks(file)
  if(fps&&fps!==tracks[0].fps)throw Error('MAX2 chapters need matching frame rates.')
  fps=tracks[0].fps
  current={file,start:n,end:n+tracks[0].n}
  n=current.end
  chapters.push(current)
 }
 async function decode(row,ids){
  const frames=new Map()
  for(const chapter of chapters){
   if(chapter.end<=ids[0]||chapter.start>ids.at(-1))continue
   const local=ids.filter(i=>i>=chapter.start&&i<chapter.end).map(i=>i-chapter.start)
   if(!local.length)continue
   if(current!==chapter){
    tracks=await maxTracks(chapter.file)
    current=chapter
   }
   for(const [i,data] of await stripsFor(tracks[row],local))frames.set(i+chapter.start,data)
  }
  return frames
 }
 const first=Math.round(o.start*fps),last=Math.round((o.whole?n-1:(o.start+o.span)*fps))
 if(first<0||last>=n||last-first<o.n-1)throw Error('Choose at least '+o.n+' distinct frames within '+(n/fps).toFixed(2)+' seconds.')
 const stride=o.n-2
 const intervals=Math.max(o.n-1,Math.round(o.window*fps))
 const windows=o.long?Math.max(1,Math.min(Math.floor((last-first-1)/stride),Math.ceil(((last-first)*(o.n-1)/intervals-1)/stride))):1
 function samples(k){
  return Array.from({length:o.n},(_,i)=>first+Math.round((last-first)*(stride*k+i)/(stride*windows+1)))
 }
 return {decode,windows,samples,overlap:[]}
}

async function fromMax(seq,k,o,m){
 const ids=seq.samples(k)
 const fresh=k?ids.slice(2):ids
 progress('Decoding first HEVC track',4)
 const top=await seq.decode(0,fresh)
 progress('Decoding second HEVC track',12)
 const bottom=await seq.decode(1,fresh)
 // Reuse the exact strip pixels on both sides of a window boundary.
 for(const [i,t,b] of seq.overlap){top.set(i,t);bottom.set(i,b)}
 seq.overlap=ids.slice(-2).map(i=>[i,top.get(i),bottom.get(i)])
 const angles=o.rig?[[0,0],[90,0],[180,0],[270,0],[0,90],[0,-90]]:[[o.yaw,o.pitch]]
 for(const id of ids){
  for(const [row,map] of [top,bottom].entries()){
   const addr=m._strip(row)
   m.HEAPU8.set(map.get(id),addr);map.delete(id)
  }
  for(const [yaw,pitch] of angles){
   const ptr=m._frame(o.w,o.rig?100:o.fov)
   if(!ptr)throw Error('Unsupported frame dimensions.')
   m._rectify(yaw*Math.PI/180,pitch*Math.PI/180)
   if(id===ids[0]&&yaw===angles[0][0]&&pitch===angles[0][1])picture(ptr,o.w,'input')
  }
 }
}
