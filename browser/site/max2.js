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
async function fromMax(file,o,m){
 const [a,b]=await maxTracks(file)
 const ids=Array.from({length:o.n},(_,i)=>Math.round(a.fps*(o.start+o.span*i/(o.n-1))))
 if(ids.at(-1)>=a.n||new Set(ids).size!==ids.length)throw Error('Adjust start or duration. Need '+o.n+' distinct frames in '+(a.n/a.fps).toFixed(2)+' seconds.')
 progress('Decoding first HEVC track',4)
 const top=await stripsFor(a,ids)
 progress('Decoding second HEVC track',12)
 const bottom=await stripsFor(b,ids)
 for(const id of ids){
  const ptr=m._frame(o.w,o.fov)
  for(const [row,map] of [top,bottom].entries()){
   const addr=m._strip(row)
   m.HEAPU8.set(map.get(id),addr);map.delete(id)
  }
  m._rectify(o.yaw*Math.PI/180,o.pitch*Math.PI/180)
  if(id===ids[0])picture(ptr,o.w,'input')
 }
}
