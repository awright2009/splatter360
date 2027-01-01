// Same inverse-depth planes and patch costs as the C++ fallback.
async function sweepGPU(m,w,stride){
 const adapter=await navigator.gpu?.requestAdapter()
 if(!adapter)return false
 const device=await adapter.requestDevice()
 try{
 const code=`
 @group(0) @binding(0) var<storage, read> data:array<f32>;
 @group(0) @binding(1) var<storage, read_write> depths:array<f32>;
 fn row(i:u32)->vec4f {return vec4f(data[i],data[i+1],data[i+2],data[i+3]);}
 @compute @workgroup_size(8,8)
 fn main(@builtin(global_invocation_id) id:vec3u){
   let w=u32(data[0]);let f=data[1];let c=(data[0]-1.)*.5;
   let xy=id.xy*${stride}u+vec2u(3);
   if(any(xy>=vec2u(w-3))){return;}
   let idx=xy.y*w+xy.x;
   let ray=vec3f((vec2f(xy)-vec2f(c))/f,1.);
   var best=432.01;var result=0.;
   for(var k=0u;k<64u;k++){
    let iz=mix(1./data[3],1./data[2],f32(k)/63.);
    let p=vec4f(ray,iz);
    var err=0.;
    for(var j=0u;j<2u;j++){
     let r=4u+j*12u;
     let h=vec3f(dot(row(r),p),dot(row(r+4),p),dot(row(r+8),p));
     let q=h.xy*(f/h.z)+vec2f(c);
     if(h.z<=0.||any(q<vec2f(3.))||any(q>=vec2f(f32(w-4)))){err=5000.;break;}
     let uv=fract(q);
     let pos=28u+(j+1)*w*w+u32(q.y)*w+u32(q.x);
     for(var y=0u;y<3u;y++){
      for(var x=0u;x<3u;x++){
       let a=pos+y*w+x-w-1u;
       let v=mix(mix(data[a],data[a+1],uv.x),mix(data[a+w],data[a+w+1],uv.x),uv.y);
       err+=abs(data[28u+idx+y*w+x-w-1u]-v);
      }
     }
    }
    if(err<best){result=1./iz;best=err;}
   }
   depths[idx]=result;
 }`
 const module=device.createShaderModule({code})
 const pipeline=await device.createComputePipelineAsync({layout:'auto',compute:{module,entryPoint:'main'}})
 const U=GPUBufferUsage,size=w*w*4
 const input=device.createBuffer({size:3*size+112,usage:U.STORAGE|U.COPY_DST})
 const out=device.createBuffer({size,usage:U.STORAGE|U.COPY_SRC})
 const read=device.createBuffer({size,usage:U.MAP_READ|U.COPY_DST})
 const ptr=m._gpuInput()
 device.queue.writeBuffer(input,0,m.HEAPU8.buffer,ptr,3*size+112)
 const group=device.createBindGroup({layout:pipeline.getBindGroupLayout(0),entries:[input,out].map((buffer,binding)=>({binding,resource:{buffer}}))})
 const encoder=device.createCommandEncoder(),pass=encoder.beginComputePass()
 pass.setPipeline(pipeline);pass.setBindGroup(0,group)
 const dim=Math.ceil(w/(8*stride))
 pass.dispatchWorkgroups(dim,dim);pass.end()
 encoder.copyBufferToBuffer(out,0,read,0,size)
 device.queue.submit([encoder.finish()])
 await read.mapAsync(GPUMapMode.READ)
 const depths=new Float32Array(read.getMappedRange())
 if(!depths.some(z=>z>0))return false
 const dest=m._gpuOutput()
 m.HEAPF32.set(depths,dest/4)
 read.unmap()
 return true
 }finally{device.destroy()}
}
