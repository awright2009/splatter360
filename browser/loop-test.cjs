// Repeat the built-in textured scene to verify the eight-window exclusion
// interval and a positive, geometrically verified return.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
;(async()=>{
 const browser=await chromium.launch({executablePath:process.env.BROWSER_EXE||undefined})
 try{
  const page=await browser.newPage()
  await page.goto(process.argv[2])
  const counts=await page.evaluate(async()=>{
   const src=`importScripts('${new URL('splat.js',location.href)}')
   onmessage=async({data})=>{
    const m=await Splatter({locateFile:()=>'${new URL('splat.wasm',location.href)}'})
    m._enableLoops()
    const out=[]
    for(let k=0;k<9;k++){
     m._resetWindow(1)
     for(const a of data)m.HEAPU8.set(a,m._frame(320,70))
     out.push([m._prepare(),m._loopCount()])
    }
    postMessage(out)
   }`
   const worker=new Worker(URL.createObjectURL(new Blob([src],{type:'text/javascript'})))
   return new Promise((resolve,reject)=>{
    worker.onmessage=e=>resolve(e.data)
    worker.onerror=e=>reject(Error(e.message))
    worker.postMessage([0,1,2,3,4].map(i=>demo(320,i/4)))
   })
  })
  assert.deepEqual(counts,[...Array(8).fill([1,0]),[1,1]])
  console.log('Automatic revisit verified')
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
