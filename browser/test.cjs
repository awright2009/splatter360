// npm install --no-save playwright, then node test.cjs http://localhost:8080/
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
const {execFileSync}=require('node:child_process')
const path=require('node:path')
;(async()=>{
 const browser=await chromium.launch({executablePath:process.env.BROWSER_EXE||undefined})
 try{
  const ctx=await browser.newContext()
  const p=await ctx.newPage()
  const url=process.argv[2]||'http://localhost:8080/'
  const violations=[]
  p.on('pageerror',e=>violations.push(e.message))
  p.on('request',r=>{
   if(r.url().startsWith('blob:'))return
   if(r.method()!=='GET'||!r.url().startsWith(url))violations.push(r.url())
  })
  p.setDefaultTimeout(180000)
  await p.goto(url)
  await p.waitForFunction(()=>document.querySelector('#offline').textContent.includes('ready'))
  await ctx.setOffline(true)
  await p.reload()
  for(const mode of ['sample','accelerated','stationary',...process.argv.slice(3)]){
   if(mode==='stationary'){
    await p.evaluate(async()=>{
     const data=new DataTransfer()
     const frame=await new Promise(resolve=>document.querySelector('#input').toBlob(resolve))
     for(let i=0;i<5;i++)data.items.add(new File([frame],i+'.png',{type:'image/png'}))
     const input=document.querySelector('#files')
     input.files=data.files
     input.dispatchEvent(new Event('change'))
    })
   }else if(mode!=='sample'&&mode!=='accelerated'){
    await p.setInputFiles('#files',mode)
    await p.fill('#start','60')
    await p.fill('#span','0.2')
    assert(await p.isChecked('#rig'))
   }
   await p.setChecked('#gpu',mode==='accelerated')
   await p.fill('#iterations','3')
   await p.click('#run')
   await p.waitForSelector('#stop',{state:'hidden'})
   const info=await p.innerText('#quality')
   console.log(path.basename(mode),await p.innerText('#status'),info,await p.innerText('#backend'))
   if(mode==='stationary'){
    assert.match(await p.innerText('#status'),/parallax|rejected/)
    assert(await p.isHidden('#save'))
    continue
   }
   assert(await p.isVisible('#save'))
   assert.match(info,/Ceres/)
   if(mode.endsWith('.360'))assert.match(info,/[1-6]\/6 faces/)
   assert.match(info,/\d+ EPnP poses?\b/)
   if(mode==='sample'||mode==='accelerated')assert.match(info,/\b[1-9]\d* EPnP poses?\b/)
   const [,sift,points,before,after]=info.match(/(\d+) SIFT matches · (\d+) landmarks · Robust error ([\d.]+) → ([\d.]+)/)
   assert(+sift>0&&+points>=16&&+after<=+before&&+after<1.8)
   const [download]=await Promise.all([p.waitForEvent('download'),p.click('#save')])
   execFileSync(process.execPath,[path.join(__dirname,'check-ply.cjs'),await download.path()],{stdio:'inherit'})
  }
  assert.deepEqual(violations,[])
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
