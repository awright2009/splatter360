// Exercise the real worker and local writable stream in an isolated browser profile.
// Substitute an OPFS file handle for the interactive save dialog during testing.
const {chromium}=require('playwright')
const assert=require('node:assert/strict')
const {execFileSync}=require('node:child_process')
const path=require('node:path')
;(async()=>{
 const browser=await chromium.launch({executablePath:process.env.BROWSER_EXE||undefined})
 try{
  const ctx=await browser.newContext()
  const p=await ctx.newPage(),url=process.argv[2]
  const violations=[]
  p.on('pageerror',e=>violations.push(e.message))
  p.on('request',r=>{if(!r.url().startsWith('blob:')&&(r.method()!=='GET'||!r.url().startsWith(url)))violations.push(r.url())})
  p.on('console',msg=>console.log(msg.text().slice(0,160)))
  await p.goto(url)
  await p.waitForFunction(()=>document.querySelector('#offline').textContent.includes('ready'))
  await ctx.setOffline(true)
  await p.reload()
  await p.evaluate(()=>{
   window.showSaveFilePicker=async()=>window.destination=await (await navigator.storage.getDirectory()).getFileHandle('stream.ply',{create:true})
   const Original=Worker
   window.heaps=[]
   window.Worker=class extends Original{
    constructor(...args){
     super(...args)
     this.addEventListener('message',({data})=>{if(data.heap){console.log('window',data.count,data.heap);heaps.push(data.heap)}})
    }
   }
  })
  await p.setInputFiles('#files',[process.argv[3],...process.argv.slice(8)])
  await p.check('#long')
  await p.fill('#start',process.argv[7]||'60')
  await p.fill('#span',process.argv[4]||'0.65')
  await p.selectOption('#w',process.argv[5]||'192')
  await p.fill('#window',process.argv[6]||'0.2')
  await p.selectOption('#spacing','4')
  await p.fill('#iterations','2')
  await p.click('#run')
  await p.waitForFunction(()=>!document.querySelector('#stop').hidden || document.querySelector('#status').textContent!=='Ready to reconstruct.')
  await p.waitForSelector('#stop',{state:'hidden',timeout:600000})
  const status=await p.innerText('#status')
  console.log(status,await p.innerText('#quality'))
  assert.match(status,/Saved [0-9]+ windows/)
  const heaps=await p.evaluate(()=>window.heaps)
  assert(heaps.length>=2)
  assert(Math.max(...heaps)<1024**3)
  const [download]=await Promise.all([p.waitForEvent('download'),p.evaluate(async()=>{
   const a=document.createElement('a');a.download='stream.ply'
   a.href=URL.createObjectURL(await window.destination.getFile());a.click()
  })])
  execFileSync(process.execPath,[path.join(__dirname,'check-ply.cjs'),await download.path()],{stdio:'inherit'})
  assert.deepEqual(violations,[])
 }finally{await browser.close()}
})().catch(e=>{console.error(e);process.exitCode=1})
