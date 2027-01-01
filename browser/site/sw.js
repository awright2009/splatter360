const name='splatter360-lab-v5'
const files=['./','index.html','mark.svg','style.css','app.js','worker.js','splat.js','splat.wasm','max2.js','depth.js','COLMAP.txt','VLFeat.txt','Ceres.txt','Eigen.txt','Emscripten.txt'].map(f=>new URL(f,self.registration.scope).href)
self.oninstall=e=>e.waitUntil((async()=>{
 const cache=await caches.open(name)
 await cache.addAll(files.map(url=>new Request(url,{cache:'reload'})))
 await self.skipWaiting()
})())
self.onactivate=e=>e.waitUntil((async()=>{
 for(const k of await caches.keys())if(k.startsWith('splatter360-lab-')&&k!==name)await caches.delete(k)
 await clients.claim()
})())
self.onfetch=e=>{
 if(e.request.method==='GET'&&files.includes(e.request.url))
  e.respondWith(caches.open(name).then(c=>c.match(e.request)).then(r=>r||fetch(e.request)))
}
