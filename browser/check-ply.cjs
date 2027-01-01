// Run with Node.js on the SH0 binary PLY produced by this browser app.
const fs = require('node:fs')
const assert = require('node:assert/strict')
for(const file of process.argv.slice(2)){
 const b=fs.readFileSync(file)
 const end=b.indexOf('end_header\n')
 assert(end>0)
 const h=b.toString('ascii',0,end)
 assert(h.startsWith('ply\nformat binary_little_endian 1.0\n'))
 const n=Number(h.match(/element vertex (\d+)/)[1])
 assert(n>0)
 const offset=end+11
 assert.equal(b.length,offset+n*68)
 let min=Infinity,max=-Infinity
 for(let i=offset;i<b.length;i+=68){
  const row=Array.from({length:17},(_,k)=>b.readFloatLE(i+4*k))
  assert(row.every(Number.isFinite))
  assert(Math.abs(Math.hypot(...row.slice(13))-1)<1e-4)
  min=Math.min(min,row[2]);max=Math.max(max,row[2])
 }
 console.log(file,n,'valid splats, depth range',min,max)
}
