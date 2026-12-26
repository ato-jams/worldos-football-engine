'use strict';
const assert=require('node:assert/strict'),fs=require('node:fs'),os=require('node:os'),path=require('node:path'),{performance}=require('node:perf_hooks');
const {train}=require('./checkpoint.cjs'),{evaluate}=require('./evaluate.cjs'),{createParallel}=require('./parallel.cjs');
async function test(){
 const root=fs.mkdtempSync(path.join(os.tmpdir(),'pitchlab-compare-'));
 const serial=path.join(root,'serial.json'),fast=path.join(root,'fast.json');
 const driver=createParallel(4);
 try{
  if(process.argv[2])for(const f of [serial,fast])fs.copyFileSync(process.argv[2],f);
  let s=performance.now();const sr=await train(serial,{init:!fs.existsSync(serial)});const se=await evaluate(serial);const serialMs=performance.now()-s;
  s=performance.now();const fr=await train(fast,{init:!fs.existsSync(fast),driver});const fe=await evaluate(fast,driver);const parallelMs=performance.now()-s;
  assert.equal(fs.readFileSync(serial,'utf8'),fs.readFileSync(fast,'utf8'));assert.deepEqual(JSON.parse(JSON.stringify(se)),JSON.parse(JSON.stringify(fe)));
  assert.equal(fe.learned.guard,true);assert.equal(fe.baseline.guard,true);assert.equal(fe.adopted,false);
  const broken=path.join(root,'broken.json');fs.writeFileSync(broken,'{}');await assert.rejects(train(broken,{driver}));assert.equal(fs.readFileSync(broken,'utf8'),'{}');
  console.log(JSON.stringify({exact:true,generation:fr.generation,episodes:fr.episodes,serialMs:Math.round(serialMs),parallelMs:Math.round(parallelMs),speedup:serialMs/parallelMs,invalidRejected:true,threads:driver.count}));
 }finally{await driver.close();fs.rmSync(root,{force:true,recursive:true})}
}
test().catch(e=>{console.error(e);process.exitCode=1});
