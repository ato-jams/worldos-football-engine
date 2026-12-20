'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate,fixturePaths,search,cache,capMargin,exactGuard,prefilter}=require('./adapters/discrete-pva-prefilter.cjs');
const task=require('./fixtures/discrete-pva-prefilter.cjs');
test('512+ affine 3D guard paths preserve exact survivor set and chosen result in every profile',()=>{
 // Development conditions independent of the sealed worker holdout.
 const fixtures=Array.from({length:8},(_,index)=>({index,seed:17231+9691*index}));
 let reduction=0;
 for(const f of fixtures){
  const paths=fixturePaths(f),base=search(paths,0);
  for(const {mode} of task.candidates){
   const trial=search(paths,mode,true);
   assert.equal(trial.falseRejects,0);
   assert.deepEqual(trial.feasible,base.feasible);
   assert.deepEqual(trial.best,base.best);
   assert.ok(trial.work.geometryCalls<=base.work.geometryCalls);
   if(mode===4)reduction+=base.work.geometryCalls-trial.work.geometryCalls;
  }
 }
 assert.ok(reduction>0);
});
test('boundary uncertainty delegates to unchanged complete evaluation',()=>{
 const paths=fixturePaths({seed:87381,index:4}).slice(-4);
 const c=cache(paths[0].n,paths[0].dt);
 for(const mode of [1,2,3,4]){
  for(const p of paths.slice(0,3)){
   const t=prefilter(p,c,mode,{guardSamples:0});
   assert.equal(t.reject,false);
  }
  // Full scans must label guard-near candidates uncertain, not proven.
  assert.equal(prefilter(paths[1],c,1,{guardSamples:0}).uncertain,true);
 }
 const p={...paths[0],start:[20000,0,0],end:[20000,0,1]};
 assert.equal(capMargin(p),Infinity);
 assert.deepEqual(prefilter(p,c,4,{guardSamples:0}),{reject:false,uncertain:true});
 for(const p of paths)if(prefilter(p,c,2,{guardSamples:0}).reject)assert.equal(exactGuard(p).ok,false);
});
test('worker output is pure and deterministic',()=>{
 const f={seed:823171,index:5};
 assert.deepEqual(evaluate({mode:4},f),evaluate({mode:4},f));
});
test('paired rotation/reflection/translation preserve search decisions away from the guard boundary',()=>{
 const paths=fixturePaths({seed:677721,index:3}).slice(0,-4);
 const base=search(paths,4,true);
 for(const sign of [-1,1]){
  const a=.92,co=Math.cos(a),si=Math.sin(a),r=([x,y,z])=>[co*x-si*sign*y,si*x+co*sign*y,z];
  const move=v=>{const q=r(v);return [q[0]+19.5,q[1]-7.3,q[2]];};
  const transformed=paths.map(p=>({...p,start:move(p.start),end:move(p.end),v0:r(p.v0),v1:r(p.v1),prior:r(p.prior),normal:r(p.normal),
    yaw0:a+sign*p.yaw0,yaw1:a+sign*p.yaw1,ball:move(p.ball),ballV:r(p.ballV),
    other:move(p.other),otherV:r(p.otherV),hip:move(p.hip),hipV:r(p.hipV)}));
  const trial=search(transformed,4,true);
  assert.equal(trial.falseRejects,0);
  assert.deepEqual(trial.feasible,base.feasible);
  assert.equal(trial.best?.index,base.best?.index);
  if(base.best)assert.ok(Math.abs(trial.best.peak-base.best.peak)<1e-5);
 }
});
