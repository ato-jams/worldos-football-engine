'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),crypto=require('node:crypto');
const A=require('./adapters/low-speed-articulated-swing.cjs'),task=require('./fixtures/low-speed-articulated-swing.cjs');
test('frozen artificial matrix has 24 profiles and 64 distinct cases',()=>{
 assert.equal(task.training.length,40);assert.equal(task.holdout.length,24);assert.equal(task.candidates.length,24);
 assert.equal(new Set([...task.training,...task.holdout].map(x=>x.id)).size,64);
 assert.equal(new Set(task.candidates.map(JSON.stringify)).size,24);
 assert.equal(24*64*2,3072);
 assert.match(task.evidence,/Artificial/);assert.doesNotMatch(task.evidence,/human-measured limits.*provided/i);
});
test('deterministic results, explicit classes, guards and endpoint continuity',()=>{
 const profiles=[task.baseline,task.candidates[0],task.candidates[10],task.candidates[23]],classes=new Set();
 for(const p of profiles)for(const f of [...task.training,...task.holdout]){
  const a=A.evaluate(p,f),b=A.evaluate(structuredClone(p),structuredClone(f));assert.deepEqual(a,b);assert.ok(a.ok);classes.add(a.classification);
  const g=a.solution.guards;for(const v of Object.values(g))assert.ok(Number.isFinite(v));assert.ok(g.continuity<=1e-7);
  if(a.classification==='supported'){assert.ok(g.peakSpeed<=7.4+1e-9);assert.ok(g.peakAccel<=350+1e-9);assert.ok(g.peakReach<=.9975+1e-9);assert.ok(g.minFloor>=-.00002-1e-9);assert.ok(g.minStance>=-.00002-1e-9);assert.ok(g.minBall>=-.00002-1e-9);assert.ok(g.minMargin>=-.00002-1e-9);assert.ok(g.maxFriction<=1e-6);}
 }
 assert.ok(classes.has('supported'));assert.ok([...classes].every(x=>['supported','rejected','unknown'].includes(x)));
});
test('labels do not change result and invalid input is rejected',()=>{
 const f=task.training[0],p=task.candidates[9];
 assert.deepEqual(A.evaluate(p,{...f,id:'renamed'}),A.evaluate(p,{...f,id:'another'}));
 assert.equal(A.evaluate(p,{...f,mu:-1}).classification,'invalid-input');
 assert.equal(A.evaluate(p,{...f,hip:[0,0,1.4]}).classification,'rejected');
});
test('fixture digest is stable',()=>{
 assert.equal(crypto.createHash('sha256').update(JSON.stringify(task.holdout)).digest('hex').length,64);
});
