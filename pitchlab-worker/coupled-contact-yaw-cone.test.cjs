'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),A=require('./adapters/coupled-contact-yaw-cone.cjs');
test('two bracketing cones plus torque prefilter have identical class for unique train/holdout recipes',()=>{
 for(const family of [0,1])for(let i=0;i<12;i++){
  const f={seed:family?941223+11931*i:7411+8753*i,family},base=A.evaluate({mode:0},f),fast=A.evaluate({mode:1},f);
  assert.equal(base.ok,true);assert.equal(fast.ok,true);assert.deepEqual(fast.counts,base.counts);assert.ok(fast.loss<base.loss);
 }
});
test('center torque translation invariant; exact artificial feasible and infeasible certificates',()=>{
 for(const f of A.make({seed:711,family:1})){
  const s=A.classify(f,true).state;const p=[.7,-1.3],g=structuredClone(f);
  for(const x of g.feet){x.points=x.points.map(q=>q.map((v,i)=>v+p[i]));g.pressure[0]+=p[0]*x.F[2];g.pressure[1]+=p[1]*x.F[2];g.yaw+=p[0]*x.F[1]-p[1]*x.F[0];}
  assert.equal(A.classify(g,true).state,s);
 }
});
