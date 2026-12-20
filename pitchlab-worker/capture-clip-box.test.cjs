'use strict';
const assert=require('node:assert/strict'),{test}=require('node:test');
const {solve,verify,make,evaluate}=require('./adapters/capture-clip-box.cjs');
const {training,holdout}=require('./fixtures/capture-clip-box-recipes.cjs');
const simple={feet:[[[-.2,-.05],[-.1,-.05],[-.1,.05],[-.2,.05]],[[.1,-.05],[.2,-.05],[.2,.05],[.1,.05]]],p:[0,0],v:[0,0],z:1,zv:0,N:700,m:70,g:9.81,drag:[0,0],dz:0,cap:350,dt:1/480,lo:.25,hi:.75,margin:.001,wanted:[0,0]};
const parity=f=>{
 const a=solve(f,0),b=solve(f,1,true);
 assert.deepStrictEqual(a.result,b.result);
 assert.equal(b.w.skipAuditViolations,0);
 assert.ok(verify(f,b.result).ok);
 return b;
};
test('interior same exact weighted witness without any clip; no state substitution',()=>{
 const f=structuredClone(simple),before=structuredClone(f),a=parity(f);
 assert.equal(a.result.state,'witness');assert.deepStrictEqual(f,before);
 assert.equal(a.w.clipCalls,0);assert.equal(a.w.skips,8);assert.equal(a.w.boxScans,1);
});
test('active, near-edge and empty capture constraints retain clipping',()=>{
 let active=0,empty=0;
 for(let i=-45;i<=45;i++){
  const f={...simple,v:[0,.005*i],wanted:[0,.08]};
  const b=parity(f);if(b.w.clipCalls)active++;if(b.result.state!=='witness')empty++;
 }
 assert.ok(active>0&&empty>0);
});
test('rotated/translated shapes, variable load ranges, finite clocks: bit equality and independent guards',()=>{
 for(const rec of [training[0],training[21],training[55],holdout[1],holdout[23],holdout[47]]){
  const a=evaluate({mode:0},rec),b=evaluate({mode:1},rec);
  assert.ok(a.ok&&b.ok);assert.equal(b.falsePass,0);assert.equal(b.falseReject,0);
  assert.equal(a.witness,b.witness);assert.equal(a.invalid,b.invalid);
  assert.equal(b.mismatch,0);assert.ok(b.loss<a.loss);
 }
});
test('unknown, nonfinite, degenerate, out-of-domain input does not yield acceptance',()=>{
 for(const f of [{...simple,N:0},{...simple,v:[Infinity,0]},{...simple,p:[17,0]},{...simple,feet:[simple.feet[0],[[0,0],[0,0],[0,0]]]},{...simple,lo:.7,hi:.6},{...simple,z:0}]){
  const b=parity(f);assert.equal(b.result.state,'unknown');assert.equal(b.w.skips,0);
 }
});
test('fixed evaluation is pure, independent of recipe order and repeats',()=>{
 const recipes=[training[8],holdout[12],training[33]];
 const a=recipes.map(f=>evaluate({mode:1},f));
 const b=recipes.slice().reverse().map(f=>evaluate({mode:1},f)).reverse();
 assert.deepStrictEqual(a,b);
});
