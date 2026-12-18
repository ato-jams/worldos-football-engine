'use strict';
const test=require('node:test'), assert=require('node:assert/strict');
const {evaluate,geometry}=require('./adapters/paired-rotation-sweep.cjs');
const base={r1:.11,r2:.18,w1:.52,w2:.49,nearest:.41,vz:.001,radii:.0699};
test('shared rotation cancels in the relative frame',()=>{
  const f={...base,w2:base.w1,vz:0};
  assert.equal(evaluate({depth:0,mode:0},f).accepted,false);
  assert.equal(evaluate({depth:0,mode:2},f).accepted,true);
});
test('opposite rotations and hidden overlap are not certified',()=>{
  for(const w2 of [-1.2,0,.49,.52,1.1])for(const nearest of [.07,.41,.92]){
    const f={...base,w2,nearest,radii:.070001};
    assert(geometry(f).exact<0);
    for(const mode of [0,1,2])assert.equal(evaluate({depth:12,mode},f).accepted,false);
  }
});
test('relative-frame bound recovers near-tangent safe cases with fewer calls',()=>{
  const a=evaluate({depth:12,mode:0},base),b=evaluate({depth:12,mode:2},base);
  assert(a.accepted&&b.accepted&&b.calls<a.calls);
});
