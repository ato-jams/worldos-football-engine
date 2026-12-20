'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/c2-release-prefix-bound.cjs'),task=require('./fixtures/c2-release-prefix-bound.json');
const {EPS,CLEAR,ACC}=A.constants;
test('Hermite quintic exactly matches six position/velocity/acceleration endpoints',()=>{
 for(let i=0;i<64;i++){
  const p0=(i-32)/100,v0=(i-32)/25,a0=17-i*.4,p1=.008+i*.001,v1=i*.004,a1=i*.15,T=.015+i*.004;
  const b=A.pvaBernstein(p0,v0,a0,p1,v1,a1,T),v=A.derivative(b,T),a=A.derivative(v,T);
  assert.ok(Math.abs(b[0]-p0)<1e-14&&Math.abs(b[5]-p1)<1e-14);
  assert.ok(Math.abs(v[0]-v0)<1e-12&&Math.abs(v[4]-v1)<1e-12);
  assert.ok(Math.abs(a[0]-a0)<1e-9&&Math.abs(a[3]-a1)<1e-9);
 }
});
test('necessary witness is strict on clearance and braking threshold; opening is not rejected',()=>{
 const v=-.1,g=CLEAR+v*v/(2*ACC),f={scope:true,g,v,a:0,hz:480};
 assert.equal(A.necessaryReason(f),null);
 assert.equal(A.necessaryReason({...f,g:g-.5*EPS}),null);
 assert.equal(A.necessaryReason({...f,g:g-10*EPS}),'cannot-brake-before-clearance');
 assert.equal(A.necessaryReason({...f,g:CLEAR,v:.1}),null);
 assert.equal(A.necessaryReason({...f,g:CLEAR-10*EPS,v:.1}),'initial-guard');
 assert.equal(A.search({...f,scope:false},1).state,'unknown');
 assert.equal(A.search({...f,g:NaN},1).state,'unknown');
});
test('independent exact polynomial extrema guard and first accepted prefix parity; all held-out profiles nonregressing',()=>{
 for(const nm of ['training','holdout']){
  let base=0,next=0,found=0,brakes=0,unsupported=0;
  for(const f of task[nm]){
   const b=A.evaluate({mode:0},f),c=A.evaluate({mode:1},f);
   assert.ok(b.ok&&c.ok,JSON.stringify({f,b,c}));
   assert.deepEqual(c,A.evaluate({mode:1},f));
   assert.ok(c.candidates<=b.candidates);assert.deepEqual(c.pick,b.pick);
   assert.equal(c.falseAccept+c.falseReject+c.mismatch,0);
   if(c.state==='found'){found++;assert.ok(c.oracleResidual<=1e-8);}
   if(c.reason==='cannot-brake-before-clearance'){brakes++;assert.equal(c.candidates,0);}
   if(f.scenario==='ill-domain'){unsupported++;assert.equal(c.state,'unknown');assert.equal(c.candidates,0);}
   base+=b.candidates;next+=c.candidates;
  }
  assert.ok(found>0&&brakes>0&&unsupported>0&&next<base*.7);
 }
});
test('manifest is one distinct bounded candidate and disjoint fixture IDs/seeds',()=>{
 assert.equal(task.training.length,520);assert.equal(task.holdout.length,390);
 assert.equal(new Set([...task.training,...task.holdout].map(c=>c.id)).size,910);
 assert.equal(new Set([...task.training,...task.holdout].map(c=>c.seed)).size,910);
 assert.deepEqual(task.baseline,{mode:0});assert.deepEqual(task.candidates,[{mode:1}]);
});
