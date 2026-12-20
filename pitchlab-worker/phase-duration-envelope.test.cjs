'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/phase-duration-envelope.cjs'),S=require('./adapters/variable-load-cop-interval.cjs');
const st=(u,lo,hi=lo)=>({u,lo,hi});
const W=A.counts;
function random(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
test('nonlocal interval squeeze requires duration beyond adjacent and endpoint test',()=>{
 const a=[st(0,0,1),st(.25,.2),st(.5,0,1),st(.75,.8),st(1,0,1)];
 assert.equal(A.loadEnvelope(a,1,W(),1).minimumDuration,0);
 const b=A.loadEnvelope(a,1,W());assert.ok(Math.abs(b.minimumDuration-1.2)<1e-6);assert.deepEqual([b.witness.i,b.witness.j],[1,3]);
 assert.equal(A.loadReach(a,1,1.19,W()).kind,'reject');const q=A.loadReach(a,1,1.21,W());assert.equal(q.kind,'pass');assert.ok(q.violation<1e-10);
});
test('zero slew, boundary equality, invalid input, tiny-rate decline',()=>{
 const a=[st(0,.2),st(.5,.1,.5),st(1,.2)];assert.equal(A.loadReach(a,0,1,W()).kind,'pass');assert.equal(A.loadEnvelope(a,0,W()).zeroRateImpossible,false);
 const b=[st(0,.2),st(.5,.1,.5),st(1,.4)];assert.equal(A.loadReach(b,0,1,W()).kind,'reject');assert.equal(A.loadEnvelope(b,0,W()).zeroRateImpossible,true);
 assert.equal(A.loadReach(b,.2,1,W()).kind,'pass');assert.equal(A.loadReach(b,.2,.999,W()).kind,'reject');
 assert.equal(A.loadEnvelope(b,0,W(),2).minimumDuration,null);assert.equal(A.loadEnvelope(b,Number.MIN_VALUE,W(),2),null);
 assert.equal(A.loadReach([st(0,.8,.1),st(1,.9)],1,1,W()).kind,'unknown');assert.equal(A.loadEnvelope([st(0,.8,.1),st(1,.9)],1,W()),null);
 const q=A.makeFixture({seed:9,index:0,family:0},0);assert.equal(A.search({...q,p1:[NaN,0,0]},3).kind,'unknown');
});
test('all-pairs lower bound matches independent forward reachability at 500 generated phase schedules',()=>{
 const r=random(187331);
 for(let k=0;k<500;k++){
  const count=4+k%13,rate=.03+2*r(),a=Array.from({length:count},(_,j)=>{const l=r()*.9;return st(j/(count-1),l,Math.min(1,l+r()*.4));});
  let T=0;for(let i=0;i<a.length-1;i++)for(let j=i+1;j<a.length;j++)T=Math.max(T,(a[j].lo-a[i].hi)/(rate*(a[j].u-a[i].u)),(a[i].lo-a[j].hi)/(rate*(a[j].u-a[i].u)));
  const t=A.loadEnvelope(a,rate,W()).minimumDuration;
  assert.ok(t<=T+1e-10);assert.ok(T-t<1e-4);
  if(T>1e-4)assert.equal(A.loadReach(a,rate,T-1e-4,W()).kind,'reject');
  const q=A.loadReach(a,rate,T+1e-6,W());assert.equal(q.kind,'pass');assert.ok(q.violation<1e-9);
 }
});
test('fixed rectangular CoP interval agrees with lifted public pressure-mixture oracle',()=>{
 const r=random(83722);for(let i=0;i<72;i++){
  const sep=.35+.25*r(),half=.025+.05*r(),c=(r()-.5)*sep*.67,angle=(r()-.5)*5.8,shift=[4*r(),4*r()];
  const world=([x,y])=>[shift[0]+x*Math.cos(angle)-y*Math.sin(angle),shift[1]+x*Math.sin(angle)+y*Math.cos(angle)];
  const box=x=>[[x-half,-.04],[x+half,-.04],[x+half,.04],[x-half,.04]].map(world);
  const q=S.exact({patches:[box(-sep/2),box(sep/2)],cop:world([c,0]),total:700,previous:.5,slew:20,dt:1,lower:0,upper:1,target:.5,cap:[700,700],fixedPatches:true,coplanar:true,knownCop:true,knownTotalNormal:true,knownPreviousLoad:true,knownSlew:true,knownCaps:true,sameReference:true});
  const a=A.copShareInterval(0,c,half,sep);assert.equal(q.kind,'feasible');assert.ok(Math.abs(q.range[0]-a.lo)<1e-8);assert.ok(Math.abs(q.range[1]-a.hi)<1e-8);
 }
});
test('unknown timing or point premises decline reusable envelope, preserve independent oracle result',()=>{
 const f=A.makeFixture({seed:202,index:1,family:1},7),x=A.search(f,5);assert.equal(x.envelope,null);
 assert.deepEqual(x.rows.map(p=>p.kind),A.search(f,0).rows.map(p=>p.kind));
 const g=A.makeFixture({seed:202,index:1,family:1},9),y=A.search(g,5);assert.equal(y.envelope,null);assert.equal(y.minPVADuration,0);
 const h={...A.makeFixture({seed:202,index:1,family:1},1),ticks:[13,27,58]};assert.equal(A.validClock(h),false);assert.equal(A.search(h,5).envelope,null);
});
test('quintic stationary straight-point guard, timing rounded to actual sample clock',()=>{
 const zero=[0,0,0],f={p0:zero,p1:[.5,0,0],v0:zero,v1:zero,a0:zero,a1:zero,bubble:zero,V:1.25,A:200,dt:1/480,ticks:[320,360,368,384,400,480],intervals:[st(0,.5),st(.5,.5),st(1,.5)],rate:1,fixedNormalizedIntervals:true,fixedClock:true,fixedEndpoints:true,sameMaterialPoint:true};
 const x=A.search(f,0);assert.equal(x.first,360);assert.deepEqual(A.search(f,5).rows.map(p=>p.kind),x.rows.map(p=>p.kind));
});
test('rigid point transform and share swap preserve feasibility and first duration',()=>{
 const rotate=([x,y,z])=>[.6*x+.8*y,.8*x-.6*y,z];const point=x=>rotate(x).map((a,i)=>a+[2,-3,.6][i]);
 for(let view=0;view<12;view++){
  const f=A.makeFixture({seed:9832,index:3,family:1},view),g={...f,p0:point(f.p0),p1:point(f.p1),v0:rotate(f.v0),v1:rotate(f.v1),a0:rotate(f.a0),a1:rotate(f.a1),bubble:rotate(f.bubble),intervals:f.intervals.map(p=>st(p.u,1-p.hi,1-p.lo))};
  // Dynamic fixture uses duration-dependent shift, not mirror equivariant
  // unless the shift direction is transformed, so don't claim parity there.
  if(!f.fixedNormalizedIntervals)continue;
  const a=A.search(f,5),b=A.search(g,5);assert.deepEqual(a.rows.map(p=>p.kind),b.rows.map(p=>p.kind));assert.equal(a.first,b.first);
 }
});
for(const family of [0,1])for(let index=0;index<6;index++)test(`all candidate profiles, family ${family}, index ${index}`,()=>{
 const fixture={seed:37491+index*7919+family*127649,index,family};
 for(let mode=0;mode<=5;mode++){
  const q=A.evaluate({mode},fixture);assert.equal(q.ok,true,JSON.stringify(q.rows.filter(r=>r.mismatch)));assert.equal(q.durations,216);assert.equal(q.falsePass,0);assert.equal(q.falseReject,0);assert.equal(q.mismatches,0);if(mode)assert.ok(q.pvaSamples<=q.referencePvaSamples);
 }
});
