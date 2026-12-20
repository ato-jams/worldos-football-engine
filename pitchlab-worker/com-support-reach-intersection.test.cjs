'use strict';
const assert=require('node:assert/strict'),test=require('node:test');
const a=require('./adapters/com-support-reach-intersection.cjs'),t=require('./fixtures/com-support-reach-intersection.cjs'),queue=require('./queue.json');
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a);
function rng(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function unit(r){const a=2*Math.PI*r();return [Math.cos(a),Math.sin(a)];}
test('triple disjoint even when every pair overlaps, including asymmetric witness beyond equal weights',()=>{
 for(const view of [4,10]){
  const f=a.makeFixture(t.holdout[0],view),ds=a.disks(f);
  for(let i=0;i<3;i++)for(let j=i+1;j<3;j++)assert.ok(norm(sub(ds[i].c,ds[j].c))<ds[i].r+ds[j].r);
  assert.equal(a.certify(f,1).kind,'exact');
  const cert=a.certify(f,2);assert.equal(cert.reason,'triple-weighted-disjoint');assert.equal(a.geometryOracle(f).kind,'empty');
  assert.ok(a.weightedResidual(ds,cert.weights)>0);
  if(view===10)assert.ok(a.weightedResidual(ds,[1/3,1/3,1/3])<0);
 }
});
test('independent actual bounded COM trajectories and terminal support/contact length witnesses never rejected',()=>{
 const r=rng(827919);
 for(let i=0;i<1500;i++){
  const n=2+Math.floor(r()*120),dt=[1/120,1/240,1/480][i%3],A=.01+30*r(),v=mul(unit(r),3*r()),p=mul(unit(r),5*r()),height=.5+.5*r();
  let x=p,w=v;
  for(let k=0;k<n;k++){
   const old=w;w=add(w,mul(unit(r),A*dt*r()));
   assert.ok(norm(sub(w,old))<=A*dt+1e-12);x=add(x,mul(w,dt));
  }
  const os=[...mul(unit(r),.1*r()),.03],oc=[...mul(unit(r),.1*r()),-.02],support=[...add(add(x,os.slice(0,2)),mul(unit(r),.4*r())),.02],contact=[...add(add(x,oc.slice(0,2)),mul(unit(r),.5*r())),.15];
  const Ls=norm(sub([x[0]+os[0],x[1]+os[1],height+os[2]],support))+.001,Lc=norm(sub([x[0]+oc[0],x[1]+oc[1],height+oc[2]],contact))+.002;
  const f={...a.makeFixture(t.holdout[0],0),n,dt,A,p,v,height,os,oc,support,contact,Ls,Lc};
  for(const mode of [1,2])assert.equal(a.certify(f,mode).kind,'exact',JSON.stringify({i,f,x}));
 }
});
test('independent geometry oracle agrees with feasible witness and handles tangent, zero radius, vertical reach and unknown premises',()=>{
 const f=a.makeFixture(t.holdout[0],0);assert.equal(a.geometryOracle(f).kind,'possible');
 for(const view of [5,12]){
  const g=a.makeFixture(t.holdout[0],view);assert.equal(a.geometryOracle(g).kind,'unknown');assert.equal(a.certify(g,2).kind,'exact');
 }
 const g=a.makeFixture(t.holdout[0],6);assert.equal(a.certify(g,2).reason,'vertical-reach');assert.equal(a.geometryOracle(g).kind,'empty');
 const q=a.makeFixture(t.holdout[0],1);
 for(const flag of ['actualState','fixedClock','fixedHorizon','fixedSupport','fixedAnkleTarget','fixedHeight','fixedHipOffsets','sameProxy','semiImplicit','capKnown']){
  const s={...q,[flag]:false};assert.equal(a.certify(s,2).reason,'unknown-premise');assert.equal(a.pipeline(s,2).actualCalls,1);
 }
 for(const x of [{...q,A:NaN},{...q,n:0},{...q,dt:-1},{...q,height:Infinity},{...q,Lc:-.5}]){
  assert.equal(a.certify(x,2).kind,'exact');assert.equal(a.pipeline(x,2).kind,'unknown');
 }
});
test('horizontal rigid transform and reflection preserve all guard classifications',()=>{
 const rot=([x,y])=>[(x-y)/Math.SQRT2,-(x+y)/Math.SQRT2],shift=[1.4,-.8],pos=p=>add(rot(p),shift),p3=p=>[...pos(p.slice(0,2)),p[2]],o3=p=>[...rot(p.slice(0,2)),p[2]];
 for(const f of t.holdout)for(let i=0;i<14;i++){
  const s=a.makeFixture(f,i),q={...s,p:pos(s.p),v:rot(s.v),os:o3(s.os),oc:o3(s.oc),support:p3(s.support),contact:p3(s.contact)};
  assert.equal(a.geometryOracle(s).kind,a.geometryOracle(q).kind);assert.equal(a.exact(s).kind,a.exact(q).kind);
  for(const mode of [1,2])assert.equal(a.certify(s,mode).kind,a.certify(q,mode).kind);
 }
});
test('friction, normal load and support path failures survive full exact validation',()=>{
 for(const f of t.holdout)for(const view of [8,9,11]){
  const s=a.makeFixture(f,view),exact=a.exact(s),trial=a.pipeline(s,2);
  assert.equal(exact.kind,'reject');assert.equal(exact.guard,view===8?'friction':view===9?'load':'support-reach');
  assert.equal(exact.geometry,'possible');assert.equal(trial.actualCalls,1);assert.equal(trial.kind,exact.kind);assert.equal(trial.guard,exact.guard);assert.equal(trial.samples,exact.samples);
 }
});
test('holdout and training exact reference parity; direct geometry contradiction forbidden; extra triple preflight saves calls without overstating path savings',()=>{
 for(const cases of [t.training,t.holdout]){
  const modes=[0,1,2].map(mode=>cases.map(f=>a.evaluate({mode},f)));
  for(const arr of modes)for(const q of arr){assert.equal(q.ok,true);assert.equal(q.falseReject,0);assert.equal(q.falsePass,0);assert.equal(q.mismatches,0);assert.equal(q.contradictedGeometry,0);}
  const total=(arr,k)=>arr.reduce((x,y)=>x+y[k],0);assert.ok(total(modes[2],'exactCalls')<total(modes[1],'exactCalls'));
  assert.equal(total(modes[2],'exactCalls'),total(modes[0],'exactCalls')/2);
  assert.equal(total(modes[2],'exactSamples'),total(modes[0],'exactSamples')); // independent exact geometry already skips rollout
  const rows=modes[2].flatMap(x=>x.rows);for(const kind of ['pass','reject','unknown'])assert.ok(rows.some(r=>r.oracle===kind));
  for(const reason of ['triple-weighted-disjoint','pair-disjoint','vertical-reach','unknown-premise'])assert.ok(rows.some(r=>r.cert.reason===reason));
 }
});
test('deterministic distinct synthetic fixtures, single manifest active or archived once',()=>{
 assert.deepEqual(a.evaluate({mode:2},t.training[0]),a.evaluate({mode:2},t.training[0]));
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.seed)).size,t.training.length+t.holdout.length);
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.id)).size,t.training.length+t.holdout.length);
 const act=queue.tasks.filter(x=>x.id===t.id),done=(queue.completedTasks??[]).filter(x=>x.id===t.id);assert.equal(act.length+done.length,1);assert.deepEqual(act[0]??done[0],t);if(act.length)assert.equal(queue.tasks.length,1);
});
