'use strict';
const assert=require('node:assert/strict'),test=require('node:test');
const a=require('./adapters/angular-braking-distance.cjs'),t=require('./fixtures/angular-braking-distance.cjs'),queue=require('./queue.json');
function rng(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
test('closed form equals independent zero-target integration, including integer ties, zero slew and finite horizons',()=>{
 const r=rng(490358);
 for(let i=0;i<3000;i++){
  const v=8*r(),dt=[1/120,1/240,1/480][i%3],ratio=1+Math.floor(1200*r())+(i%4===0?0:i%4===1?-1e-12:i%4===2?1e-12:r()),alpha=i%9===0?0:v/(ratio*dt),steps=1+Math.floor(r()*4096);
  const expected=a.bruteBraking(v,alpha,dt,steps),got=a.requiredExcursion(v,alpha*dt,dt,steps).distance;
  assert.ok(Math.abs(expected-got)<=2e-9*Math.max(1,Math.abs(expected)),JSON.stringify({i,v,dt,ratio,alpha,steps,expected,got}));
 }
 assert.equal(a.requiredExcursion(0,0,.01,20).distance,0);
 assert.equal(a.requiredExcursion(3,4,.01,10).distance,0);
 assert.ok(Math.abs(a.requiredExcursion(3,0,.01,10).distance-.3)<1e-15);
});
test('arbitrary feasible angular-rate trajectories supply independent non-rejected witnesses',()=>{
 const r=rng(639719);
 for(let i=0;i<1800;i++){
  const steps=1+Math.floor(r()*100),dt=[1/120,1/240,1/480][i%3],alpha=i%13===0?0:r()*120,omega=(2*r()-1)*8,theta=(2*r()-1)*3;
  let v=omega,x=theta,lo=x,hi=x;
  for(let k=0;k<steps;k++){
   const target=(2*r()-1)*12;
   const change=Math.sign(target-v)*Math.min(alpha*dt,Math.abs(target-v));
   const prior=v;v+=change;x+=v*dt;
   assert.ok(Math.abs(v-prior)<=alpha*dt+1e-12);lo=Math.min(lo,x);hi=Math.max(hi,x);
  }
  const f={...a.makeFixture(t.holdout[0],0),theta,omega,alpha,dt,steps,lo:lo-.00001,hi:hi+.00001};
  for(const mode of [1,2])assert.equal(a.certify(f,mode).kind,'exact',JSON.stringify({i,f}));
 }
});
test('continuous stop distance is not a valid discrete braking lower bound',()=>{
 const f={...a.makeFixture(t.holdout[0],6),theta:0,lo:-1,hi:.001,omega:1,dt:.01,alpha:125,steps:50,target:0,targetKind:'constant'};
 assert.equal(a.exact(f).kind,'pass');
 assert.equal(a.continuousComparison(f),'reject');assert.equal(a.certify(f,2).kind,'exact');
 const g={...f,alpha:1,steps:1,hi:.02};
 assert.equal(a.exact(g).kind,'pass');assert.equal(a.certify(g,2).kind,'exact');
});
test('zero angular rate, no slew, uncertainty, missing premises and initial range violation',()=>{
 const f={...a.makeFixture(t.holdout[0],6),theta:0,lo:-1,hi:1,omega:3,dt:.01,alpha:0,steps:10,target:0,targetKind:'constant'};
 assert.equal(a.certify({...f,omega:0},2).kind,'exact');
 assert.equal(a.certify({...f,hi:.1},2).kind,'reject');
 for(const eps of [-1e-12,0,1e-12]){const g={...f,hi:.3+eps};assert.equal(a.certify(g,2).kind,'exact');assert.equal(a.exact(g).kind,'unknown');}
 for(const flag of ['fixedClock','fixedHorizon','sameActualState','slewBoundKnown','semiImplicit','unwrapped','fixedInterval']){
  const q={...f,hi:.1,[flag]:false};assert.equal(a.certify(q,2).reason,'unknown-premise');assert.equal(a.pipeline(q,2).actualCalls,1);
 }
 assert.equal(a.certify({...f,theta:1.1},2).reason,'initial-angle');
 for(const q of [{...f,omega:Infinity},{...f,alpha:NaN},{...f,alpha:-1},{...f,dt:0},{...f,hi:-2},{...f,steps:0}]){
  assert.equal(a.certify(q,2).kind,'exact');assert.equal(a.pipeline(q,2).kind,'unknown');
 }
});
test('reflection of angle and rate, and change of zero angle preserve verdict',()=>{
 for(const s of t.holdout)for(let i=0;i<13;i++){
  const f=a.makeFixture(s,i),g={...f,theta:-f.theta+1.4,lo:-f.hi+1.4,hi:-f.lo+1.4,omega:-f.omega,target:-f.target};
  assert.equal(a.exact(f).kind,a.exact(g).kind);for(const mode of [1,2])assert.equal(a.certify(f,mode).kind,a.certify(g,mode).kind);
 }
});
test('independent train and holdout exact classification unchanged; full braking bound avoids extra calls',()=>{
 for(const cases of [t.training,t.holdout]){
  const sums=[0,1,2].map(mode=>cases.map(f=>a.evaluate({mode},f)));
  for(const arr of sums)for(const v of arr){assert.equal(v.ok,true);assert.equal(v.falseReject,0);assert.equal(v.falsePass,0);assert.equal(v.mismatches,0);}
  const total=(arr,k)=>arr.reduce((x,y)=>x+y[k],0);
  assert.ok(total(sums[2],'exactCalls')<total(sums[1],'exactCalls'));assert.ok(total(sums[2],'exactCalls')<.65*total(sums[0],'exactCalls'));
  assert.ok(total(sums[2],'exactSamples')<.65*total(sums[0],'exactSamples'));
  const rows=sums[2].flatMap(x=>x.rows);
  for(const kind of ['pass','reject','unknown'])assert.ok(rows.some(r=>r.oracle===kind));
  assert.ok(rows.some(r=>r.continuousFalseReject===1));assert.ok(rows.some(r=>r.oracle==='reject'&&r.actualCalls===1));
  for(const reason of ['unavoidable-braking-overshoot','initial-angle','unknown-premise'])assert.ok(rows.some(r=>r.cert.reason===reason));
 }
});
test('deterministic distinct fixture, same one-task manifest active or archived exactly once',()=>{
 assert.deepEqual(a.evaluate({mode:2},t.training[0]),a.evaluate({mode:2},t.training[0]));
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.seed)).size,t.training.length+t.holdout.length);
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.id)).size,t.training.length+t.holdout.length);
 const act=queue.tasks.filter(x=>x.id===t.id),done=(queue.completedTasks??[]).filter(x=>x.id===t.id);
 assert.equal(act.length+done.length,1);assert.deepEqual(act[0]??done[0],t);if(act.length)assert.equal(queue.tasks.length,1);
});
