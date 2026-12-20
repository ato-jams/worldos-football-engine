'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/fixed-normal-floor-impulse.cjs');
const task=require('./fixtures/fixed-normal-floor-impulse.json');
const rot=(a,h)=>[a[0]*Math.cos(h)-a[1]*Math.sin(h),a[0]*Math.sin(h)+a[1]*Math.cos(h),a[2]];
const mag=a=>Math.hypot(...a),sub=(a,b)=>a.map((v,i)=>v-b[i]);
test('both fixed solver profiles agree with independent root and finite impulse guards',()=>{
 for(const [key,n,unknown] of [['training',512,128],['holdout',384,96]]){
  let u=0,work0=0,work1=0,active=0,accepted=0,rejected=0;
  assert.equal(task[key].length,n);
  for(const f of task[key]){
   const base=A.evaluate({mode:0},f),cand=A.evaluate({mode:1},f);
   assert.equal(base.ok,true,f.id);assert.equal(cand.ok,true,f.id);assert.deepEqual(A.evaluate({mode:1},f),cand);
   assert.equal(base.scope,cand.scope);assert.equal(cand.falseAccept+cand.falseReject,0);
   assert.equal(base.admissible,cand.admissible);assert.ok(cand.calls<=base.calls,f.id);
   if(cand.scope==='unknown'){u++;assert.equal(cand.admissible,null);assert.equal(cand.calls,0);continue;}
   work0+=base.calls;work1+=cand.calls;active+=Number(cand.groundJ>0);
   if(cand.admissible)accepted++;else rejected++;
  }
  assert.equal(u,unknown);assert.ok(active>0&&accepted>0&&rejected>0);assert.ok(work1<work0*0.25);
 }
});
test('shared vertical-axis rotation of actual complete contact state preserves floor root/impulse',()=>{
 const d=task.training.filter(f=>f.regime==='resting-floor');
 for(const f of d){
  const x=A.setup(f),q=A.solve(x,1),h=1.93;
  const y={...x,n:rot(x.n,h),r:rot(x.r,h),bodyV:rot(x.bodyV,h),ball:{...x.ball,p:rot(x.ball.p,h),v:rot(x.ball.v,h),w:rot(x.ball.w,h)}};
  const r=A.solve(y,1);
  assert.ok(Math.abs(q.G-r.G)<1e-9,f.id);assert.ok(mag(sub(rot(q.J,h),r.J))<1e-9,f.id);
 }
});
test('unknown floor impact and generalized multi-contact have no physical verdict',()=>{
 for(const regime of ['descending-floor-collision','articulated-multiple']){
  const a=A.evaluate({mode:1},{...task.training[0],regime});
  assert.equal(a.admissible,null);assert.equal(a.scope,'unknown');assert.equal(a.loss,0);
 }
});
test('queue profile is finite and not repeated',()=>{
 assert.deepEqual(task.baseline,{mode:0});assert.deepEqual(task.candidates,[{mode:1}]);const ids=[...task.training,...task.holdout].map(f=>f.id);assert.equal(new Set(ids).size,ids.length);
 assert.throws(()=>A.evaluate({mode:2},task.training[0]),/invalid/);
});
