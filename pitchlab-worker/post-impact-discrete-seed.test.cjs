'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/post-impact-discrete-seed.cjs'),task=require('./fixtures/post-impact-discrete-seed.cjs');
const f={id:'independent-dev',index:4,seed:774212};
test('subtick endpoints and interior strike preserve full ball state and one actual impulse event',()=>{
 for(let j=0;j<5;j++){
  const ep=A.makeEpisode(f,j),before=structuredClone(ep);
  for(let mode=0;mode<=4;mode++){
   const r=A.compare(ep,mode);
   assert.ok(r.ok&&r.ballParity);
   assert.equal(r.bodyEvents,1);assert.ok(r.momentum<1e-10&&r.torque<1e-10&&r.clockError<1e-10);
  }
  assert.deepEqual(ep,before);
 }
});
test('exact boundary sample must use discrete velocity, not instantaneous recoil',()=>{
 const ep=A.makeEpisode(f,2),s=A.seed(ep,0),q=A.seed(ep,4),i=ep.side;
 assert.deepEqual(s.h[i].boot,ep.recoil);
 const expected=ep.frames[2][i].center.map((v,j)=>(v-ep.frames[1][i].center[j])*480);
 assert.ok(Math.hypot(...q.h[i].boot.map((v,j)=>v-expected[j]))<1e-12);
 assert.ok(Math.hypot(...q.h[i].boot.map((v,j)=>v-ep.recoil[j]))>1e-4);
});
test('exact seed preserves next sampled guard verdicts, both-foot linear/angular history and observed landing chronology',()=>{
 const independent=Array.from({length:12},(_,index)=>({id:'dev-'+index,index,seed:994333+2677*index}));
 let fp=0,fr=0,land=0;
 for(const f of independent){
  const a=A.evaluate({mode:0},f),b=A.evaluate({mode:4},f);
  assert.ok(a.ok&&b.ok);fp+=a.falsePass;fr+=a.falseReject;land+=a.landingMismatches;
  assert.equal(b.falsePass+b.falseReject+b.landingMismatches,0);
  for(const k of ['maxBootVelocityError','maxEntryVelocityError','maxEntryAccelError','maxAngleVelocityError','maxAngleAccelError','maxBootAccelError'])assert.ok(b[k]<1e-8,k);
  assert.ok(b.loss<1e-8);
 }
 assert.ok(fp>0&&fr>0&&land>0);
});
test('paired planar transforms of rigid observations preserve the next-guard equivalence',()=>{
 const ep=A.makeEpisode(f,2),raw=A.reference(ep);
 for(const sign of [-1,1]){
  const a=.94,co=Math.cos(a),si=Math.sin(a),r=([x,y,z])=>[co*x-si*sign*y,si*x+co*sign*y,z],p=v=>{const q=r(v);return [q[0]+12,q[1]-8,q[2]];};
  const t=f=>({...f,origin:p(f.origin),center:p(f.center),yaw:Math.atan2(Math.sin(a+sign*f.yaw),Math.cos(a+sign*f.yaw))});
  const transformed={...ep,frames:ep.frames.map(fs=>fs.map(t)),older:ep.older.map(t),recoil:r(ep.recoil)};
  const x=A.compare(transformed,4),y=A.reference(transformed);
  assert.ok(x.ok);assert.equal(x.falsePass+x.falseReject+x.landingMismatch,0);
  assert.ok(x.bootAccelError<1e-8);
  assert.deepEqual(y.events,raw.events);
  for(let k=0;k<3;k++)for(let i=0;i<2;i++)assert.ok(Math.abs(Math.hypot(...y.history[k][i].boot)-Math.hypot(...raw.history[k][i].boot))<1e-8);
 }
});
test('fixed task distinct train/holdout and deterministic evaluation, complete mode is exact independently of label',()=>{
 assert.equal(new Set([...task.training,...task.holdout].map(x=>x.seed)).size,32);
 assert.deepEqual(A.evaluate({mode:4},f),A.evaluate({mode:4},{...f,id:'renamed'}));
 assert.deepEqual(A.evaluate({mode:4},f),A.evaluate({mode:4},f));
});
test('active or archived queue matches this exact fixture task',()=>{
 const q=require('./queue.json');
 const all=[...q.tasks,...q.completedTasks].filter(t=>t.id===task.id);
 assert.equal(all.length,1);assert.deepEqual(all[0],task);
});
