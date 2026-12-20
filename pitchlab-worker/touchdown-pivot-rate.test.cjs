'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/touchdown-pivot-rate.cjs'),task=require('./fixtures/touchdown-pivot-rate.cjs');
const dev={id:'dev-independent',seed:223883,index:5};
test('same-side and across-flat pivot match independent anchor geometry and hold the floor',()=>{
 for(const start of [-.13,0,.13])for(const end of [-.21,0,.21]){
  const heel=.065,toe=.145,yaw=1.2,p=[.6,-.42,-(start>=0?-heel:toe)*Math.sin(start)];
  const s={p,yaw,pitch:start},pts=[[.05,.01,.06],[-heel,0,0],[toe,0,0]],f={landing:s,heel,toe,points:pts};
  const q=A.pivotStep(s,end,heel,toe),ref=A.oracle(f,end);
  for(let i=0;i<pts.length;i++)assert.ok(Math.hypot(...A.point(q,pts[i]).map((v,j)=>v-ref.samples[i][j]))<1e-12);
  // Both endpoint floor heights and the fixed chosen anchor are explicit.
  assert.ok(Math.abs(Math.min(A.point(q,pts[1])[2],A.point(q,pts[2])[2]))<1e-12);
 }
});
test('landing rate comes from two consecutive actual samples; stale or missing sample is unknown',()=>{
 const f=A.makeFixture(dev,1);
 assert.ok(Math.abs(A.selectRate(f,2).rate-(f.landing.pitch-f.previous.pitch)*480)<1e-12);
 assert.notEqual(A.selectRate(f,0).rate,A.selectRate(f,2).rate);
 assert.equal(A.selectRate({...f,previous:{...f.previous,tick:f.previous.tick-1}},2).kind,'unknown-history');
 assert.equal(A.selectRate({...f,previous:{...f.previous,owner:'old'}},2).kind,'unknown-history');
 assert.equal(A.selectRate({...f,previous:{...f.previous,leg:'wrong'}},2).kind,'unknown-history');
 assert.equal(A.selectRate({...f,previous:{...f.previous,airborne:false}},2).kind,'unknown-history');
 assert.equal(A.selectRate({...f,previous:null},2).kind,'unknown-history');
 const x=A.compare({...f,previous:null},2);assert.equal(x.unknown,true);assert.equal(Object.hasOwn(x,'predicted'),false);
});
test('actual landing history matches all independent guard classes; zero reset is not sufficient',()=>{
 let fp=0,fr=0,nz=0,boundary=0,pass=0,reject=0,cross=0;
 for(let index=0;index<16;index++){
  const f={id:'dev-'+index,index,seed:760441+index*5813},old=A.evaluate({mode:0},f),reset=A.evaluate({mode:1},f),exact=A.evaluate({mode:2},f);
  assert.ok(old.ok&&reset.ok&&exact.ok);fp+=old.falsePass;fr+=old.falseReject;nz+=reset.falsePass+reset.falseReject;
  assert.equal(exact.falsePass+exact.falseReject+exact.boundaryMismatch,0);
  assert.ok(exact.maxAccelError<1e-8&&exact.maxAnchorDrift<1e-10&&exact.maxRigidity<1e-10&&exact.maxPivotResidual<1e-10);
  for(const x of exact.measurements){if(x.reference==='unknown-boundary')boundary++;if(x.reference==='pass')pass++;if(x.reference==='reject')reject++;if(x.crossing)cross++;}
 }
 assert.ok(fp>0&&fr>0&&nz>0&&boundary>0&&pass>0&&reject>0&&cross>0);
});
test('paired reflection, rotated/transposed planes preserve acceleration norm and classification',()=>{
 const f=A.makeFixture(dev,2),before=A.compare(f,2);
 for(const sign of [-1,1]){
  const a=.64,c=Math.cos(a),s=Math.sin(a),xf=([x,y,z])=>[c*x-s*sign*y+3.7,s*x+c*sign*y-2.4,z];
  const pose=s=>({...s,p:xf(s.p),yaw:a+sign*s.yaw}),t={...f,landing:pose(f.landing),previous:pose(f.previous),points:f.points.map(([x,y,z])=>[x,sign*y,z])};
  const q=A.compare(t,2);
  assert.ok(q.ok);assert.equal(q.reference,before.reference);assert.equal(q.predicted,before.predicted);assert.ok(Math.abs(q.refAccel-before.refAccel)<1e-7);
 }
});
test('worker recipes deterministic and distinct; active or archived manifest exact',()=>{
 assert.equal(new Set([...task.training,...task.holdout].map(f=>f.seed)).size,32);
 assert.deepEqual(A.evaluate({mode:2},dev),A.evaluate({mode:2},dev));
 const q=require('./queue.json'),all=[...q.tasks,...q.completedTasks].filter(t=>t.id===task.id);
 assert.equal(all.length,1);assert.deepEqual(all[0],task);
});
