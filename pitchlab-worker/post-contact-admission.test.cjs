'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate,processTrace,transform,impulseEvidence,recoveryEvidence,optionProof}=require('./adapters/post-contact-admission.cjs');
const {task,materialize}=require('./fixtures/post-contact-admission.cjs');
const active=require('./queue.json').tasks.find(t=>t.id===task.id);
if(active)assert.deepEqual(active,task);
const clone=x=>structuredClone(x),base={resume:0,cacheSlots:0},candidate={resume:1,cacheSlots:8};
const sample=()=>materialize(task.training[0]);
const result=(f,p=candidate,oracle=false)=>processTrace(p,f,oracle);
const contactFrame=f=>f.frames.find(x=>x.tick===1);
test('physical P08 impulse evidence is checked rather than a planned contact',()=>{
 const f=sample(),e=contactFrame(f).events[0];assert.ok(impulseEvidence(e));
 for(const v of [{...e,impulse:[0,0]},{...e,ballAfter:e.ballBefore},{...e,ballBefore:e.footBefore},
  {...e,ballPos:e.footPos},{...e,mu:0}])assert.equal(impulseEvidence(v),false);
 const no=sample();for(const s of no.frames)s.events=[];
 const trace=result(no);assert.equal(trace.contactCount,0);
 assert.ok(trace.rows.every(r=>r.P09==='not-entered'&&r.P10==='not-entered'));
});
test('P08 duplicate actual evidence is consumed once; conflicting or multiple fresh events fail closed',()=>{
 const f=sample(),e=contactFrame(f).events[0];assert.equal(result(f).contactCount,1);
 for(const events of [[e,{...e,mass:.8}],[e,{...e,id:'other-simultaneous'}],[{...e,tick:2}],[{...e,tick:0}]]){
  const x=sample();contactFrame(x).events=clone(events);for(const f of x.frames)if(f.tick!==1)f.events=[];
  const t=result(x);assert.equal(t.contactCount,0);assert.equal(t.rows[1].P08,'unknown-evidence');
  assert.ok(t.rows.every(r=>r.P10==='not-entered'));
 }
});
test('P09 is actual later support evidence, not a forthcoming support plan',()=>{
 const f=sample();assert.equal(result(f).rows[1].P09,'not-entered');
 for(const s of f.frames.filter(s=>s.tick>1))s.support.feet[0].N=-1;
 const t=result(f);
 assert.ok(t.rows.filter(r=>r.tick>1).every(r=>r.P09==='support-witness'&&r.P10==='not-entered'));
 const s=sample().frames[2].support;assert.equal(recoveryEvidence(s).status,'recovered');
 assert.equal(recoveryEvidence({...s,complete:false}).status,'unknown-support');
 assert.equal(recoveryEvidence({...s,ballPos:s.feet[0].pos}).status,'ball-not-separated');
});
test('complete distinct rejections, intrinsic uncertainty and finite-budget unknown remain separate',()=>{
 const f=sample(),set=(v)=>{for(const s of f.frames){s.budget=1;s.options=s.options.map((o,j)=>({...o,...v(s,o,j)}));}};
 set((s,o,j)=>({velocity:[5,0],duration:.12+j*.001}));
 const early=result(f,base),full=result(f,base,true);
 assert.equal(early.rows[2].P10,'unknown-budget');assert.equal(full.rows[2].P10,'rejected');
 assert.ok(full.rows[2].proofs.every(x=>x.verdict==='witness-rejected'));assert.equal(full.rows[2].proofs.length,f.frames[2].options.length);
 const unknown=sample();
 for(const s of unknown.frames){const o=s.options[0];s.options=[{...o,pressure:s.support.com,foot:s.support.feet[0].pos,velocity:[s.goal.maxSpeed,0],speedError:.02,duration:.1,error:.004}];}
 const r=result(unknown);
 assert.equal(r.rows[2].P10,'unknown-intrinsic');assert.equal(r.rows[2].cursor,1);
});
test('strict checkpoint identity invalidates old proofs even without a revision-label change',()=>{
 const f=sample();for(const s of f.frames)s.budget=1;
 // Change only raw goal; revision stays equal. Keep later snapshot to trigger reset.
 f.frames[4].goal.maxDuration=.055;
 const t=result(f);
 assert.ok(t.rows[3].priorCursor>0);
 assert.equal(t.rows[4].keyChanged,true);assert.equal(t.rows[4].priorCursor,0);
 assert.equal(t.rows[5].keyChanged,true);assert.equal(t.rows[5].priorCursor,0);
 f.frames[6].expiry=5;
 const e=result(f);assert.equal(e.rows[6].P10,'unknown-expired');assert.equal(e.rows[6].priorCursor,0);
});
test('all profiles preserve full-reference outcomes, mirror/order parity, input immutability and finite budgets',()=>{
 for(const f of [...task.training,...task.holdout]){
  const evidence=JSON.stringify(f);
  for(const p of [base,...task.candidates]){
   const a=evaluate(p,f),b=evaluate(p,f);assert.ok(a.ok,f.id+JSON.stringify(p));assert.deepEqual(a,b);
   assert.ok(a.orderParity&&a.mirrorParity);
   assert.ok(a.rows.every(r=>r.proofCalls<=r.budget&&r.cacheEntries<=p.cacheSlots));
  }
  assert.equal(JSON.stringify(f),evidence);
 }
});
test('candidate reduces repeated finite-budget uncertainty without claiming impossible actions',()=>{
 const b=task.training.map(f=>evaluate(base,f)),c=task.training.map(f=>evaluate(candidate,f));
 assert.ok(c.reduce((s,r)=>s+r.unresolved,0)<b.reduce((s,r)=>s+r.unresolved,0));
 assert.ok(c.reduce((s,r)=>s+r.proofCalls,0)<b.reduce((s,r)=>s+r.proofCalls,0));
 for(const f of task.holdout)assert.ok(evaluate(candidate,f).loss<=evaluate(base,f).loss);
});

test('partial observations and micro-load on airborne foot fail closed without throwing',()=>{
 const f=sample(),s=f.frames[2].support;
 const air={...s,feet:s.feet.map((x,i)=>i===0?{...x,z:.2,N:.5,shear:[0,0]}:{...x,N:s.mass*9.81-.5})};
 assert.equal(recoveryEvidence(air).status,'support-witness');
 for(const frame of f.frames.filter(r=>r.tick>1))frame.options=[{id:'missing',pressure:null,foot:null,velocity:null}];
 const before=JSON.stringify(f),q=evaluate(candidate,f);
 assert.ok(q.ok);assert.ok(q.rows.filter(r=>r.tick>1).every(r=>r.P10==='unknown-intrinsic'));
 assert.equal(JSON.stringify(f),before);
 const missing=sample();for(const x of missing.frames.filter(r=>r.tick>1))x.support.feet[0]=null;
 const m=evaluate(candidate,missing);assert.ok(m.ok);
 assert.ok(m.rows.filter(r=>r.tick>1).every(r=>r.P09==='unknown-support'&&r.P10==='not-entered'));
});

test('malformed support shape and combined support/ball violations preserve fail-closed mirror/order classification',()=>{
 const malformed=sample();
 for(const frame of malformed.frames.filter(x=>x.tick>1))frame.support.feet={};
 const result=evaluate(candidate,malformed);assert.ok(result.ok);
 assert.ok(result.rows.filter(r=>r.tick>1).every(r=>r.P09==='unknown-support'));
 const f=sample();
 for(const frame of f.frames.filter(x=>x.tick>1)){
  frame.support.feet.find(x=>x.id==='left').N=-1;
  frame.support.ballPos=frame.support.feet.find(x=>x.id==='right').pos.slice();
 }
 const paired=evaluate(candidate,f);assert.ok(paired.ok&&paired.orderParity&&paired.mirrorParity);
 assert.ok(paired.rows.filter(r=>r.tick>1).every(r=>r.P09==='support-witness'&&r.P10==='not-entered'));
 for(const frame of f.frames.filter(x=>x.tick>1))frame.support.feet.find(x=>x.id==='right').slip=null;
 const incomplete=evaluate(candidate,f);assert.ok(incomplete.ok&&incomplete.orderParity&&incomplete.mirrorParity);
 assert.ok(incomplete.rows.filter(r=>r.tick>1).every(r=>r.P09==='unknown-support'&&r.P10==='not-entered'));
});
