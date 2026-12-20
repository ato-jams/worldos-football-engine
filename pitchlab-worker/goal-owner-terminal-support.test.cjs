'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/goal-owner-terminal-support.cjs');
const {task,materialize}=require('./fixtures/goal-owner-terminal-support.cjs');
const profile=patch=>({...task.baseline,...patch}),best=profile(task.candidates[4]),all=[...task.training,...task.holdout];

test('archived fixture task remains internally identified',()=>{assert.equal(task.id,'synthetic-goal-owner-terminal-support-transaction');assert.equal(task.adapter,'adapters/goal-owner-terminal-support.cjs');});
test('complete transactional owner profile matches reference for all recipes',()=>{for(const r of all){const x=A.evaluate(best,r);assert.equal(x.loss,0,r.id);assert.ok(x.ok&&x.parity);}});
test('only all five transactional protections reach zero aggregate loss',()=>{
 const sums=[task.baseline,...task.candidates.map(profile)].map(p=>all.reduce((s,r)=>s+A.evaluate(p,r).loss,0));
 assert.equal(sums[5],0,sums);for(let i=0;i<5;i++)assert.ok(sums[i]>0,sums);
});
test('budget unknown and physical rejection leave legacy contact bit exact',()=>{
 for(const i of [1,2,12]){const f=materialize(task.training[i]),before=structuredClone(f.state.contact),x=A.execute(best,f),row=x.rows.at(-1);
  assert.deepEqual(x.state.contact,before);assert.equal(row.changed,false);assert.ok(['unknown-budget','rejected','unknown-capability'].includes(row.status));}
});
test('owner token revision event and leg mismatch never plan or alter contact',()=>{
 for(const i of [3,4,5,6]){const f=materialize(task.training[i]),before=structuredClone(f.state.contact),x=A.execute(best,f);
  assert.equal(x.rows.at(-1).status,'unknown-capability');assert.equal(x.plannerCalls,0);assert.deepEqual(x.state.contact,before);}
});
test('accepted commit changes only the owner collision shoe plus support metadata',()=>{
 const f=materialize(task.training[0]),before=structuredClone(f.state.contact),x=A.execute(best,f),q=f.frames[0].proposals[0];
 assert.equal(x.rows[0].status,'accepted');assert.deepEqual(x.state.contact.ball,before.ball);assert.deepEqual(x.state.contact.event,before.event);assert.deepEqual(x.state.contact.flags,before.flags);
 assert.deepEqual(x.state.contact.shoes.L,before.shoes.L);assert.deepEqual(x.state.contact.shoes.R,{p:q.landing.p,v:q.landing.v});assert.equal(x.state.support.commits,1);
});
test('malicious draft ball and other-shoe mutations cannot escape atomic landing commit',()=>{
 for(const i of [9,10]){const f=materialize(task.training[i]),before=structuredClone(f.state.contact),x=A.execute(best,f),q=f.frames[0].proposals[0];
  assert.equal(x.rows[0].status,'accepted');assert.deepEqual(x.state.contact.ball,before.ball);assert.deepEqual(x.state.contact.shoes.L,before.shoes.L);
  assert.deepEqual(x.state.contact.shoes.R,{p:q.landing.p,v:q.landing.v});}
});
test('owner swap during planning is rechecked and rolls back collision state',()=>{
 const f=materialize(task.training[8]),before=structuredClone(f.state.contact),x=A.execute(best,f);
 assert.equal(x.rows[0].status,'unknown-capability');assert.equal(x.rows[0].reason,'owner-changed');assert.equal(x.state.owner.token,'goal-b');assert.deepEqual(x.state.contact,before);
});
test('accepted proposal is owner-scoped and replay quarantined exactly once',()=>{
 const x=A.execute(best,materialize(task.training[7]));assert.deepEqual(x.rows.map(r=>r.status),['accepted','unknown-capability']);
 assert.equal(x.plannerCalls,1);assert.equal(x.state.support.commits,1);assert.deepEqual(x.consumed,['replay']);
});
test('budget-unknown proposal remains retryable and commits after later credit',()=>{
 const x=A.execute(best,materialize(task.training[14]));assert.deepEqual(x.rows.map(r=>r.status),['unknown-budget','accepted']);
 assert.equal(x.plannerCalls,1);assert.equal(x.state.support.commits,1);assert.deepEqual(x.consumed,['retry']);
});
test('planner exception consumes work but cannot leak draft mutations',()=>{
 const f=materialize(task.training[11]),before=structuredClone(f.state.contact),x=A.execute(best,f);
 assert.equal(x.rows[0].status,'unknown-capability');assert.equal(x.rows[0].reason,'planner-exception');assert.equal(x.budget,1);assert.deepEqual(x.state.contact,before);
});
test('all profiles are deterministic and recipes stay immutable',()=>{for(const r of all)for(const p of [task.baseline,...task.candidates.map(profile)]){const before=JSON.stringify(r),a=A.evaluate(p,r),b=A.evaluate(p,r);assert.deepEqual(a,b);assert.equal(JSON.stringify(r),before);assert.ok(a.ok);}});
test('published result graph is recursively frozen',()=>{const x=A.execute(best,materialize(task.training[0]));for(const v of [x,x.state,x.state.contact,x.rows,x.consumed])assert.ok(Object.isFrozen(v));});
test('matrix is public synthetic candidate evidence only',()=>{assert.equal(task.training.length,16);assert.equal(task.holdout.length,16);assert.equal(task.candidates.length+1,6);assert.match(task.evidence,/No game source/);assert.match(task.evidence,/physical feasibility/);for(const r of all)assert.equal(A.evaluate(best,r).views,5);});
