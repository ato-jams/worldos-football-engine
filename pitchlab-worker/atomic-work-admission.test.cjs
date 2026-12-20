'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/atomic-work-admission.cjs');
const {task,materialize,KINDS}=require('./fixtures/atomic-work-admission.cjs');
const manifest=require('./task.json'),queue=require('./queue.json');
const {hash}=require('./run.cjs'),{validateQueue,archiveTask}=require('./archive-queue.cjs');
const profile=patch=>({...task.baseline,...patch}),best=profile(task.candidates[4]),all=[...task.training,...task.holdout];

function assertManifestState(m,q){
 validateQueue(q);
 // Manifest identity, not the global queue length, is the contract. A
 // different approved task may be active while this one remains archived.
 const active=q.tasks.filter(item=>item.id===m.id);
 const done=(q.completedTasks??[]).filter(item=>item.id===m.id);
 assert.equal(active.length+done.length,1);
 const matching=active[0]??done[0];
 assert.equal(hash(matching),hash(m));assert.deepEqual(matching,m);
}
test('fixture stays archived exactly and manifest matches either active or completed queue task',()=>{
 assert.notDeepEqual(manifest,task);assertManifestState(manifest,queue);
 const completed=queue.completedTasks.filter(item=>item.id===task.id);
 assert.equal(completed.length,1);assert.deepEqual(completed[0],task);
});
test('manifest assertion verifies active and hash-checked archived states and rejects stale or duplicate identities',()=>{
 const before={...queue,tasks:[structuredClone(manifest)],completedTasks:queue.completedTasks.filter(x=>x.id!==manifest.id)};
 assertManifestState(manifest,before);
 const after=archiveTask(before,manifest.id,hash(manifest));
 assert.equal(after.changed,true);assertManifestState(manifest,after.queue);
 assert.equal(archiveTask(after.queue,manifest.id,hash(manifest)).changed,false);
 assert.throws(()=>assertManifestState(manifest,{...before,tasks:[]}));
 assert.throws(()=>assertManifestState(manifest,{...before,tasks:[{...manifest,minImprovement:manifest.minImprovement+1}]}));
 assert.throws(()=>assertManifestState(manifest,{...after.queue,completedTasks:after.queue.completedTasks.map(x=>x.id===manifest.id?{...x,minImprovement:x.minImprovement+1}:x)}));
 assert.throws(()=>assertManifestState(manifest,{...before,completedTasks:[...before.completedTasks,manifest]}));
});
test('manifest identity remains exact with unrelated approved work in active queue',()=>{
 const next={...structuredClone(manifest),id:'unrelated-independent-task'};
 const before={...queue,tasks:[structuredClone(manifest),next],completedTasks:queue.completedTasks.filter(x=>x.id!==manifest.id&&x.id!==next.id)};
 assertManifestState(manifest,before);
 const after=archiveTask(before,manifest.id,hash(manifest));
 assert.equal(after.changed,true);assert.deepEqual(after.queue.tasks,[next]);
 assertManifestState(manifest,after.queue);
 assert.equal(archiveTask(after.queue,manifest.id,hash(manifest)).changed,false);
 assert.throws(()=>assertManifestState(manifest,{...before,tasks:[next]}));
 assert.throws(()=>assertManifestState(manifest,{...after.queue,tasks:[...after.queue.tasks,manifest]}));
 assert.throws(()=>assertManifestState(manifest,{...after.queue,completedTasks:after.queue.completedTasks.map(x=>x.id===manifest.id?{...x,minImprovement:x.minImprovement+1}:x)}));
});
test('full atomic typed executor matches independent reference for all 32 recipes',()=>{
 for(const recipe of all){const x=A.evaluate(best,recipe);assert.equal(x.loss,0,recipe.id);assert.ok(x.ok&&x.parity);}
});
test('only the complete five-part profile reaches zero aggregate loss',()=>{
 const sums=[task.baseline,...task.candidates.map(profile)].map(p=>all.reduce((s,r)=>s+A.evaluate(p,r).loss,0));
 assert.equal(sums[5],0,sums);for(let i=0;i<5;i++)assert.ok(sums[i]>0,sums);
});
test('multi-kind shortfall is atomic: no partial debit and no callback',()=>{
 const f=materialize(task.training[2]),before=structuredClone(f.frames[0].add),x=A.execute(best,f),row=x.rows[0];
 assert.equal(row.results[0].status,'unknown-budget');assert.equal(x.callbackCalls,0);
 assert.equal(x.balances['body-step'],before['body-step']);assert.equal(x.balances['mesh-sample'],before['mesh-sample']);
 assert.equal(x.journal.some(e=>e.type==='debit'),false);
});
test('physical rejection and callback exception retain all precharged work',()=>{
 const rejected=A.execute(best,materialize(task.training[3]));
 assert.equal(rejected.rows[0].results.at(-1).status,'rejected-physical');assert.equal(rejected.balances['strike-solve'],0);
 const thrown=A.execute(best,materialize(task.training[5]));
 assert.equal(thrown.rows[0].results.at(-1).status,'unknown-capability');assert.equal(thrown.balances['pose-sample'],0);
 assert.ok(thrown.journal.findIndex(e=>e.type==='debit')<thrown.journal.findIndex(e=>e.type==='callback'));
});
test('budget unknown is retryable after new credit and then executes once',()=>{
 const x=A.execute(best,materialize(task.training[8]));
 assert.equal(x.rows[0].results.at(-1).status,'unknown-budget');assert.equal(x.rows[1].results.at(-1).status,'admitted');
 assert.equal(x.callbackCalls,1);assert.deepEqual(x.consumed,['retry']);
});
test('executed token replay and same-token reentrancy never execute twice',()=>{
 const replay=A.execute(best,materialize(task.training[7]));
 assert.deepEqual(replay.rows[0].results.map(x=>x.status),['admitted','unknown-capability']);assert.equal(replay.callbackCalls,1);
 const nested=A.execute(best,materialize(task.training[14]));
 assert.equal(nested.callbackCalls,1);assert.equal(nested.rows[0].results.at(-1).status,'admitted');
 assert.equal(nested.balances['ball-step']>0,true);
});
test('successful child debit remains after parent callback throws',()=>{
 const x=A.execute(best,materialize(task.training[10]));
 assert.equal(x.rows[0].results.at(-1).status,'unknown-capability');assert.equal(x.callbackCalls,2);
 assert.equal(x.balances['body-step'],0);assert.equal(x.balances['pose-sample'],0);
});
test('budget, capability and physical witness outcomes stay distinct',()=>{
 assert.equal(A.execute(best,materialize(task.training[1])).rows[0].results.at(-1).status,'unknown-budget');
 assert.equal(A.execute(best,materialize(task.training[4])).rows[0].results.at(-1).status,'unknown-capability');
 assert.equal(A.execute(best,materialize(task.training[3])).rows[0].results.at(-1).status,'rejected-physical');
 assert.equal(A.execute(best,materialize(task.training[15])).callbackCalls,0);
});
test('recipes are immutable and all profiles are deterministic',()=>{
 for(const recipe of all)for(const p of [task.baseline,...task.candidates.map(profile)]){
  const before=JSON.stringify(recipe),a=A.evaluate(p,recipe),b=A.evaluate(p,recipe);assert.deepEqual(a,b);assert.equal(JSON.stringify(recipe),before);assert.ok(a.ok);
 }
});
test('published result graph is recursively frozen and balances are per kind',()=>{
 const x=A.execute(best,materialize(task.training[0]));
 for(const v of [x,x.balances,x.journal,x.consumed,x.rows])assert.ok(Object.isFrozen(v));
 assert.deepEqual(Object.keys(x.balances),KINDS);
});
test('task has 32 fixtures, six profiles, five views and no physical claim',()=>{
 assert.equal(task.training.length,16);assert.equal(task.holdout.length,16);assert.equal(task.candidates.length+1,6);
 assert.match(task.evidence,/No game source/);assert.match(task.evidence,/physical feasibility/);
 for(const recipe of all)assert.equal(A.evaluate(best,recipe).views,5);
});
