'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const path=require('node:path');
const {batch,validateTask,prepareBatch,finishBatch,evaluateTrial,evaluateRange,parallelBatch,partition,defaultWorkers,hash}=require('./run.cjs');
const {createPlan,verifyPlan,aggregate,readShards}=require('./dispatch.cjs');
const adapterPath=path.join(__dirname,'test-fixtures/parallel-adapter.cjs'),adapter=require(adapterPath);
const task=()=>({id:'scheduler-ci',evidence:'Synthetic arithmetic scheduler fixture (not physics evidence)',adapter:'adapters/fixture.cjs',baseline:{x:0,y:2},training:[{id:'train-a',target:8},{id:'train-b',target:6}],holdout:[{id:'hold-b',target:5},{id:'hold-a',target:6}],candidates:Array.from({length:14},(_,i)=>({x:i+1})),batchSize:9,minImprovement:0.1,maxHoldoutRegression:0});
const src='a'.repeat(40);
function matrixFixture(){
 const t=task();t.matrixShards=4;
 const p=createPlan(t,adapter,0,0,src),q={schema:1,tasks:[t]},digest=hash(p);
 const rows=p.ranges.map((range,shard)=>({sourceCommit:src,planHash:digest,range,shard,trials:Array.from({length:range.end-range.start},(_,i)=>evaluateTrial(t,adapter,range.start+i))}));
 return {t,p,q,digest,rows};
}
test('serial and 1/2/4 worker outputs match exactly at first and final partial batch',async()=>{
 const t=task();
 for(const start of [0,9])for(const workers of [1,2,4]){
  const actual=await parallelBatch(t,adapterPath,start,{workers});
  assert.deepEqual(actual.result,batch(t,adapter,start));assert.equal(actual.execution.workers,Math.min(workers,t.candidates.length-start));
 }
});
test('parent evaluates baseline exactly once (two measurements per fixture), independent of number of trials',()=>{
 const t=task();let baselineCalls=0;
 const wrapped={evaluate:(p,c)=>{if(p.x===0)baselineCalls++;return adapter.evaluate(p,c);}};
 const result=batch(t,wrapped);
 assert.equal(baselineCalls,(t.training.length+t.holdout.length)*2);
 assert.equal(result.trials.length,9);
});
test('matrix shuffled completion preserves exact serial report, including tie break and cursor',()=>{
 const {t,p,q,digest,rows}=matrixFixture();
 assert.deepEqual(aggregate(p,q,src,digest,rows.reverse()),batch(t,adapter));
 assert.deepEqual(partition(0,9,4),[{start:0,end:2},{start:2,end:4},{start:4,end:6},{start:6,end:9}]);
 for(let n=1;n<=25;n++)for(let k=1;k<=8;k++){
  const indices=partition(5,5+n,k).flatMap(r=>Array.from({length:r.end-r.start},(_,i)=>r.start+i));
  assert.deepEqual(indices,Array.from({length:n},(_,i)=>i+5));
 }
});
test('matrix rejects duplicate/missing/spoofed shard and mismatched pinned source or manifest',()=>{
 const {p,q,digest,rows}=matrixFixture();
 assert.throws(()=>aggregate(p,q,src,digest,rows.slice(1)),/missing/);
 assert.throws(()=>aggregate(p,q,src,digest,[rows[1],...rows.slice(1)]),/identity/);
 assert.throws(()=>aggregate(p,q,'b'.repeat(40),digest,rows),/identity/);
 assert.throws(()=>aggregate(p,q,src,'b'.repeat(64),rows),/identity/);
 const r=structuredClone(rows);r[1].trials[0].index=0;
 assert.throws(()=>aggregate(p,q,src,digest,r),/coverage/);
 const t=structuredClone(q);t.tasks[0].baseline.x=-1;
 assert.throws(()=>verifyPlan(p,t,src,digest),/prepared/);
});
test('parent rejects malformed result, spoofed loss/profile/case, missing or duplicate index and nonfinite measured fields',()=>{
 const t=task(),p=prepareBatch(t,adapter),rows=Array.from({length:9},(_,i)=>evaluateTrial(t,adapter,i));
 for(const mutate of [
  r=>r.pop(),
  r=>{r[2]=r[1];},
  r=>{r[2].profile.x=99;},
  r=>{r[2].training.rows[0].id='other';},
  r=>{r[2].training.loss=0;},
  r=>{r[2].training.rows[0].measurements.value=Infinity;},
 ]){
  const raw=structuredClone(rows);mutate(raw);assert.throws(()=>finishBatch(t,p,raw));
 }
 assert.deepEqual(finishBatch(t,p,rows.reverse()),batch(t,adapter));
});
test('worker crash or timeout fails closed, never returns partial result',async()=>{
 const t=task();t.training[0].throwOn=4;
 await assert.rejects(parallelBatch(t,adapterPath,0,{workers:3}),/injected adapter failure/);
 await assert.rejects(evaluateRange(task(),adapterPath,{start:0,end:8},{workers:2,timeoutMs:1}),/timeout|exited/);
});
test('non-deterministic mutable result and nonfinite nested measurement rejected',()=>{
 let n=0;const shared={ok:true,loss:0};
 assert.throws(()=>batch(task(),{evaluate:()=>{shared.loss=++n;return shared;}}),/non-deterministic/);
 assert.throws(()=>batch(task(),{evaluate:()=>({ok:true,loss:0,detail:[NaN]})}),/invalid measurement/);
 assert.throws(()=>batch(task(),{evaluate:()=>({id:'forged',ok:true,loss:0})}),/invalid measurement/);
});
test('effective candidate duplicates/no-change rejected despite different raw patches',()=>{
 const t=task();t.candidates=[{x:1},{y:2,x:1}];assert.throws(()=>validateTask(t),/duplicate/);
 t.candidates=[{y:2}];assert.throws(()=>validateTask(t),/does not change/);
});
test('hard guards and per-fixture holdout remain binding on all successful workers',async()=>{
 const t=task();t.holdout[0].target=1;t.holdout[1].target=8;t.training[0].rejectOn=1;
 const r=(await parallelBatch(t,adapterPath,0,{workers:3})).result;
 assert.equal(r.trials[0].training.ok,false);assert.equal(r.trials[0].eligible,false);
 assert.ok(r.trials.some(x=>x.heldDelta<=0&&x.holdout.rows[0].loss>r.baseHoldout.rows[0].loss&&!x.eligible));
 t.training[0].rejectOn=0;await assert.rejects(parallelBatch(t,adapterPath,0,{workers:3}),/baseline violates/);
});
test('lightweight default stays serial; bounded opt-in and measured heavier batch use cores',()=>{
 assert.equal(defaultWorkers(25,0,''),1);assert.equal(defaultWorkers(3,100,''),1);
 assert.ok(defaultWorkers(25,100,'')>=1&&defaultWorkers(25,100,'')<=4);
 assert.equal(defaultWorkers(2,0,'8'),2);assert.throws(()=>defaultWorkers(5,100,'9'));
});

test('artifact directory identity rejects missing, duplicate and misplaced filenames',()=>{
 const fs=require('node:fs'),os=require('node:os'),dir=fs.mkdtempSync(path.join(os.tmpdir(),'pitchlab-shard-test-'));
 try{
  for(let i=0;i<2;i++){const d=path.join(dir,'artifact-'+i);fs.mkdirSync(d);fs.writeFileSync(path.join(d,'shard-'+i+'.json'),JSON.stringify({i}));}
  assert.deepEqual(readShards(dir,'artifact-',2),[{i:0},{i:1}]);
  fs.writeFileSync(path.join(dir,'artifact-0','shard-1.json'),'{}');
  assert.throws(()=>readShards(dir,'artifact-',2),/within artifact/);
 }finally{fs.rmSync(dir,{recursive:true,force:true});}
});
test('approved adapters preserve results across serial, reordered and isolated evaluation smoke fixtures',async()=>{
 const queue=require('./queue.json');
 for(const original of queue.tasks){
  const t={...original,training:original.training.slice(0,1),holdout:original.holdout.slice(0,1),candidates:original.candidates.length===1?original.candidates:[original.candidates[0],original.candidates.at(-1)],batchSize:Math.min(2,original.candidates.length)};
  const file=path.join(__dirname,t.adapter),a=require(file);
  const serial=batch(t,a),parallel=(await parallelBatch(t,file,0,{workers:Math.min(2,t.candidates.length)})).result;
  assert.deepEqual(serial,parallel,t.id);
  const reversed=batch({...t,candidates:t.candidates.slice().reverse()},a);
  assert.deepEqual(serial.trials.map(x=>[x.profile,x.training,x.holdout]),reversed.trials.reverse().map(x=>[x.profile,x.training,x.holdout]),t.id);
 }
});
