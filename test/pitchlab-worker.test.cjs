'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {batch,validateTask}=require('../pitchlab-worker/run.cjs');
const fixture=()=>({
 id:'synthetic-verification',evidence:'synthetic fixture; not empirical football motion',adapter:'adapters/synthetic.cjs',
 baseline:{x:0},candidates:[{x:1},{x:2},{x:3}],batchSize:2,
 training:[{id:'t',target:2}],holdout:[{id:'h',target:1}],
 minImprovement:.1,maxHoldoutRegression:0
});
const adapter={evaluate:(p,c)=>({ok:p.x<3,loss:(p.x-c.target)**2})};
test('candidate scoring, hard guards and held-out rejection',()=>{
 const t=fixture();const first=batch(t,adapter);
 assert.equal(first.best.index,1);assert.equal(first.next,2);
 const second=batch(t,adapter,2);assert.equal(second.best,null);assert.equal(second.next,null);
});
test('regression case cannot be hidden by averaged holdout',()=>{
 const t=fixture();t.holdout=[{id:'h1',target:0},{id:'h2',target:3}];
 const r=batch(t,adapter);assert.equal(r.best,null);
});
test('no duplicate training/holdout or invalid cursor',()=>{
 const t=fixture();t.holdout[0].id='t';assert.throws(()=>validateTask(t),/duplicate/);
 assert.throws(()=>batch(fixture(),adapter,3),/cursor/);
});
test('reject nondeterministic measurements and missing evidence',()=>{
 let i=0;assert.throws(()=>batch(fixture(),{evaluate:()=>({ok:true,loss:i++})}),/non-deterministic/);
 const t=fixture();t.evidence='';assert.throws(()=>validateTask(t),/evidence/);
});
