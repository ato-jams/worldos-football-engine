'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {evaluate}=require('./adapters/release-velocity.cjs');
const q=require('./fixtures/release-velocity.json').tasks[0];
test('finite analytic velocity check, baseline guards and deterministic candidates',()=>{
 for(const f of [...q.training,...q.holdout]){
  const b=evaluate(q.baseline,f);
  assert.equal(b.ok,true);
  assert.ok(b.loss>0&&Number.isFinite(b.loss));
  for(const c of q.candidates){
   const p={...q.baseline,...c},a=evaluate(p,f);
   assert.deepEqual(a,evaluate(p,f));
   assert.ok(a.loss<b.loss);
   assert.ok(a.floor>=0);
  }
 }
});
