'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/shoe-projection.cjs');
const fixture=require('./fixtures/shoe-projection.json');
const {batch}=require('./run.cjs');
test('synthetic projected shoe trajectory preserves discrete guards and is deterministic',()=>{
 for(const sample of [...fixture.training,...fixture.holdout]){
  const before=evaluate(fixture.baseline,sample);
  assert.equal(before.ok,true);
  for(const p of fixture.candidates){
   const after=evaluate(p,sample);
   assert.equal(after.ok,true);assert.ok(after.loss<=before.loss);
   assert.deepEqual(after,evaluate(p,sample));
  }
 }
});
test('shoe projection has independent holdout and finite bounded candidate comparisons',()=>{
 const result=batch(fixture,{evaluate},0);
 assert.equal(result.trials.length,6);
 assert.equal(result.next,null);
 assert.ok(result.trials.every(t=>t.training.ok&&t.holdout.ok));
});
