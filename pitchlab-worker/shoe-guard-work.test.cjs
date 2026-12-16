'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/shoe-guard-work.cjs');
const fixture=require('./fixtures/shoe-guard-work.json');
const {batch}=require('./run.cjs');
test('only computation count changes when rejected finite-difference trials stop early',()=>{
 const r=batch(fixture,{evaluate});
 assert.equal(r.next,null);
 assert.equal(r.trials.length,2);
 assert.ok(r.baseTrain.rows.some(row=>row.selected!==null));
 assert.ok(r.baseTrain.rows.some(row=>row.decisions.some(ok=>!ok)));
 for(const trial of r.trials){
  assert.equal(trial.eligible,true);
  for(const [candidate,base] of [[trial.training,r.baseTrain],[trial.holdout,r.baseHoldout]]){
   candidate.rows.forEach((row,i)=>{
    const expected=base.rows[i];
    assert.deepEqual(row.decisions,expected.decisions);
    assert.equal(row.best,expected.best);
    assert.equal(row.selected,expected.selected);
    assert.ok(row.loss<=expected.loss);
   });
  }
 }
});
