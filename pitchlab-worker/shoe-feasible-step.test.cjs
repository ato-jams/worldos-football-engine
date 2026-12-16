'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/shoe-feasible-step.cjs');
const fixture=require('./fixtures/shoe-feasible-step.json');
const {batch}=require('./run.cjs');
test('quadratic step limit and convex minimax retain exact rigid-point guards',()=>{
 const report=batch(fixture,{evaluate});
 assert.equal(report.next,null);
 for(const t of report.trials)for(const [a,b] of [[t.training,report.baseTrain],[t.holdout,report.baseHoldout]]){
  assert.ok(a.ok);
  a.rows.forEach((r,i)=>assert.ok(r.loss<=b.rows[i].loss));
 }
 assert.equal(evaluate({mode:99},fixture.training[0]).ok,false);
});
