'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const adapter=require('./adapters/lift-envelope.cjs');
const task=require('./fixtures/release-yaw.json').tasks[0];
const {batch}=require('./run.cjs');
test('synthetic release yaw boundary plan preserves boundary and rigid geometry',()=>{
 const f=task.training[0];
 const base=adapter.evaluate(task.baseline,f);
 for(const patch of task.candidates){
  const result=adapter.evaluate({...task.baseline,...patch},f);
  assert.ok(result.ok&&result.fixed&&result.rigid<1e-10&&result.gap>=0);
  assert.ok(result.loss<=base.loss);
  assert.ok(result.metrics.every((series,i)=>series.every((values,j)=>values.every((x,k)=>x<=base.metrics[i][j][k]+1e-13))));
 }
});
test('release yaw boundary queue compares separate holdout fixtures deterministically',()=>{
 const report=batch(task,adapter);
 assert.equal(report.trials.length,6);
 assert.equal(report.next,null);
 assert.ok(report.baseTrain.ok&&report.baseHoldout.ok);
});
