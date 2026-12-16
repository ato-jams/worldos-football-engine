'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const adapter=require('./adapters/lift-envelope.cjs');
const task=require('./queue.json').tasks[0];
const {batch}=require('./run.cjs');
test('synthetic support-release toe trials protect both boundaries and angular motion',()=>{
 const baseline=adapter.evaluate(task.baseline,task.training[0]);
 const profile={...task.baseline,...task.candidates.find(c=>c.allowYaw===0&&c.amplitude===.0005)};
 const trial=adapter.evaluate(profile,task.training[0]);
 const coupled=adapter.evaluate({...profile,allowYaw:1},task.training[0]);
 assert.ok(baseline.ok&&trial.ok&&trial.fixed);
 assert.deepEqual(trial.metrics[3],baseline.metrics[3]);
 assert.ok(trial.loss<=baseline.loss&&coupled.loss<=baseline.loss);
 assert.ok(coupled.ok&&coupled.fixed&&coupled.rigid<1e-10&&coupled.gap>=0);
 assert.ok(coupled.metrics[3].every((values,i)=>values.every((v,j)=>v<=baseline.metrics[3][i][j]+1e-13)));
});
test('plateau queue completes all candidates with a separate holdout',()=>{
 const result=batch(task,adapter);
 assert.equal(result.trials.length,6);
 assert.equal(result.next,null);
 assert.ok(result.baseTrain.ok&&result.baseHoldout.ok);
});
