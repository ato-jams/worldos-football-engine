'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const adapter=require('./adapters/lift-envelope.cjs');
const task=require('./queue.json').tasks[0];
const {batch}=require('./run.cjs');
test('synthetic support-release toe trials preserve rigid geometry and fixed yaw',()=>{
 const baseline=adapter.evaluate(task.baseline,task.training[0]);
 const trial=adapter.evaluate({...task.baseline,...task.candidates.at(-1)},task.training[0]);
 assert.ok(baseline.ok&&trial.ok&&trial.fixed);
 assert.deepEqual(trial.metrics[3],baseline.metrics[3]);
 assert.ok(trial.loss<=baseline.loss);
});
test('plateau queue completes all candidates with a separate holdout',()=>{
 const result=batch(task,adapter);
 assert.equal(result.trials.length,6);
 assert.equal(result.next,null);
 assert.ok(result.baseTrain.ok&&result.baseHoldout.ok);
});
