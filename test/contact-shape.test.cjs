'use strict';
const test=require('node:test'), assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/contact-shape.cjs');
const {batch}=require('../pitchlab-worker/run.cjs');
const task=require('../pitchlab-worker/queue.json').tasks[0];
test('five samples conserve linear impulse and terminal velocity, never exceed baseline peak force',()=>{
 for(const f of [...task.training,...task.holdout]) for(const profile of [task.baseline,...task.candidates]){
  const d=evaluate(profile,f);
  assert.equal(d.ok,true); assert.equal(d.frames,5);
  assert.ok(Math.abs(d.impulse-f.impulse)<1e-12);
  assert.ok(Math.abs(d.exitVelocity-f.incoming-f.impulse/f.mass)<1e-12);
  assert.ok(d.peakForce<=.32*f.impulse*480+1e-10);
 }
});
test('negative weights or higher peak are rejected and candidate outcome deterministic',()=>{
 assert.equal(evaluate({end:.2,shoulder:.4},task.training[0]).ok,false);
 assert.equal(evaluate({end:.05,shoulder:.20},task.training[0]).ok,false);
 const a=batch(task,{evaluate}),b=batch(task,{evaluate});assert.deepEqual(a,b);
});
