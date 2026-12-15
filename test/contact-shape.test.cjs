'use strict';
const test=require('node:test'), assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/contact-shape.cjs');
const {batch}=require('../pitchlab-worker/run.cjs');
const task={
  "id": "zigzag-normal-contact-shape-v073",
  "evidence": "Artificial 1-D normal contact approximation; PitchLab v0.73 five external ticks at 480 Hz, weights 0.09/0.25/0.32/0.25/0.09. Not an empirical dataset and does not reproduce tangential spin, boot geometry, or full swing. Source integration must independently verify any candidate.",
  "adapter": "adapters/contact-shape.cjs",
  "baseline": {
    "end": 0.09,
    "shoulder": 0.25
  },
  "training": [
    {
      "id": "gentle",
      "impulse": 0.2,
      "mass": 0.43,
      "stiffness": 85000,
      "incoming": 0.1
    },
    {
      "id": "standard",
      "impulse": 0.45,
      "mass": 0.43,
      "stiffness": 85000,
      "incoming": -0.2
    },
    {
      "id": "strong",
      "impulse": 0.6,
      "mass": 0.43,
      "stiffness": 85000,
      "incoming": 0.5
    }
  ],
  "holdout": [
    {
      "id": "softer",
      "impulse": 0.35,
      "mass": 0.45,
      "stiffness": 65000,
      "incoming": 0.3
    },
    {
      "id": "stiffer",
      "impulse": 0.55,
      "mass": 0.41,
      "stiffness": 110000,
      "incoming": -0.5
    }
  ],
  "candidates": [
    {
      "end": 0.1,
      "shoulder": 0.24
    },
    {
      "end": 0.12,
      "shoulder": 0.23
    },
    {
      "end": 0.14,
      "shoulder": 0.22
    },
    {
      "end": 0.16,
      "shoulder": 0.21
    },
    {
      "end": 0.18,
      "shoulder": 0.2
    },
    {
      "end": 0.08,
      "shoulder": 0.26
    }
  ],
  "batchSize": 6,
  "minImprovement": 0.01,
  "maxHoldoutRegression": 0
};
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
