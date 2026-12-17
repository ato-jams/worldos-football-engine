'use strict';
const assert = require('node:assert/strict');
const {test} = require('node:test');
const {evaluate, simulate} = require('./adapters/terminal-follower.cjs');
const fixture = {samples:211,duration:.59,distance:.38,entrySpeed:.96,overshoot:.008,lateralArm:.18,transferStart:.60,transferEnd:.94,mu:.72};
test('synthetic reference deterministic and traction limited',()=>{
  const profile={driveCap:100,recoveryGain:16};
  const a=evaluate(profile,fixture);
  assert.equal(a.ok,true);
  assert.deepEqual(a,evaluate(profile,fixture));
  assert.ok(a.drive<=75*fixture.mu*9.81+1e-7);
});
test('forward cap acts on force, and comparisons retain all guard fields',()=>{
  const a=simulate({driveCap:1.8,recoveryGain:16},fixture);
  assert.ok(a.drive<=75*1.8+1e-7);
  assert.ok(Number.isFinite(a.yawRms)&&Number.isFinite(a.endError));
  assert.throws(()=>evaluate({driveCap:-1,recoveryGain:16},fixture),RangeError);
});
