'use strict';
const assert = require('node:assert/strict');
const {test} = require('node:test');
const {simulate} = require('./adapters/terminal-follower.cjs');
const {evaluate} = require('./adapters/terminal-slew.cjs');
const fixture = {samples:241,duration:.67,distance:.43,entrySpeed:1.0,overshoot:.012,lateralArm:.18,transferStart:.55,transferEnd:.90,mu:.67};

test('bounds the positive force rise using the preceding resolved force', () => {
  const trial = simulate({driveCap:3.3, recoveryGain:19, driveSlew:130}, fixture);
  assert.ok(trial.positiveRiseRate <= 75*130 + 1e-7);
  assert.ok(trial.drive <= 75*3.3 + 1e-7);
});
test('reference passes and preserves independent hard guards', () => {
  const a = evaluate({}, fixture);
  assert.equal(a.ok, true);
  assert.deepEqual(a, evaluate({}, fixture));
  assert.throws(() => evaluate({driveSlew:-1}, fixture), RangeError);
});
test('runner accepts numeric baseline and evaluates a complete batch', () => {
  const {batch, validateTask} = require('./run.cjs');
  const task = {
    id: 'terminal-slew-runner-test', adapter: 'adapters/terminal-slew.cjs',
    evidence: 'Generated tests with distinct pace and timebase',
    baseline: {driveSlew:1000}, candidates: [{driveSlew:120}],
    training: [{...fixture, id:'rise-test'}],
    holdout: [{...fixture, id:'rise-test-held', samples:213, duration:.64}],
    batchSize: 1, minImprovement: 5, maxHoldoutRegression: 0,
  };
  validateTask(task);
  const result = batch(task, {evaluate});
  assert.equal(result.trials.length, 1);
  assert.equal(result.next, null);
});
