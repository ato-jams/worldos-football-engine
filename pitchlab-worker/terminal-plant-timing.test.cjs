'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {evaluate} = require('./adapters/terminal-plant-timing.cjs');
const task = require('./queue.json').tasks[0];

test('early support reduces RMS yaw for a feasible fixed-endpoint swing', () => {
  for (const fixture of [...task.training, ...task.holdout]) {
    const baseline = evaluate(task.baseline, fixture);
    const candidate = evaluate(task.candidates[0], fixture);
    assert.ok(baseline.ok && candidate.ok);
    assert.equal(baseline.landing - candidate.landing, 4);
    assert.ok(candidate.loss < baseline.loss);
    assert.ok(candidate.acceleration <= baseline.acceleration);
    assert.deepEqual(candidate, evaluate(task.candidates[0], fixture));
  }
});
test('excessive lead is rejected by the swing acceleration guard', () => {
  assert.equal(evaluate(task.candidates.at(-1), task.training[0]).ok, false);
});
