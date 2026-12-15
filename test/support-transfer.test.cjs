'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const { evaluate } = require('../pitchlab-worker/adapters/support-transfer.cjs');
const profile = { optimize: 0, sumWeight: 0, deviationWeight: 0 };
const sample = { recoveryLateral: .22, recoveryDistance: .24, otherDistance: .15,
 span: 144, recovery: 46, other: 76, stance: 91, overlap: 10 };
test('transfer preserves overlap and the analytic endpoint demand improves deterministically', () => {
 const baseline = evaluate(profile, sample);
 const next = { ...profile, optimize: 1 };
 const improved = evaluate(next, sample);
 assert.deepEqual(improved, evaluate(next, sample));
 assert.equal(baseline.ok, true);
 assert.equal(improved.ok, true);
 assert.equal(improved.overlap, 10);
 assert.ok(improved.otherSwingTicks >= 54);
 assert.ok(improved.stanceTicks >= 67);
 assert.ok(improved.peakAcceleration < baseline.peakAcceleration);
 assert.ok(improved.peakSpeed <= baseline.peakSpeed);
});
test('a saturated swing or slower cadence cannot borrow time', () => {
 for (const fixture of [{ ...sample, other: 54 }, { ...sample, span: 192 }]) {
  const baseline = evaluate(profile, fixture);
  assert.equal(baseline.ok, true);
  assert.equal(baseline.shift, 0);
  assert.deepEqual(evaluate({ ...profile, optimize: 1 }, fixture), baseline);
 }
});
