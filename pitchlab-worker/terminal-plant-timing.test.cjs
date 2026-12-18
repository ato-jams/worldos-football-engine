'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {evaluate} = require('./adapters/terminal-plant-timing.cjs');
// Keep the regression independent of whichever task is currently queued.
const baselineProfile = { leadTicks: 0, rampFraction: 0 };
const smallLead = { leadTicks: 4, rampFraction: .07 };
const excessiveLead = { leadTicks: 24, rampFraction: .07 };
const fixtures = [
  {
    "id": "syn-short",
    "swingTicks": 102,
    "frames": 212,
    "dt": 0.0020833333333333333,
    "travel": 0.39,
    "mass": 66,
    "mu": 0.72,
    "braking": 245,
    "transferTicks": 66,
    "leftY": 0.205,
    "rightY": -0.17
  },
  {
    "id": "syn-mid",
    "swingTicks": 123,
    "frames": 233,
    "dt": 0.0020833333333333333,
    "travel": 0.46,
    "mass": 77,
    "mu": 0.76,
    "braking": 267,
    "transferTicks": 76,
    "leftY": 0.225,
    "rightY": -0.16
  },
  {
    "id": "syn-long",
    "swingTicks": 142,
    "frames": 252,
    "dt": 0.0020833333333333333,
    "travel": 0.52,
    "mass": 84,
    "mu": 0.68,
    "braking": 284,
    "transferTicks": 83,
    "leftY": 0.25,
    "rightY": -0.19
  },
  {
    "id": "hold-short",
    "swingTicks": 111,
    "frames": 221,
    "dt": 0.0020833333333333333,
    "travel": 0.4,
    "mass": 71,
    "mu": 0.69,
    "braking": 255,
    "transferTicks": 71,
    "leftY": 0.214,
    "rightY": -0.14
  },
  {
    "id": "hold-long",
    "swingTicks": 134,
    "frames": 244,
    "dt": 0.0020833333333333333,
    "travel": 0.51,
    "mass": 88,
    "mu": 0.73,
    "braking": 290,
    "transferTicks": 80,
    "leftY": 0.246,
    "rightY": -0.18
  }
];

test('early support reduces RMS yaw for a feasible fixed-endpoint swing', () => {
  for (const fixture of fixtures) {
    const baseline = evaluate(baselineProfile, fixture);
    const candidate = evaluate(smallLead, fixture);
    assert.ok(baseline.ok && candidate.ok);
    assert.equal(baseline.landing - candidate.landing, 4);
    assert.ok(candidate.loss < baseline.loss);
    assert.ok(candidate.acceleration <= baseline.acceleration);
    assert.deepEqual(candidate, evaluate(smallLead, fixture));
  }
});
test('excessive lead is rejected by the swing acceleration guard', () => {
  assert.equal(evaluate(excessiveLead, fixtures[0]).ok, false);
});
