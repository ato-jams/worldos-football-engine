'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {launchProgress, evaluate} = require('./adapters/support-launch-ramp.cjs');

test('fixed endpoints, monotone travel and symmetry for both ramp shapes', () => {
  for (const cosine of [0, 1]) {
    const pos = Array.from({length: 121}, (_, i) => launchProgress(i / 120, .06, cosine));
    assert.equal(pos[0], 0);
    assert.equal(pos.at(-1), 1);
    for (let i = 1; i < pos.length; i++) {
      assert.ok(pos[i] >= pos[i - 1]);
      assert.ok(Math.abs(pos[i] + pos[120 - i] - 1) < 1e-12);
    }
  }
});
test('acceleration limits gate an otherwise valid swing', () => {
  const profile = {ramp: .06, cosine: 1};
  const fixture = {samples: 90, distance: .4, maxSpeed: 8, maxAcceleration: 180};
  assert.ok(evaluate(profile, fixture).ok);
  assert.equal(evaluate(profile, {...fixture, maxAcceleration: 1}).ok, false);
  assert.deepEqual(evaluate(profile, fixture), evaluate(profile, fixture));
});
