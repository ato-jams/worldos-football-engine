'use strict';
const { test } = require('node:test');
const assert = require('node:assert/strict');
const { evaluate } = require('./adapters/released-lift.cjs');
const fixture = { frames: 75, length: .36, lateral: -.16, height: .075, rotation: -.78, toe: .16, heel: .1 };
test('release benchmark is deterministic and starts from a valid fixed-end baseline', () => {
  const profile = { window: .52, lift: 0 };
  const before = evaluate(profile, fixture);
  assert.equal(before.ok, true);
  assert.deepEqual(evaluate(profile, fixture), before);
  assert.ok(before.loss > 0);
  assert.equal(before.floor, 0);
});
test('rejects invalid lift and identifies an abrupt lift that violates dynamic guards', () => {
  assert.equal(evaluate({ window: .5, lift: -.001 }, fixture).ok, false);
  assert.equal(evaluate({ window: .17, lift: .009 }, fixture).ok, false);
});
