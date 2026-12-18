'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {evaluate, exactClearance} = require('./adapters/box-uncertainty-sweep.cjs');
const line = {from: [-.09, .0255, 0], delta: [.18, 0, 0], bounds: [.009, .002, .006], radius: .023, reserve: .0003};

test('the reserve uses only the active axis in a face-parallel sweep', () => {
  assert(Math.abs(exactClearance(line) - .0005) < 1e-14);
  assert.equal(evaluate({depth: 0, mode: 0}, line).accepted, false);
  assert.equal(evaluate({depth: 0, mode: 2}, line).accepted, true);
});

test('positive clearance below reserve and through-box paths cannot pass', () => {
  const overlap = {...line, delta: [.18, -.02, .01]};
  assert(exactClearance(overlap) < 0);
  for (const mode of [0, 1, 2]) {
    assert.equal(evaluate({depth: 12, mode}, {...line, reserve: .0006}).accepted, false);
    assert.equal(evaluate({depth: 12, mode}, overlap).accepted, false);
  }
});

test('diagonal closest approach can be interior to a quadratic segment', () => {
  const f = {from: [.13, 0, 0], delta: [-.1, .2, 0], bounds: [.01, .01, .001], radius: .08, reserve: .002};
  const t = (.12 * .1 + .01 * .2) / (.1 ** 2 + .2 ** 2);
  assert(Math.abs(exactClearance(f) - (Math.hypot(.12 - .1 * t, .2 * t - .01) - .08)) < 1e-14);
});
