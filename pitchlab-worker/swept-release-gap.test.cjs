'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const {minimum, evaluate} = require('./adapters/swept-release-gap.cjs');

test('positive endpoints can enclose an overlap', () => {
  const fixture = {seconds: 1 / 480, bound: 500, intervals: [[.0001, .0001, 450]]};
  assert.equal(evaluate({method: 0, clearance: .00005}, fixture).ok, false);
  assert.deepEqual(evaluate({method: 2, clearance: .00005}, fixture),
    {ok: true, loss: 0, overlapsAccepted: 0, released: 0});
});

test('curvature envelope bounds the minimum for both signs and unequal endpoints', () => {
  for (const a of [-.001, .0001, .0005]) {
    for (const b of [-.0002, .0002, .0015]) {
      for (const curvature of [-.002, 0, .0015, .002]) {
        const gap = minimum(a, b, curvature);
        const bound = minimum(a, b, .002);
        for (let i = 0; i <= 256; i++) {
          const s = i / 256;
          const point = a + (b - a) * s - curvature * s * (1 - s) / 2;
          assert.ok(bound <= gap + 1e-15 && gap <= point + 1e-15);
        }
      }
    }
  }
});

test('out-of-bound curvature cannot enter the comparison', () => {
  assert.throws(() => evaluate({method: 2, clearance: 0},
    {seconds: 1 / 480, bound: 300, intervals: [[.001, .001, 301]]}), RangeError);
});
