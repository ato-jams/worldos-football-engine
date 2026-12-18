'use strict';
const { test } = require('node:test');
const assert = require('node:assert/strict');
const { displacement, evaluate } = require('./adapters/free-swing-clearance.cjs');

const condition = {
  steps: 62, trough: 34, overlap: .00031, normalAngle: -.22,
  floor: 0, drift: .009, curvature: .000032,
};
const base = {start: 4, tail: 4, lateral: 0, vertical: 0};

test('endpoints are fixed and the compact offset can open the gap', () => {
  const p = {...base, lateral: .00065, vertical: 0};
  assert.deepEqual(displacement(base.start, base.start, 58, p.lateral, p.vertical), [0, 0]);
  assert.deepEqual(displacement(58, base.start, 58, p.lateral, p.vertical), [0, 0]);
  const prior = evaluate(base, condition), result = evaluate(p, condition);
  assert(prior.ok && result.ok);
  assert(prior.gap < 0 && result.gap > 0 && result.loss === 0);
});

test('backward and excessive offsets fail the clearance and motion guard', () => {
  assert.equal(evaluate({...base, lateral: -.001}, condition).ok, false);
  assert.equal(evaluate({...base, lateral: .005}, condition).ok, false);
  assert.throws(() => evaluate({...base, tail: 59}, condition), RangeError);
});
