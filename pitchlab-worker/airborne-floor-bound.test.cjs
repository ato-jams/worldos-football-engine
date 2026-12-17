'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {evaluate, interval} = require('./adapters/airborne-floor-bound.cjs');
test('positive endpoints do not exclude an in-between floor violation', () => {
  const r = interval([0.1, -1, 1, 0], 8);
  assert.ok(r.actual < 0 && r.lowerBound <= r.actual + 1e-12);
});
test('curvature guard converges without false acceptance', () => {
  const curves = [[0.14, -0.61, 1.5, -0.42], [0.5, -0.82, 1.4, -0.28], [0.1, -0.13, 0.0, 0.44]];
  const prior = evaluate({subdivisions: 1}, {curves, margin: 0.03});
  const next = evaluate({subdivisions: 8}, {curves, margin: 0.03});
  assert.ok(prior.ok && next.ok && next.loss < prior.loss);
});
