'use strict';
const { test } = require('node:test');
const assert = require('node:assert/strict');
const { evaluate, redistribute } = require('./adapters/swing-endpoint-conservation.cjs');

const fixture = { acceleration: [0, 0, -80, -30, 1, 5, 10, 20, 90, 16, 0, 0],
  hz: 400, initialVelocity: 1.5 };

test('redistribution protects the acceleration boundary samples and both discrete moments', () => {
  const a = fixture.acceleration;
  const b = redistribute(a, 0.5, true);
  for (const j of [0, 1, a.length - 2, a.length - 1]) assert.equal(a[j], b[j]);
  const delta = a.map((v, i) => b[i] - v);
  assert.ok(Math.abs(delta.reduce((sum, d) => sum + d, 0)) < 1e-10);
  assert.ok(Math.abs(delta.reduce((sum, d, i) => sum + (a.length - i) * d, 0)) < 1e-10);
});

test('unbalanced smoothing can lower the peak and still fail the endpoint constraint', () => {
  const m = evaluate({ strength: 0.5, balance: 0 }, fixture);
  assert.ok(m.peakAcceleration < 90);
  assert.equal(m.ok, false);
  assert.ok(m.endpointPositionError > 0 || m.endpointVelocityError > 0);
});

test('balanced smoothing is feasible on an independent signed test series', () => {
  const base = evaluate({ strength: 0, balance: 1 }, fixture);
  const candidate = evaluate({ strength: 0.5, balance: 1 }, fixture);
  assert.equal(base.ok, true);
  assert.equal(candidate.ok, true);
  assert.ok(candidate.peakAcceleration < base.peakAcceleration);
  assert.ok(candidate.jerkEnergy < base.jerkEnergy);
});

test('guarded mode retains the original when redistribution increases peak speed', () => {
  const earlyDrive = {
    acceleration: [12, 30, 84, 40, 26, 14, 0, -8, -18, -25, -78, -32, -15, -4],
    hz: 300, initialVelocity: 1.5,
  };
  const candidate = evaluate({ strength: 0.25, balance: 2 }, earlyDrive);
  assert.equal(candidate.ok, true);
  assert.equal(candidate.fellBack, true);
  assert.equal(candidate.peakAcceleration, 84);
});
