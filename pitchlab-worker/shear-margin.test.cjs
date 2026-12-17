'use strict';

const { test } = require('node:test');
const assert = require('node:assert/strict');
const { evaluate } = require('./adapters/shear-margin.cjs');

const fixture = {samples: 65, span: 0.39, angle: 0.36, offset: 0.25, mu: 0.62, drive: 240, phase: 0.2};

test('a reserve preserves the net force and physical disks during load transfer', () => {
  const reference = evaluate({limit: 1}, fixture);
  const reduced = evaluate({limit: 0.78}, fixture);
  assert.ok(reference.ok && reduced.ok);
  assert.ok(reduced.loss < reference.loss);
  assert.ok(reduced.yawGainRetained >= 0.65);
});

test('an extremely tight limit fails the yaw guard', () => {
  assert.ok(!evaluate({limit: 0.01}, fixture).ok);
});

test('an infeasible commanded force fails the physical guard', () => {
  assert.ok(!evaluate({limit: 0.78}, {...fixture, drive: 650}).ok);
});

test('invalid limits are rejected', () => {
  assert.throws(() => evaluate({limit: 1.1}, fixture), RangeError);
});
