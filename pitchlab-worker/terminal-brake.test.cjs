'use strict';

const assert = require('node:assert/strict');
const { test } = require('node:test');
const { evaluate } = require('./adapters/terminal-brake.cjs');

const fixture = { samples: 241, duration: 0.53, distance: 0.35, entrySpeed: 0.82, lateralArm: 0.21, transferStart: 0.69, transferEnd: 1, mu: 0.72 };

test('small correction retains a monotonic stop and its traction bound', () => {
  const a = evaluate({ retreat: 0 }, fixture);
  const b = evaluate({ retreat: 0.004 }, fixture);
  assert.ok(a.ok && b.ok);
  assert.ok(Math.abs(b.lastStepSpeed - a.lastStepSpeed) < 1e-5);
  assert.ok(b.traction <= fixture.mu);
});

test('impossible traction and invalid correction are rejected', () => {
  assert.ok(!evaluate({ retreat: 0 }, { ...fixture, mu: 0.1 }).ok);
  assert.throws(() => evaluate({ retreat: -1 }, fixture), RangeError);
});
