const { test } = require('node:test');
const assert = require('node:assert/strict');
const { evaluate } = require('./adapters/support-release.cjs');
const fixture = { mass: 70, mu: .74, drive: 162, brake: 124, left: 13, right: 11,
  frictionSlope: .16, arm: .18 };

test('local redistribution preserves both endpoint integrals and reduces the release slope', () => {
  const base = evaluate({ width: 0, penalty: 0 }, fixture);
  const plan = evaluate({ width: 8, penalty: .15 }, fixture);
  assert.ok(base.ok && plan.ok);
  assert.ok(plan.slew < base.slew);
  assert.ok(Math.abs(plan.impulse) < 1e-9);
  assert.ok(Math.abs(plan.displacement) < 1e-10);
});

test('the same traction guard rejects an insufficient support budget', () => {
  const lowGrip = { ...fixture, mu: .10 };
  assert.equal(evaluate({ width: 0, penalty: 0 }, lowGrip).ok, false);
  assert.equal(evaluate({ width: 8, penalty: .15 }, lowGrip).ok, false);
});
