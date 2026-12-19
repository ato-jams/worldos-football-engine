'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {evaluate} = require('./adapters/hinge-contact-impulse.cjs');
const {tasks} = require('./fixtures/hinge-contact-impulse.json');
const task = tasks.find(entry => entry.id === 'synthetic-single-hinge-contact-impulse');

test('single hinge impulse matches a unit-wrench reference under mirrored and held-out fixtures', () => {
  for (const fixture of [...task.training, ...task.holdout]) {
    const original = evaluate({mode: 2}, fixture);
    const mirror = v => [v[0], -v[1], v[2]];
    const mirrored = evaluate({mode: 2}, {
      ...fixture, normal: mirror(fixture.normal), arm: mirror(fixture.arm),
      axis: mirror(fixture.axis).map(x => -x),
    });
    assert(original.ok && mirrored.ok);
    assert(Math.abs(original.residualSpeed) < 1e-10);
    assert(Math.abs(original.impulse - mirrored.impulse) < 1e-10);
    assert(original.impulse <= fixture.closingSpeed / fixture.masses.reduce((sum, m) => sum + 1 / m, 0));
  }
});

test('suppressed hinge leaves closing motion on a free sagittal fixture', () => {
  const fixture = task.training[0];
  const omitted = evaluate({mode: 0}, fixture);
  const hinged = evaluate({mode: 2}, fixture);
  assert(omitted.residualSpeed > 0);
  assert(hinged.impulse < omitted.impulse);
});
