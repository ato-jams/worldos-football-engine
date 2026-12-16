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

test('mid-swing heel envelope preserves rigid size and fixed endpoints on both sides', () => {
  const { evaluate: recovery } = require('./adapters/lift-envelope.cjs');
  const baselineProfile = { amplitude: 0, margin: .007, iterations: 120 };
  const candidates = [0.0005, 0.0015, 0.003].map(amplitude => ({...baselineProfile, amplitude}));
  const fixtures = [
    { phase: 'recovery', n: 78, dx: .42, dy: -.17, angle: -.83, bend: -.021, twist: .13, lift: .065, heel: .11, toe: .16, side: 1, radius: .11, gap: .002, turnCenter: .53, turnWidth: .16 },
    { phase: 'recovery', n: 70, dx: .32, dy: .14, angle: .65, bend: .025, twist: -.19, lift: .049, heel: .105, toe: .17, side: -1, radius: .11, gap: .003, turnCenter: .59, turnWidth: .19 }
  ];
  let improved = 0;
  for (const fixture of fixtures) {
    const baseline = recovery(baselineProfile, fixture);
    assert.equal(baseline.ok, true);
    for (const profile of candidates) {
      const candidate = recovery(profile, fixture);
      assert.equal(candidate.ok, true);
      assert.equal(candidate.fixed, true);
      assert.ok(candidate.gap >= 0 && candidate.floor >= 0 && candidate.rigid < 1e-10);
      assert.ok(candidate.loss <= baseline.loss + 1e-8);
      assert.deepEqual(recovery(profile, fixture), candidate);
      if (candidate.loss < baseline.loss - .001) improved++;
    }
  }
  assert.ok(improved > 0);
});

test('moving contact-release benchmark fixes the protected boundary and guards dynamic energy', () => {
  const { evaluate: release } = require('./adapters/lift-envelope.cjs');
  // Manufactured test conditions, independent of the worker queue.
  const fixture = {phase:'release',n:76,dx:.38,dy:-.18,angle:-.79,bend:-.11,twist:.28,lift:.058,heel:.108,toe:.158,side:1,radius:.11,gap:.006,turnCenter:.14,turnWidth:.10,carry:.17};
  const p={amplitude:0,margin:.007,iterations:120};
  const before=release(p,fixture),after=release({...p,amplitude:.0002},fixture);
  assert.equal(before.ok,true);assert.equal(after.ok,true);
  assert.equal(after.fixed,true);
  assert.ok(after.loss<=before.loss && after.floor>=0 && after.gap>=0 && after.rigid<1e-10);
  assert.deepEqual(release({...p,amplitude:.0002},fixture),after);
});
