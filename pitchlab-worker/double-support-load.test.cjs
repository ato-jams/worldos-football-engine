'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {evaluate} = require('./adapters/double-support-load.cjs');

for (const shift of [-0.33, 0.24]) {
  for (const samples of [8, 17, 42]) {
    test(`constrained force transfer, ${samples} samples, shift ${shift}`, () => {
      const fixture = {samples, pulse: 0.14, phase: 0.62, shift};
      const baseline = evaluate({passes: 0}, fixture);
      const candidate = evaluate({passes: 4}, fixture);
      assert.ok(baseline.ok && candidate.ok);
      assert.ok(candidate.loss < baseline.loss);
      assert.ok(candidate.step <= baseline.step + 1e-12);
    });
  }
}
