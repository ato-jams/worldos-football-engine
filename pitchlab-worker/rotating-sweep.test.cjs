'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const {evaluate,fixtureGeometry} = require('./adapters/rotating-sweep.cjs');

const normal = {radius:.14,targetRadius:.18,range:.23,nearest:.27,vertical:.03,combinedRadii:.0398};
test('adaptive subdivision certifies a narrow, off-centre passage', () => {
  assert.equal(evaluate({depth:0,tighten:0},normal).accepted,false);
  assert.equal(evaluate({depth:8,tighten:1},normal).accepted,true);
});
test('positive endpoints cannot hide a collision or exact tangency', () => {
  for (const combinedRadii of [.04,.0401]) {
    const f = {...normal,combinedRadii};
    const {gap} = fixtureGeometry(f);
    assert(gap(0)>0 && gap(1)>0);
    assert.equal(evaluate({depth:12,tighten:1},f).accepted,false);
  }
});
test('certification never accepts a sampled family with true overlap', () => {
  for (const nearest of [.021,.27,.49,.7,.957]) {
    for (const vertical of [0,.03,-.014]) {
      const r=evaluate({depth:12,tighten:1},{...normal,nearest,vertical,combinedRadii:.04001});
      assert(r.ok && !r.accepted);
    }
  }
});
