'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/elastic-normal.cjs');
const fixture={impulse:.45,mass:.43,effectiveFootMass:2.35,incoming:-.2};
test('compliant contact conserves impulse and limits compression',()=>{
 const r=evaluate({leading:.25,trailing:.25},fixture);
 assert.ok(r.ok);assert.ok(r.peakIndentation<=.00225+1e-12);
 assert.ok(Math.abs(r.exitVelocity-fixture.incoming-fixture.impulse/fixture.mass)<1e-12);
 assert.deepEqual(r,evaluate({leading:.25,trailing:.25},fixture));
});
test('reject unphysical weight distribution and invalid inputs',()=>{
 assert.equal(evaluate({leading:.1,trailing:.1},fixture).ok,false);
 assert.throws(()=>evaluate({leading:.25,trailing:.25},{...fixture,mass:0}));
});
test('changing impulse or approach speed preserves guards',()=>{
 for(const impulse of [.15,.35,.65])for(const incoming of [-.5,0,.5])
  assert.ok(evaluate({leading:.24,trailing:.26},{...fixture,impulse,incoming}).ok);
});
