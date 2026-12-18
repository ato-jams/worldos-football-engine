'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {evaluate}=require('./adapters/support-stance-gap.cjs');
const fixture={id:'synthetic',span:53,gapBase:.0015,gapGrowth:.062,lateral:.058,
 forward:-.072,brake:235,lever:.25,speed:3.2,accel:135,jerk:11000};
test('stance shift lowers the nominal moment only inside the gap and derivative guards',()=>{
 const baseline={width:0,window:16,bias:0};
 const before=evaluate(baseline,fixture);
 const trial={width:.002,window:13,bias:5};
 const after=evaluate(trial,fixture);
 assert.equal(before.ok,true);
 assert.equal(after.ok,true);
 assert.ok(Math.abs(before.loss-after.loss-fixture.brake*trial.width)<1e-10);
 assert.deepEqual(after,evaluate(trial,fixture));
 assert.equal(evaluate({width:.009,window:17,bias:0},fixture).ok,false);
 assert.equal(evaluate({width:.003,window:6,bias:0},fixture).ok,false);
});
