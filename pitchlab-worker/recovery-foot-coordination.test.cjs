'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/recovery-foot-coordination.cjs');
const f={samples:65,dx:.22,dy:.12,angle:.7,heel:.08,toe:.18,bend:.11,late:.28};
test('synthetic baseline rigid, fixed endpoints, deterministic',()=>{
 const p={timing:0,pivot:0},a=evaluate(p,f);
 assert.equal(a.ok,true);assert.equal(a.rigid<1e-10,true);assert.deepEqual(a,evaluate(p,f));
});
test('extreme rotation timing cannot pass monotonicity and physical point guards',()=>{
 const a=evaluate({timing:8,pivot:.12},f);assert.equal(a.ok,false);assert.equal(a.monotonic,false);
});
