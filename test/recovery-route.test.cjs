'use strict';
const test=require('node:test'),assert=require('node:assert/strict'),{evaluate}=require('../pitchlab-worker/adapters/recovery-route.cjs');
const f={id:'synthetic',samples:52,distance:.22,height:.14,ripple:.012,cycles:3,obstacleY:.05,radius:.035};
test('deterministic, constrained bending optimisation',()=>{
 const base=evaluate({passes:0},f),r=evaluate({passes:32},f);
 assert.equal(r.ok,true);assert.ok(r.loss<base.loss);assert.ok(r.peakSpeed<=base.peakSpeed+1e-6);assert.ok(r.peakAcceleration<=base.peakAcceleration+1e-6);assert.ok(r.minClearance>=0);assert.deepEqual(r,evaluate({passes:32},f));
});
test('bounded invalid workload and fixture',()=>{assert.throws(()=>evaluate({passes:65},f));assert.throws(()=>evaluate({passes:1},{...f,radius:1}));});
