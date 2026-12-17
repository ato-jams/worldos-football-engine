'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/reach-height-envelope.cjs');
const fixture={hz:400,samples:320,reach:.92,dropBudget:.05,windows:[{center:150,width:46,excursion:.11,base:.33,vertical:.82}]};
test('smooth envelope preserves reach and zero boundaries',()=>{
 const a=evaluate({span:0},fixture),b=evaluate({span:16},fixture);
 assert(a.ok&&b.ok);assert(b.peakAcc<a.peakAcc);assert(b.shortfall<1e-10);assert.deepEqual(b,evaluate({span:16},fixture));
});
test('reject insufficient height budget',()=>assert.equal(evaluate({span:16},{...fixture,dropBudget:.001}).ok,false));
test('reject infeasible horizontal reach',()=>assert.throws(()=>evaluate({span:8},{...fixture,reach:.40}),/infeasible/));
