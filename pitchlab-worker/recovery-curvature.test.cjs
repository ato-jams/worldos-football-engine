'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('./adapters/recovery-curvature.cjs');
const f={samples:61,dx:.28,dy:.18,angle:.7,heel:.08,toe:.18,bend:.15,skew:.29,lift:.06,ball:[0,-.25,.10,.11],support:[.2,.5,.02,.045]};
test('independent recovery is deterministic with fixed endpoints and rigid shoe',()=>{
 const p={shift:0,window:.35,horizontal:0},a=evaluate(p,f);
 assert.equal(a.ok,true);assert.deepEqual(a,evaluate(p,f));assert.equal(a.fixed,true);
});
test('extreme path displacement violates physical guards',()=>{
 assert.equal(evaluate({shift:2,window:.35,horizontal:0},f).ok,false);
});
