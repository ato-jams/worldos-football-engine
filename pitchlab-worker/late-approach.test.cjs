'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict'),{evaluate}=require('./adapters/late-approach.cjs');
const f={n:68,dx:.3,dy:.16,yaw:.8,amp:.04,lift:.055,heel:.08,toe:.17,obstacles:[[.3,-.3,.07,.11],[0,.5,.02,.04]]};
test('synthetic late approach: deterministic unchanged baseline and exact boundary',()=>{
 const p={start:.35,toeWeight:.8,lambda:.0002,blend:0};const x=evaluate(p,f);assert.equal(x.ok,true);assert.deepEqual(x,evaluate(p,f));assert.equal(x.fixed,true);assert.equal(x.maxShift,0);
});
test('excessive correction is rejected',()=>assert.equal(evaluate({start:.2,toeWeight:1,lambda:.00001,blend:100},f).ok,false));
