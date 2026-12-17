'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {plan,evaluate}=require('./adapters/moment-slew.cjs');
const f={samples:223,duration:.65,distance:.44,entrySpeed:1.04,bump:.0021,arm:.18,transferStart:.50,transferEnd:.89,mu:.74,mass:74};
test('moment repair preserves discrete terminal velocity and displacement',()=>{
 const a=plan(f,0),b=plan(f,.025);
 assert.ok(a.ok&&b.ok);
 assert.ok(Math.abs(a.position-f.distance)<2e-6);
 assert.ok(Math.abs(a.position-b.position)<1e-9);
 assert.ok(Math.abs(a.velocity-b.velocity)<1e-9);
 assert.ok(b.slew<a.slew);
 assert.deepEqual(b,plan(f,.025));
});
test('invalid constraints and insufficient friction cannot pass',()=>{
 assert.throws(()=>plan(f,-.01),RangeError);
 assert.throws(()=>plan({...f,mass:0},.01),RangeError);
 assert.equal(evaluate({window:.02},{...f,mu:.01}).ok,false);
});
