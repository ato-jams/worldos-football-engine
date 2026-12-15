'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/swing-acceleration-mode.cjs');
const fixture={samples:74,dx:.48,dy:-.19,lift:.085,skew:.4,obstacle:[.30,.19,.025],radius:.07};
test('analytic fixture is deterministic, protected samples, floor and clearance',()=>{
 for(const axis of [0,1,2,3]){
  const a=evaluate({axis},fixture);assert.deepEqual(a,evaluate({axis},fixture));assert.equal(a.fixed,true);assert.equal(a.ok,true);
  assert.ok(a.loss<=evaluate({axis:0},fixture).loss);
 }
});
test('obstructed baseline fails the same guard',()=>assert.equal(evaluate({axis:0},{...fixture,obstacle:[.48,-.19,0]}).ok,false));
