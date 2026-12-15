'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const {evaluate}=require('../pitchlab-worker/adapters/approach-boundary.cjs');
const fixture={samples:68,distance:.49,lateral:-.19,lift:.065,bend:.023,
 lead:[1.18,.45,0],obstacle:[.22,.16,.02],radius:.055};

test('each approach respects the frozen contact, and deterministic boundary guards',()=>{
 const base=evaluate({tail:5},fixture);
 for(const tail of [0,2,3,5]){
  const result=evaluate({tail},fixture);
  assert.deepEqual(result,evaluate({tail},fixture));
  assert.equal(result.ok,true);
  assert.ok(result.join<=base.join+1e-5);
  assert.ok(result.clearance>=0);
 }
});
test('an initially obstructed synthetic approach is rejected',()=>{
 const result=evaluate({tail:5},{...fixture,obstacle:[.03,0,0],radius:.09});
 assert.equal(result.ok,false);
});
