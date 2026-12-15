'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const B=require('../pitchlab-worker/ball-core.cjs');
const {evaluate}=require('../pitchlab-worker/adapters/ball-step.cjs');
const rollFixture={id:'ground-roll',seconds:2,p:[0,0,0.11],v:[5,0,0],w:[0,45.45454545454545,0]};
test('PitchLab ball core passes its original physical verification',()=>{
 const r=B.verify();assert.equal(r.passed,r.total,JSON.stringify(r.checks.filter(x=>!x.pass)));
 assert.equal(r.total,10);
});
test('numerical ball adapter preserves outer tick and is deterministic',()=>{
 const c=rollFixture,a=evaluate({substeps:2},c),b=evaluate({substeps:2},c);
 assert.deepEqual(a,b);assert.equal(a.ok,true);assert.equal(a.innerSteps,a.outerFrames*2);
 assert.throws(()=>evaluate({substeps:0},c));
});
