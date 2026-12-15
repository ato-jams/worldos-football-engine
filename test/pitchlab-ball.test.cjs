'use strict';
const test=require('node:test');
const assert=require('node:assert/strict');
const B=require('../pitchlab-worker/ball-core.cjs');
const {evaluate}=require('../pitchlab-worker/adapters/ball-step.cjs');
const queue=require('../pitchlab-worker/queue.json');
test('PitchLab ball core passes its original physical verification',()=>{
 const r=B.verify();assert.equal(r.passed,r.total,JSON.stringify(r.checks.filter(x=>!x.pass)));
 assert.equal(r.total,10);
});
test('numerical ball adapter preserves outer tick and is deterministic',()=>{
 const c=queue.tasks[0].training[0],a=evaluate({substeps:2},c),b=evaluate({substeps:2},c);
 assert.deepEqual(a,b);assert.equal(a.ok,true);assert.equal(a.innerSteps,a.outerFrames*2);
 assert.throws(()=>evaluate({substeps:0},c));
});
