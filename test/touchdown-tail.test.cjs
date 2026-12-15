'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate,tail,original,quality,safe}=require('../pitchlab-worker/adapters/touchdown-tail.cjs');
const f={samples:60,distance:.25,lateral:.06,height:.10,bump:.025,bumpAt:.78,width:.11,obstacle:[.11,.12,.025],radius:.024};
test('stationary tail anchors and initial samples immutable',()=>{
 const p=original(f);
 for(const post of [1,2,3,4]){
  const out=tail(p,35,2,post);
  assert.deepEqual(out.slice(0,36),p.slice(0,36));
  assert.deepEqual(out.at(-1),p.at(-1));
  assert.ok(out.every(row=>row.every(Number.isFinite)));
  assert.ok(quality(out).a2>=0);
 }
});
test('guarded deterministic screening and obstacle rejection',()=>{
 for(const post of [1,2,3,4]){
  const a=evaluate({post:2,pre:post},f);
  assert.ok(a.ok);
  assert.deepEqual(a,evaluate({post:2,pre:post},f));
  assert.ok(a.loss<=3+1e-9);
 }
 const blocked={...f,obstacle:[0,0,0],radius:.02};
 assert.equal(safe(original(blocked),blocked),false);
 assert.equal(evaluate({post:2},blocked).ok,false);
 assert.throws(()=>evaluate({post:0},f),/unsupported/);
});
