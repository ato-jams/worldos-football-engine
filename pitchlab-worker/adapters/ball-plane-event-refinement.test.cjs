'use strict';
const test=require('node:test'),a=require('node:assert/strict'),X=require('./ball-plane-event-refinement.cjs');
test('public ground-plane crossing refinement and deterministic scope',()=>{
 for(const [seed,family] of [[123,0],[917,1]]){
  const f={seed,count:48,family},base=X.evaluate({iterations:0},f),candidate=X.evaluate({iterations:2},f);
  a(base.ok&&candidate.ok);a.equal(candidate.falseAccept,0);a.equal(candidate.falseReject,0);a(candidate.maxResidual<=base.maxResidual+1e-12);a(candidate.loss<base.loss);a.deepEqual(candidate,X.evaluate({iterations:2},f));
 }
});
