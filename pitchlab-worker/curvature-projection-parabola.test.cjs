'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const A=require('./adapters/curvature-projection-parabola.cjs');
const task=require('./fixtures/curvature-projection-parabola.json');
test('endpoint envelope has exact minimum and cannot weaken baseline',()=>{
 for(const a of [-.1,0,.1,.2])for(const b of [-.1,0,.1,.2])for(const k of [0,1e-8,.1,.8]){
  const tight=A.lowerProjection(a,b,k,1),base=A.lowerProjection(a,b,k,0);
  assert.ok(tight>=base-1e-14);
  const u=k?Math.max(0,Math.min(1,(k+a-b)/(2*k))):0;
  const exact=k?(1-u)*a+u*b-k*u*(1-u):Math.min(a,b);
  assert.ok(Math.abs(tight-exact)<=1e-13);
 }
});
test('exact cubic extrema, strict guards, loss and deterministic holdout',()=>{
 for(const [name,n] of [['training',520],['holdout',390]]){
  let baseLoss=0,trialLoss=0,baseProbes=0,trialProbes=0,additional=0,falseUnknown0=0,falseUnknown1=0,unsupported=0;
  assert.equal(task[name].length,n);
  for(const f of task[name]){
   const b=A.evaluate({mode:0},f),t=A.evaluate({mode:1},f);
   assert.equal(b.ok,true,f.id);assert.equal(t.ok,true,f.id);
   assert.deepEqual(A.evaluate({mode:1},f),t);
   assert.equal(t.falseClear+t.lostBaselineClear,0,f.id);
   assert.ok(t.loss<=b.loss&&t.samples<=b.samples,f.id);
   if(['tangent','endpoint-touch','endpoint-near','penetration','cross-plane'].includes(f.scenario))assert.notEqual(t.state,'clear',f.id);
   if(['unsupported','outside','invalid-curvature'].includes(f.scenario)){assert.equal(t.state,'unsupported',f.id);assert.equal(t.samples,0);unsupported++;}
   baseLoss+=b.loss;trialLoss+=t.loss;baseProbes+=b.samples;trialProbes+=t.samples;additional+=t.additionalClear;
   falseUnknown0+=t.baselineFalseUnknown;falseUnknown1+=t.falseUnknown;
  }
  assert.equal(unsupported,n*3/13);
  assert.ok(additional>0&&falseUnknown1<falseUnknown0&&trialProbes<baseProbes*.8&&trialLoss<baseLoss);
 }
});
test('the manifest is one distinct bounded study',()=>{
 assert.equal(new Set([...task.training,...task.holdout].map(v=>v.id)).size,910);
 assert.deepEqual(task.baseline,{mode:0});assert.deepEqual(task.candidates,[{mode:1}]);
 assert.throws(()=>A.evaluate({mode:3},task.training[0]),/invalid/);
});
