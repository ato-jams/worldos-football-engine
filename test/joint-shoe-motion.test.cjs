const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate,curve,solve}=require('../pitchlab-worker/adapters/joint-shoe-motion.cjs');
const queue=require('../pitchlab-worker/queue.json');
const fixture={id:'analytic-test',n:70,dx:.3,dy:.13,angle:-.8,bend:-.04,twist:.09,lift:.06,heel:.08,toe:.17,obstacles:[[0,-.5,.05,.1]]};
const baseline={enabled:0,end:.75,stay:.001,bias:2,jerkWeight:16,angularWeight:4};
test('joint solve is deterministic, finite and satisfies the normal equations',()=>{
 const s=curve(fixture),q=solve(fixture,s,baseline);
 assert.ok(q.error<1e-9);assert.ok(q.x.every(Number.isFinite));assert.deepEqual(q,solve(fixture,s,baseline));
});
test('synthetic comparison preserves rigid shape, angular and linear motion guards',()=>{
 const a=evaluate(baseline,fixture);assert.ok(a.ok&&a.fixed&&a.loss>0);
 for(const jerkWeight of [16,64]){
  const p={...baseline,enabled:1,jerkWeight},b=evaluate(p,fixture);
  assert.ok(b.ok&&b.fixed&&b.loss<=a.loss);assert.deepEqual(b,evaluate(p,fixture));
  for(const k of Object.keys(a.metrics))for(const m of Object.keys(a.metrics[k]))assert.ok(b.metrics[k][m]<=a.metrics[k][m]+1e-7);
 }
});
