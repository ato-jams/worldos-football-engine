const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate,curve,solve}=require('../pitchlab-worker/adapters/late-shoe-braking.cjs');
const f={id:'test-late-boundary',n:81,dx:.31,dy:.18,angle:-.78,bend:.046,twist:.013,lift:.06,heel:.083,toe:.169,obstacles:[[0,-.5,.05,.1]]};
const p={enabled:0,start:.25,stay:.001,bias:2,jerkWeight:16,angularWeight:4,yawJerk:512};
test('late solver retains final three samples and solves SPD system deterministically',()=>{
 const c=curve(f),q=solve(f,c,p);assert.equal(q.last,f.n-2);assert.ok(q.first>=2&&q.error<1e-9&&q.x.every(Number.isFinite));assert.deepEqual(q,solve(f,c,p));
});
test('late braking maintains exact endpoints, geometry and every linear/angular motion guard',()=>{
 const a=evaluate(p,f);assert.ok(a.ok&&a.fixed&&a.loss>0);
 for(const yawJerk of [64,512,4096]){const b=evaluate({...p,enabled:1,yawJerk},f);assert.ok(b.ok&&b.fixed&&b.loss<=a.loss);assert.deepEqual(b,evaluate({...p,enabled:1,yawJerk},f));for(const k of Object.keys(a.metrics))for(const m of Object.keys(a.metrics[k]))assert.ok(b.metrics[k][m]<=a.metrics[k][m]+1e-7);}
});
