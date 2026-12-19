'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const {evaluate,plan,search,advance}=require('./adapters/stop-support.cjs');
const f={x0:0,dir:1,v0:1.1,a0:0.4,edge:0.6,deadline:1.2,A:4,J:16};
test('exact zero speed and acceleration, continuous kinematics with no reversal',()=>{
  const p=plan(f,16);
  assert(p);
  let s={x:0,v:f.v0,a:f.a0};
  for(const [j,t] of p.segments){
    for(let i=0;i<=100;i++){
      const z=advance(s,j,t*i/100);
      assert(z.v>=-1e-9&&z.x>=-1e-9&&z.x<=f.edge+1e-9&&Math.abs(z.a)<=f.A+1e-9);
    }
    s=advance(s,j,t);
  }
  assert(Math.abs(s.v)<1e-9&&Math.abs(s.a)<1e-9);
});
test('mirrored translation invariant and deterministic',()=>{
  const a=evaluate({n:8},f),b=evaluate({n:8},{...f,x0:7,edge:7-f.edge,dir:-1,v0:-f.v0,a0:-f.a0});
  assert.equal(a.feasible,b.feasible);assert.equal(a.J,b.J);assert.equal(a.d,b.d);
  assert(Math.abs(a.margin-b.margin)<1e-9);
  assert.deepEqual(a,evaluate({n:8},f));
});
test('failure is explicit: impossible within available support interval, and unavoidable reversal under jerk cap',()=>{
  for(const x of [{...f,edge:0.01},{...f,v0:0.01,a0:-4}]) {
    for(const n of [0,4,8,12]) assert.equal(evaluate({n},x).feasible,false);
  }
  assert.equal(evaluate({n:8},{...f,x0:1}).ok,false);
  assert.equal(evaluate({n:13},f).ok,false);
});
test('refined search never worsens valid coarse result, and can lower jerk',()=>{
  const a=search(f,0),b=search(f,12);
  assert(a.good&&b.good&&b.good.J<a.good.J);
  assert(b.attempts<=16);
});
test('rest requires no new motion',()=>{
  const r=evaluate({n:12},{...f,v0:0,a0:0});
  assert.equal(r.feasible,true);assert.equal(r.loss,0);assert.equal(r.d,0);
});
