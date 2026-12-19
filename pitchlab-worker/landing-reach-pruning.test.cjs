'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {evaluate,exact,prune,search}=require('./adapters/landing-reach-pruning.cjs');
test('constant acceleration endpoint at the cap is not excluded',()=>{
 const f={dx:.25,v0:1,v1:0,a0:-2,a1:-2,cap:2,T:[.499999999,.5,.500000001]};
 assert.equal(exact(f,.5).ok,true);
 assert.equal(prune(f,.5,2),false);
 assert.equal(search(f,2).selected,search(f,0).selected);
});
test('joint endpoint velocity cones exclude more impossible durations',()=>{
 const f={dx:.12,v0:2,v1:0,a0:-5,a1:0,cap:10,T:[.12,.17,.21,.27,.33,.41,.5,.65,.8,1.1]};
 const base=search(f,0),loose=search(f,1),tight=search(f,2);
 assert.deepEqual(tight.feasible,base.feasible);
 assert.deepEqual(loose.feasible,base.feasible);
 assert.ok(tight.calls<loose.calls&&loose.calls<base.calls);
});
test('deterministic artificial stress, sign reflection and exhaustive parity',()=>{
 let seed=0x32ab173;
 const r=()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};
 let okCount=0,failCount=0,pruned=0;
 for(let i=0;i<400;i++){
   const f={dx:r()*2-1,v0:6*r()-3,v1:6*r()-3,a0:24*r()-12,a1:24*r()-12,
     cap:2+80*r(),T:[.08,.11,.16,.25,.4,.7,1.2]};
   const a=search(f,0),b=search(f,1),c=search(f,2);
   assert.deepEqual(b.feasible,a.feasible);
   assert.deepEqual(c.feasible,a.feasible);
   assert.equal(c.selected,a.selected);
   assert.ok(c.calls<=b.calls&&b.calls<=a.calls);
   const mirrored={...f,dx:-f.dx,v0:-f.v0,v1:-f.v1,a0:-f.a0,a1:-f.a1};
   assert.deepEqual(search(mirrored,2),c);
   okCount+=a.feasible.filter(Boolean).length;
   failCount+=a.feasible.filter(v=>!v).length;
   pruned+=(a.calls-c.calls);
 }
 assert.ok(okCount>0&&failCount>0&&pruned>0);
});
test('infeasible search yields no selected result rather than synthetic success',()=>{
 const f={dx:.9,v0:5,v1:-3,a0:0,a1:0,cap:5,T:[.025,.05,.1,.2,.3,.4]};
 assert.equal(evaluate({mode:2},f).selected,null);
 assert.ok(evaluate({mode:2},f).ok);
 assert.equal(evaluate({mode:2},f).loss,0);
});
