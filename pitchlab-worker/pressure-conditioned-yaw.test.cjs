'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const a=require('./adapters/pressure-conditioned-yaw.cjs'),ref=require('./adapters/coupled-contact-yaw-cone.cjs');
test('one-foot pressure-conditioned rejection preserves known interior witness and two-foot fallback',()=>{
 const points=[[-.10,-.05],[-.10,.05],[.10,.05],[.10,-.05]],F=[0,0,1],mu=.62;
 const feasible={feet:[{points,F,mu}],pressure:[.095,-.048],yaw:0};
 assert.equal(a.reject(feasible).rejected,false);
 assert.equal(ref.classify(feasible,true).state,'feasible');
 const infeasible={...feasible,yaw:.045};
 assert.equal(ref.reject(infeasible),false);
 assert.equal(a.reject(infeasible).rejected,true);
 assert.equal(ref.classify(infeasible,true).state,'infeasible');
 assert.equal(a.reject({feet:[...feasible.feet,...feasible.feet],pressure:[0,0],yaw:0}).checks,0);
 assert.equal(a.reject({feet:[{}]}).checks,0);
 assert.equal(a.reject({}).rejected,false);
});
test('published artificial prior bracket parity, representative independent family seeds',()=>{
 for(const spec of [{seed:17227,family:0},{seed:47115731,family:1}]){
  const b=a.evaluate({mode:0},spec),c=a.evaluate({mode:1},spec);
  assert.ok(b.ok&&c.ok);assert.ok(c.loss<=b.loss);assert.equal(c.parity,0);
  assert.deepEqual(c.counts,b.counts);
 }
});
