'use strict';
const test=require('node:test'),assert=require('node:assert/strict');
const a=require('./adapters/dual-support-pressure-yaw.cjs'),r=require('./adapters/coupled-contact-yaw-cone.cjs');
test('independently seeded public two-foot fixture parity and useful rejection',()=> {
 for(const s of [{seed:807243,family:0},{seed:319027,family:1}]){
  const b=a.evaluate({mode:0},s),v=a.evaluate({mode:1},s);
  assert.ok(b.ok&&v.ok);assert.deepEqual(b.counts,v.counts);assert.ok(v.newSkips>0);assert.ok(v.solves<b.solves);assert.ok(v.loss<=b.loss);
 }
});
test('explicit positive residual moments, mirror/rigid transform and conditional fallback',()=>{
 // Independently construct point pressure and opposed tangential couples.
 // Inner circle radius margin guarantees even the inner cone feasibility.
 function build(phi,sign,offset){
  const feet=[],pressure=[0,0];let yaw=0;
  for(let i=0;i<2;i++){
   const points=[[-.09,-.04],[-.09,.04],[.09,.04],[.09,-.04]].map(([x,y])=>[x,sign*(y+(i-.5)*.27)]).map(([x,y])=>[offset[0]+Math.cos(phi)*x-Math.sin(phi)*y,offset[1]+Math.sin(phi)*x+Math.cos(phi)*y]);
   const F=[0,0,.8],ns=[.20,.20,.20,.20];
   for(let j=0;j<4;j++){
    const n=ns[j],v=[.15,sign*(j<2?-.16:.16)],t=[n*(Math.cos(phi)*v[0]-Math.sin(phi)*v[1]),n*(Math.sin(phi)*v[0]+Math.cos(phi)*v[1])];
    F[0]+=t[0];F[1]+=t[1];pressure[0]+=points[j][0]*n;pressure[1]+=points[j][1]*n;yaw+=points[j][0]*t[1]-points[j][1]*t[0];
   }
   feet.push({points,F,mu:.6});
  }
  return {feet,pressure,yaw};
 }
 for(const phi of [0,.9,1.7])for(const sign of [-1,1])for(const offset of [[0,0],[3.2,-2.7]]){
  const f=build(phi,sign,offset);
  assert.equal(a.reject(f).rejected,false);assert.equal(r.classify(f,false).state,'feasible');assert.equal(a.classify(f,1).state,'feasible');
  // Beyond the reported bound, the reference certifies the strict
  // infeasibility; near boundary still uses fallback.
  const b=a.reject(f);assert.ok(Number.isFinite(b.bound));const negative={...f,yaw:b.moment+b.bound+.005};
  assert.equal(a.reject(negative).rejected,true);assert.equal(r.classify(negative,false).state,'infeasible');
  assert.equal(a.reject({...f,yaw:b.moment+b.bound-1e-8}).rejected,false);
 }
 const f=build(0,1,[0,0]);
 assert.deepEqual(a.reject({...f,feet:[f.feet[0]]}),{rejected:false,checks:0});
 assert.deepEqual(a.reject({...f,feet:[f.feet[0],{...f.feet[1],F:[.5,.3,.8]}]}),{rejected:false,checks:0});
 assert.deepEqual(a.reject({...f,yaw:NaN}),{rejected:false,checks:0});
});
