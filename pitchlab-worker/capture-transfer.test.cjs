'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {evaluate,step,fromFixture,simulate,desiredPressure}=require('./adapters/capture-transfer.cjs');
const q=require('./fixtures/capture-transfer-generator.cjs').task;
const active=require('./queue.json').tasks.find(x=>x.id===q.id);
if(active)assert.deepEqual(active,q);
const f={id:'independent',com:[.05,.03],velocity:[.45,.12],oldFoot:[0,0],newFoot:[.36,.1],heading:.3,
 halfPatch:[.08,.055],h:.9,tLand:.08,transfer:.3,dwell:.15,slew:6,mu:.85,jerk:80,
 captureTol:.012,nextSpeed:.8,nextRadius:.16};
const prof={midSamples:3,patchFraction:1};
const near=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<=tol,a+' vs '+b);
const nearV=(a,b,tol)=>a.forEach((x,i)=>near(x,b[i],tol));
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),lerp=(a,b,t)=>add(a,mul(sub(b,a),t));
test('analytic affine-CoP step is invariant to evaluation partition and continuous guard',()=>{
 const x=[.07,-.03],v=[.2,.11],u0=[.01,.02],u1=[.19,-.05],T=.34,w=Math.sqrt(9.81/.9);
 const all=step(x,v,u0,u1,T,w,.9);
 for(const n of [2,7,128]){
  let r={x,v},friction=0,jerk=0;
  for(let i=0;i<n;i++){
   r=step(r.x,r.v,lerp(u0,u1,i/n),lerp(u0,u1,(i+1)/n),T/n,w,.9);
   friction=Math.max(friction,r.friction);jerk=Math.max(jerk,r.jerk);
  }
  nearV(r.x,all.x);nearV(r.v,all.v);near(friction,all.friction);near(jerk,all.jerk);
 }
});
test('exact stable-manifold constant pressure propagates velocity rather than overwriting it',()=>{
 const w=Math.sqrt(9.81/.8),u=[.2,.1],offset=[-.08,.06],x=add(u,offset),v=mul(offset,-w),T=.45;
 const r=step(x,v,u,u,T,w,.8),expected=mul(offset,Math.exp(-w*T));
 nearV(sub(r.x,u),expected);nearV(r.v,mul(expected,-w));
 assert.ok(Math.hypot(...r.v)>0);
});
test('affine pressure inverse cancels capture residual only when its pressure is physically available',()=>{
 const c=fromFixture(f),mid=.5,end=desiredPressure(f,c,mid),r=simulate(f,c,mid,end);
 assert.ok(r.error<1e-9);
 const impossible={...f,slew:.5/f.transfer};
 const fail=evaluate(prof,impossible);
 assert.equal(fail.ok,true);assert.equal(fail.ready,false);assert.equal(fail.viable,false);
 assert.equal(fail.reason,'load-slew');assert.equal(fail.plan,null);
});
test('reachable cases and refusal are kept separate, all tested guards satisfied',()=>{
 let ready=0,refused=0,uncaptured=0;
 for(const v of q?[...q.training,...q.holdout]:[f,{...f,slew:1}]){
  const a=evaluate({midSamples:0,patchFraction:0},v),b=evaluate(prof,v);
  assert.ok(a.ok&&b.ok);assert.ok(b.loss<=a.loss);assert.deepEqual(b,evaluate(prof,v));
  if(b.ready)ready++;
  if(!b.viable){refused++;assert.equal(b.plan,null);assert.ok(b.reason);}
  if(b.viable){
   if(!b.ready){uncaptured++;assert.ok(b.reason);assert.equal(b.plan,null);}
   assert.ok(b.offset.every((x,i)=>Math.abs(x)<=v.halfPatch[i]+1e-9));
   assert.ok(b.friction<=v.mu&&b.jerk<=v.jerk&&b.loadSlew<=v.slew+1e-9);
   assert.ok(b.attempts<=21);
  }
 }
 if(q){assert.ok(ready>0);assert.ok(refused>0);assert.ok(uncaptured>0);}
});
test('reflection, rotation and translation of support geometry preserve readiness and loss',()=>{
 const a=evaluate(prof,f);
 const rotate=theta=>v=>[v[0]*Math.cos(theta)-v[1]*Math.sin(theta),v[0]*Math.sin(theta)+v[1]*Math.cos(theta)];
 for(const v of [
  {...f,com:rotate(1.13)(f.com),velocity:rotate(1.13)(f.velocity),oldFoot:rotate(1.13)(f.oldFoot),newFoot:rotate(1.13)(f.newFoot),heading:f.heading+1.13},
  {...f,com:[f.com[0],-f.com[1]],velocity:[f.velocity[0],-f.velocity[1]],oldFoot:[f.oldFoot[0],-f.oldFoot[1]],newFoot:[f.newFoot[0],-f.newFoot[1]],heading:-f.heading},
  {...f,com:add(f.com,[3,-5]),oldFoot:add(f.oldFoot,[3,-5]),newFoot:add(f.newFoot,[3,-5])}
 ]){
  const b=evaluate(prof,v);
  assert.equal(a.ok,b.ok);assert.equal(a.viable,b.viable);assert.equal(a.ready,b.ready);assert.equal(a.reason,b.reason);near(a.loss,b.loss,1e-8);
 }
});
test('invalid parameters and impossible friction are explicit',()=>{
 for(const v of [{...f,h:0},{...f,velocity:[Infinity,0]},{...f,transfer:0},{...f,halfPatch:[0,.1]}])
  assert.equal(evaluate(prof,v).ok,false);
 assert.equal(evaluate({...prof,patchFraction:1.01},f).ok,false);
 const v={...f,com:[1.8,1.7],mu:.1},r=evaluate(prof,v);
 assert.equal(r.viable,false);assert.equal(r.reason,'friction');
});
