'use strict';
const assert=require('node:assert/strict'),test=require('node:test');
const a=require('./adapters/capture-joint-reachability.cjs'),t=require('./fixtures/capture-joint-reachability.cjs'),queue=require('./queue.json');
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a),dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
function rng(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function unit(r){const a=r()*Math.PI*2;return [Math.cos(a),Math.sin(a)];}
test('absolute arithmetic sum matches explicit independent coefficient sum, including signs and ties',()=>{
 const r=rng(921717);
 for(let i=0;i<2500;i++){
  const n=2+Math.floor(r()*2000),step=i%7===0?0:(r()-.5)*3,first=i%3===0?-step*Math.floor(r()*n):(r()-.5)*n*2;
  let expect=0;for(let j=0;j<n;j++)expect+=Math.abs(first+j*step);
  assert.ok(Math.abs(a.sumAbs(first,step,n)-expect)<1e-10*Math.max(1,expect));
 }
});
test('exact convex polygon vertices remain enclosed by independent mixed projections including sampled speed caps',()=>{
 const r=rng(724919);
 for(let i=0;i<350;i++){
  const n=2+Math.floor(r()*28),dt=.002+r()*.02,A=i%7===0?0:.01+r()*6,V=.03+r()*2,v=(2*r()-1)*V,p=(r()-.5)*3,t=.12+r()*.4;
  const ref=a.polyReach(p,v,A,V,dt,n).poly;assert.ok(ref.length>0);
  for(let j=0;j<6;j++){
   const wp=(r()-.5)*3,wc=(r()-.5)*3,g=a.scalarOuter(p,v,A,V,dt,n,t,wp,wc);
   for(const [x,w] of ref){const z=wp*x+wc*(x+t*w);assert.ok(z>=g.lo-1e-9&&z<=g.hi+1e-9,JSON.stringify({i,j,n,z,g}));}
  }
 }
});
test('position and capture each individually reachable but not simultaneously; signed mixed projection proves it',()=>{
 for(const f of t.holdout.slice(0,8))for(const view of [3,10]){
  const s=a.makeFixture(f,view);
  assert.equal(a.certify(s,1).kind,'exact');assert.equal(a.certify(s,2).reason,'coupled-projection');
  assert.equal(a.exact(s).kind,'reject');
 }
});
test('independent feasible 2D acceleration and sampled speed sequences are never rejected',()=>{
 const r=rng(381725);
 for(let i=0;i<1600;i++){
  const n=2+Math.floor(r()*100),dt=[1/120,1/240,1/480][i%3],A=.2+5*r(),V=.1+3*r(),p0=mul(unit(r),2*r()),v0=mul(unit(r),V*r()),height=.35+.8*r(),g=9.81;
  let x=p0,v=v0;
  for(let k=0;k<n;k++){
   let w=add(v,mul(unit(r),A*dt*r()));if(norm(w)>V)w=mul(w,V/norm(w));
   const acc=norm(sub(w,v))/dt;assert.ok(acc<=A+1e-11&&norm(w)<=V+1e-12);
   x=add(x,mul(add(v,w),dt/2));v=w;
  }
  const capture=add(x,mul(v,Math.sqrt(height/g))),center=mul(add(x,capture),.5),axis=unit(r),axes=[axis,[-axis[1],axis[0]]],half=axes.map(u=>Math.abs(dot(sub(capture,x),u))/2+1e-5),mass=60,mu=.5;
  const f={...a.makeFixture(t.holdout[0],0),p:p0,v:v0,center,axes,half,n,dt,height,g,mass,mu,commandA:A,normalUpper:(A+1)*mass/mu,dragUpper:0,V};
  for(const mode of [1,2])assert.equal(a.certify(f,mode).kind,'exact',JSON.stringify({i,f,x,capture}));
 }
});
test('force and drag upper bound, speed saturation, zero acceleration and unknown boundary contracts',()=>{
 const f=a.makeFixture(t.holdout[0],9);
 assert.ok(Math.abs(a.accelBound({...f,mass:50,mu:.5,normalUpper:200,commandA:5,dragUpper:.3})-2.3)<1e-12);
 assert.ok(Math.abs(a.accelBound({...f,mass:50,mu:.5,normalUpper:200,commandA:1,dragUpper:.3})-1.3)<1e-12);
 const g=a.makeFixture(t.holdout[0],4);assert.equal(a.certify(g,2).kind,'reject');
 for(const flag of ['actualState','fixedClock','fixedHorizon','trapezoidalUpdate','knownForceBound','knownDragBound','knownSpeedBound','fixedSupportRegion','fixedCaptureHeight','sameProxy']){
  const q={...g,[flag]:false};assert.equal(a.certify(q,2).reason,'unknown-premise');assert.equal(a.pipeline(q,2).actualCalls,1);
 }
 const edge=a.makeFixture(t.holdout[0],5);assert.equal(a.certify(edge,2).kind,'exact');assert.equal(a.exact(edge).kind,'unknown');
 for(const bad of [{...g,n:0},{...g,V:-1},{...g,dragUpper:NaN},{...g,dt:Infinity},{...g,height:0}]){
  assert.equal(a.certify(bad,2).kind,'exact');assert.equal(a.pipeline(bad,2).kind,'unknown');
 }
});
test('mirror, rotation and translation preserve exact and necessary classification',()=>{
 const r=([x,y])=>[(x-y)/Math.SQRT2,-(x+y)/Math.SQRT2],p=x=>add(r(x),[1.1,-.6]);
 // Few representative seeds; full independent heldout matrix below.
 for(const f of t.holdout.slice(0,3))for(let view=0;view<14;view++){
  const s=a.makeFixture(f,view),q={...s,p:p(s.p),v:r(s.v),center:p(s.center),axes:s.axes.map(r)};
  assert.equal(a.exact(s).kind,a.exact(q).kind);for(const mode of [1,2])assert.equal(a.certify(s,mode).kind,a.certify(q,mode).kind);
 }
});
test('independent train/holdout exact classification preserved; coupled projections reduce exact work beyond separate axes',()=>{
 for(const cases of [t.training,t.holdout]){
  const base=cases.map(f=>a.evaluate({mode:1},f)),joint=cases.map(f=>a.evaluate({mode:2},f));
  for(const arr of [base,joint])for(const q of arr){assert.equal(q.ok,true);assert.equal(q.falseReject,0);assert.equal(q.falsePass,0);assert.equal(q.mismatches,0);}
  const sum=(arr,k)=>arr.reduce((x,y)=>x+y[k],0);
  assert.ok(sum(joint,'exactCalls')<sum(base,'exactCalls'));assert.ok(sum(joint,'exactCalls')<.4*cases.length*14);
  assert.ok(sum(joint,'exactSamples')<sum(base,'exactSamples'));
  const rows=joint.flatMap(x=>x.rows);
  for(const kind of ['pass','reject','unknown'])assert.ok(rows.some(r=>r.oracle===kind));
  for(const reason of ['individual-projection','coupled-projection','unknown-premise','initial-speed'])assert.ok(rows.some(r=>r.cert.reason===reason));
 }
});
test('deterministic and distinct synthetic fixtures, exact manifest active or archived once',()=>{
 assert.deepEqual(a.evaluate({mode:2},t.training[0]),a.evaluate({mode:2},t.training[0]));
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.seed)).size,t.training.length+t.holdout.length);
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.id)).size,t.training.length+t.holdout.length);
 const act=queue.tasks.filter(x=>x.id===t.id),done=(queue.completedTasks??[]).filter(x=>x.id===t.id);assert.equal(act.length+done.length,1);assert.deepEqual(act[0]??done[0],t);if(act.length)assert.equal(queue.tasks.length,1);
});
