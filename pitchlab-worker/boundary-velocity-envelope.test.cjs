'use strict';
const assert=require('node:assert/strict'),test=require('node:test');
const a=require('./adapters/boundary-velocity-envelope.cjs'),t=require('./fixtures/boundary-velocity-envelope.cjs'),queue=require('./queue.json');
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a);
function rng(seed){return ()=>{seed=(Math.imul(1664525,seed)+1013904223)>>>0;return seed/4294967296;};}
function unit(r){const x=r()*2-1,y=r()*2-1,z=r()*2-1,n=Math.hypot(x,y,z)||1;return [x/n,y/n,z/n];}
test('O(1) projected envelope matches independent discrete sum over varied integer boundaries',()=>{
 const r=rng(560129);
 for(let i=0;i<2400;i++){
  const n=3+Math.floor(r()*4094),h=Math.pow(10,-6+6*r()),V=.001+20*r(),p=(r()*2-1)*V,q=(r()*2-1)*V;
  let sum=0;for(let k=1;k<=n;k++)sum+=Math.min(V,p+k*h,q+(n-k)*h);
  const got=a.projectedUpper(p,q,h,V,n);
  assert.ok(Math.abs(got-sum)<1e-9*Math.max(1,Math.abs(sum),n*V),JSON.stringify({i,n,h,V,p,q,got,sum}));
 }
});
test('necessary preflight never rejects an independent explicit feasible discrete velocity witness',()=>{
 const r=rng(876901);
 for(let i=0;i<1000;i++){
  const n=3+Math.floor(r()*256),dt=r()<.5?1/240:1/480,V=.2+5*r(),A=1+40*r(),x0=mul(unit(r),10*r()),v0=mul(unit(r),V*r());
  let x=x0,v=v0;
  for(let k=1;k<=n;k++){
   // Construct a *different* discrete family: random acceleration projected
   // into the speed ball. Projection cannot increase distance from v, which
   // already lies in that ball. Verify both finite-difference guards anyway.
   let next=add(v,mul(unit(r),A*dt*r()));
   if(norm(next)>V)next=mul(next,V/norm(next));
   assert.ok(norm(next)<=V+1e-12&&norm(sub(next,v))<=A*dt+1e-12);
   x=add(x,mul(next,dt));v=next;
  }
  const f={n,dt,V,A,x0,xN:x,v0,vN:v,fixedClock:true,fixedEntry:true,fixedExit:true,sameMaterialPoint:true};
  for(const mode of [1,2])assert.equal(a.certify(f,mode).kind,'exact',JSON.stringify({i,mode,f}));
 }
});
test('boundary unknowns, nonfinite, unlocked endpoint and near-limit equality never silently reject or pass',()=>{
 const f=a.makeFixture(t.holdout[0],7);
 assert.equal(a.certify(f,2).reason,'unknown-boundary');
 for(const key of ['fixedClock','fixedEntry','fixedExit','sameMaterialPoint']){
  const z={...f,fixedExit:true,[key]:false};
  assert.equal(a.pipeline(z,2).actualCalls,1);
 }
 assert.equal(a.certify({...f,dt:0},2).kind,'exact');
 assert.equal(a.pipeline({...f,dt:NaN},2).kind,'unknown');
 const edge={...a.makeFixture(t.holdout[2],6)};
 assert.equal(a.certify(edge,2).kind,'exact');assert.equal(a.pipeline(edge,2).kind,'unknown');
 // Exact moment saturation (bang-bang scalar acceleration) with generous
 // speed cap. Both sides of the very small numerical uncertainty fall through.
 const n=20,dt=.01,A=10,V=10,x0=[0,0,0],v0=[0,0,0],vN=[0,0,0],D=A*dt*dt*n*n/4;
 const q={...edge,n,dt,A,V,x0,xN:[D,0,0],v0,vN};
 for(const eps of [-1e-10,0,1e-10])assert.equal(a.certify({...q,xN:[D+eps,0,0]},2).kind,'exact');
 assert.equal(a.certify({...q,xN:[D+1e-3,0,0]},2).reason,'centered-acceleration-moment');
});
test('mirroring, rotating and translating endpoint states preserve preflight decision and exact guard',()=>{
 const rotate=v=>[(v[0]-v[1])/Math.SQRT2,(v[0]+v[1])/Math.SQRT2,-v[2]],translation=[1.4,-.7,.8];
 for(const f of t.holdout)for(let i=0;i<10;i++){
  const s=a.makeFixture(f,i),q={...s,x0:add(rotate(s.x0),translation),xN:add(rotate(s.xN),translation),v0:rotate(s.v0),vN:rotate(s.vN)};
  for(const mode of [1,2])assert.equal(a.certify(s,mode).kind,a.certify(q,mode).kind);
  assert.equal(a.exact(s).kind,a.exact(q).kind);
 }
});
test('holdout parity, preserved true rejects/unknowns, and expensive exact call reduction',()=>{
 for(const cases of [t.training,t.holdout]){
  const sums=[0,1,2].map(mode=>cases.map(f=>a.evaluate({mode},f)));
  for(const arr of sums)for(const v of arr){
   assert.equal(v.ok,true);assert.equal(v.falseReject,0);assert.equal(v.falsePass,0);assert.equal(v.mismatches,0);
  }
  const total=(arr,k)=>arr.reduce((x,y)=>x+y[k],0);
  assert.ok(total(sums[2],'exactCalls')<total(sums[1],'exactCalls'));
  assert.ok(total(sums[2],'exactCalls')<.5*total(sums[0],'exactCalls'));
  assert.ok(total(sums[2],'exactSamples')<.5*total(sums[0],'exactSamples'));
  const rows=sums[2].flatMap(x=>x.rows);
  for(const kind of ['pass','reject','unknown'])assert.ok(rows.some(r=>r.oracle===kind));
  for(const reason of ['centered-acceleration-moment','projected-velocity-envelope','unknown-boundary'])assert.ok(rows.some(r=>r.cert.reason===reason));
 }
});
test('deterministic task fixture, active or exactly-once archived manifest',()=>{
 const f=t.training[0];assert.deepEqual(a.evaluate({mode:2},f),a.evaluate({mode:2},f));
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.seed)).size,t.training.length+t.holdout.length);
 assert.equal(new Set([...t.training,...t.holdout].map(x=>x.id)).size,t.training.length+t.holdout.length);
 const act=queue.tasks.filter(x=>x.id===t.id),done=(queue.completedTasks??[]).filter(x=>x.id===t.id);
 assert.equal(act.length+done.length,1);assert.deepEqual((act[0]??done[0]),t);
 if(act.length)assert.equal(queue.tasks.length,1); // single reviewed admission
 else assert.equal(done.length,1);
});
