'use strict';
const {test}=require('node:test'),assert=require('node:assert/strict');
const M=require('./adapters/stop-duration-map.cjs');
const EPS=1e-9;
// Independent boundary-condition basis, no use of reduced coefficients.
function basis(f,n,k){
 const t=(k+(k%2?f.clockSkew:0))*f.dt,T=(n+(n%2?f.clockSkew:0))*f.dt,s=t/T;
 const v=f.v*T,a=f.a*T*T,D=v/2+a/12+f.offset;
 return f.x+v*s*(1-s)**3*(1+3*s)+a/2*s*s*(1-s)**3+D*s**3*(10-15*s+6*s*s);
}
const center={x:.15,v:1.25,a:-11,priorV:1.27,dt:1/240,plane:.17,planeV:.12,offset:0,accelCap:80,orientation:1,clockSkew:0};
function referenceSamples(f,n){
 const p=Array.from({length:n+1},(_,k)=>basis(f,n,k));
 const t=Array.from({length:n+1},(_,k)=>M.time(f,n,k));
 let pv=f.priorV;const out=[];
 for(let k=0;k<=n;k++){
  out.push({kind:'clearance',k,residual:-f.orientation*(f.plane+f.planeV*t[k]-p[k])});
  if(k){const vel=(p[k]-p[k-1])/(t[k]-t[k-1]);out.push({kind:'acceleration',k,residual:Math.abs((vel-pv)/(t[k]-t[k-1]))-f.accelCap});pv=vel;}
 }
 return out;
}
test('reduced quartic equals independently constructed PVA on every sample',()=>{
 for(const f of [center,{...center,v:-3,a:45,x:-20},{...center,v:0,a:0,priorV:0},{...center,v:1.9,a:95,dt:1/512}]){
  for(const n of [3,5,12,28,45,79,512]){
   const R=M.reference(f,n),C=M.reduced(f,n);
   for(let k=0;k<=n;k++){
    const u=k/n;
    assert.ok(Math.abs(M.poly(R.c,u)-basis(f,n,k))<2e-10);
    assert.ok(Math.abs(M.poly(C,u)-basis(f,n,k))<2e-10);
   }
   assert.ok(Math.abs(M.poly(C.map((c,i)=>c*i).slice(1),1))<2e-10);
   assert.ok(Math.abs(M.poly(C.map((c,i)=>c*i*(i-1)).slice(2),1))<2e-10);
  }
 }
});
test('strict sampled witness, full map parity, and independent basis holdout',()=>{
 const cases=[];for(const family of [0,1])for(let i=0;i<36;i++)cases.push({seed:533931+Math.imul(61879,i)+family*36310279,family});
 let count=0,fast=0,fallback=0,near=0;
 for(const rec of cases)for(let j=0;j<16;j++){
  const {f,durations}=M.fixture(rec,j),base=M.map(f,durations,0);
  for(const mode of [1,2]){
   const stats=M.work(),trial=M.map(f,durations,mode,stats);
   assert.deepEqual(trial.admissible,base.admissible);assert.deepEqual(trial.unresolved,base.unresolved);assert.equal(trial.shortest,base.shortest);
   fast+=stats.fastReject;fallback+=stats.unsupported;near+=stats.nearBoundary;
   for(const y of trial.rows){
    count++;
    if(y.label==='unknown')continue;
    const oracle=referenceSamples(f,y.n);
    const tolerance=2e-7; // cancellation in acceleration at large offsets
    if(y.label==='reject'){
     const w=oracle.find(x=>x.k===y.k&&x.kind===y.kind);
     assert.ok(w&&w.residual>EPS-tolerance);
     assert.ok(Math.abs(w.residual-y.residual)<tolerance);
     assert.ok(y.residual>EPS);
    }else assert.ok(oracle.every(x=>x.residual<=EPS+tolerance));
   }
  }
 }
 assert.ok(count>40000&&fast>1000&&fallback>1000&&near>0);
});
test('unknown inputs, biased endpoints, nonuniform timestamps and start sample',()=>{
 const durations=[3,4,5,12,25,60,78];
 for(const f of [{...center,offset:.03},{...center,clockSkew:.12},{...center,accelCap:-1},{...center,priorV:NaN},{...center,orientation:0},{...center,plane:center.x-.0001}]){
  const a=M.map(f,durations,0);
  for(const mode of [1,2]){
   const w=M.work(),b=M.map(f,durations,mode,w);
   assert.deepEqual(a.rows.map(x=>x.label),b.rows.map(x=>x.label));
   if(f.offset||f.clockSkew){assert.equal(w.unsupported,durations.length);assert.equal(w.fastReject,0);}
   if(f.accelCap<0||!Number.isFinite(f.priorV)||!f.orientation)assert.ok(b.rows.every(x=>x.label==='unknown'));
  }
 }
});
test('reflection/translation of scalar coordinate and boundary epsilon',()=>{
 const f={...center,x:0,plane:.29},g={...f,x:0,plane:-f.plane,v:-f.v,a:-f.a,priorV:-f.priorV,planeV:-f.planeV,orientation:-f.orientation};
 const durations=Array.from({length:77},(_,k)=>k+3);
 for(const mode of [0,1,2])assert.deepEqual(M.map(f,durations,mode).admissible,M.map(g,durations,mode).admissible);
 // For v=a=priorV=0, plane clearance entirely determined by EPS.
 for(const delta of [-EPS*16,-EPS*2,-EPS*.5,0,EPS*.5,EPS*16]) {
  const h={...center,x:0,plane:delta,planeV:0,v:0,a:0,priorV:0};
  for(const mode of [0,1,2]){
   const w=M.work(),row=M.classify(h,12,mode,w);
   assert.equal(row.label,delta<-EPS?'reject':'pass');
   if(Math.abs(delta)<EPS*8)assert.equal(w.fastReject,0);
  }
 }
 // First sampled velocity used before acceleration is independent of v0.
 const bad={...center,x:0,plane:100,planeV:0,v:0,a:0,priorV:.9,accelCap:10};
 for(const mode of [0,1,2])assert.equal(M.classify(bad,25,mode).k,1);
});
test('mode loss and guards deterministic on independent workload',()=>{
 for(const rec of [{seed:211713,family:0},{seed:28333312,family:1}]){
  for(const mode of [0,1,2]){
   const a=M.evaluate({mode},rec);assert.equal(a.ok,true);
   assert.deepEqual(a,M.evaluate({mode},structuredClone(rec)));
   if(mode===0)assert.equal(a.loss,1);
   assert.equal(a.durationPairs,320);
  }
 }
});
