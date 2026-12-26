'use strict';
const assert=require('node:assert/strict'),test=require('node:test'),{scope,edges,solve,optimum,value,cases,torsion}=require('./adapters/point-couple-matching.cjs');
const DOT=(a,b)=>a[0]*b[0]+a[1]*b[1],CROSS=(a,b)=>a[0]*b[1]-a[1]*b[0],M=(a,s)=>[s*a[0],s*a[1]],ADD=(a,b)=>[a[0]+b[0],a[1]+b[1]];
// Independent friction circle check: bisection on a signed increment.
// This reference makes no use of the candidate quadratic cap routine.
function capBisection(a,b,d,mu){
 let lo=0,hi=2*mu*Math.max(a.n,b.n)+1;
 for(let i=0;i<70;i++){let x=(lo+hi)/2;
  if(Math.hypot(...ADD(a.t,M(d,x)))<=mu*a.n+1e-13&&Math.hypot(...ADD(b.t,M(d,-x)))<=mu*b.n+1e-13)lo=x;else hi=x;
 }return lo;
}
// Enumerate every disjoint matching without memoization, including skipping
// endpoints and zero edges. Independently compute maximum torque.
function brute(a,mu,sign){
 const Q=a.map((p,j)=>a.map((q,k)=>{
  if(k<=j||p.n<1e-10||q.n<1e-10)return 0;
  const dx=p.p[0]-q.p[0],dy=p.p[1]-q.p[1],l=Math.hypot(dx,dy);
  return l<1e-10?0:l*capBisection(p,q,[-sign*dy/l,sign*dx/l],mu);
 }));
 function enumerate(left){
  if(!left.length)return 0;
  let j=left[0],tail=left.slice(1),best=enumerate(tail);
  for(let i=0;i<tail.length;i++)best=Math.max(best,Q[j][tail[i]]+enumerate(tail.filter((v,k)=>k!==i)));
  return best;
 }
 return enumerate(a.map((p,j)=>j));
}
function audit(f,w){
 // Independent checks using supplied exact normals and original first moment.
 const N=f.feet.flat().reduce((s,p)=>s+p.n,0),P=f.feet.flat().reduce((s,p)=>ADD(s,M(p.p,p.n/N)),[0,0]),T=f.feet.flat().reduce((s,p)=>ADD(s,p.t),[0,0]);
 const h=.9,com=ADD(P,M(T,h/N));let F=[0,0,0],Mom=[0,0,0],yaw=0;
 for(let i=0;i<w.witness.length;i++){
  let old=f.feet[i].reduce((s,p)=>ADD(s,p.t),[0,0]),cur=[0,0];
  for(let j=0;j<w.witness[i].length;j++){
   const p=w.witness[i][j],b=f.feet[i][j]; assert.equal(p.n,b.n);assert.deepEqual(p.p,b.p);
   assert(Math.hypot(...p.t)<=f.mu*p.n+1e-7);cur=ADD(cur,p.t);
   F[0]+=p.t[0];F[1]+=p.t[1];F[2]+=p.n;
   const rx=p.p[0]-com[0],ry=p.p[1]-com[1];Mom[0]+=ry*p.n+h*p.t[1];Mom[1]+=-h*p.t[0]-rx*p.n;Mom[2]+=rx*p.t[1]-ry*p.t[0];yaw+=CROSS(p.p,p.t);
  }assert(Math.hypot(cur[0]-old[0],cur[1]-old[1])<1e-7);
 }
 assert(Math.hypot(F[0]-T[0],F[1]-T[1],F[2]-N)<1e-7&&Math.hypot(Mom[0],Mom[1])<1e-7);
 assert(Math.abs(yaw-w.applied)<1e-7);
}
test('disjoint-pair DP equals exhaustive matching with independent circle bisection both signs',()=>{
 for(const f of cases({seed:93577711,family:2,count:60})){
  if(!scope(f))continue;
  let base=torsion(f.feet);
  for(const sign of [-1,1]){
   const q={...f,request:base+sign*1e4};
   let o=solve(q,2);const b=f.feet.reduce((s,a)=>s+brute(a,f.mu,sign),0);
   assert(Math.abs(o.available-b)<1e-7,JSON.stringify({available:o.available,b}));
   audit(q,o);
  }
 }
});
test('hard guards, old exact path, and distinct artificial positive/negative/near-zero targets',()=>{
 let better=0;
 for(const f of cases({seed:28398131,family:1,count:300})){
  const a=solve(f,0);for(const mode of [1,2]){
   let b=solve(f,mode);assert.equal(b.state,a.state);
   if(a.state==='unknown')continue;
   audit(f,b);assert(b.residual<=a.residual+1e-8);
   if(a.residual<1e-10)assert.deepEqual(b.witness,a.witness);
   if(b.residual<a.residual-1e-8)better++;
  }
 }assert(better>0);
});
test('relative yaw correct under reflection, translation, rotation and foot exchange',()=>{
 for(const f of cases({seed:13317749,family:2,count:40})){
  const a=solve(f,2);if(a.state==='unknown')continue;
  const T=f.feet.flat().reduce((s,p)=>ADD(s,p.t),[0,0]),d=[3,-2],angle=.53,c=Math.cos(angle),s=Math.sin(angle);
  for(const mirror of [1,-1]){
   const rot=v=>[c*v[0]-s*mirror*v[1],s*v[0]+c*mirror*v[1]];
   const g={...f,request:mirror*f.request+CROSS(d,rot(T)),feet:f.feet.slice().reverse().map(a=>a.map(p=>({p:ADD(d,rot(p.p)),n:p.n,t:rot(p.t)})))};
   let b=solve(g,2);assert.equal(b.state,'witness');assert(Math.abs(a.residual-b.residual)<1e-7);audit(g,b);
  }
 }
});
test('missing pressure, non-planar, nonfinite, excess vertex friction and zero total fail closed',()=>{
 const f=cases({seed:73,count:1})[0];
 for(const b of [{...f,knownPressure:false},{...f,flat:false},{...f,mu:NaN},{...f,feet:[[],[]]},{...f,feet:[[{p:[0,0],t:[10,0],n:0}],[]]}])assert.equal(solve(b,2).state,'unknown');
});
