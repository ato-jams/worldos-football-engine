'use strict';
// Standalone artificial normalized planar point contact model (no runtime data).
// All loads and forces are nondimensional; coordinates are lengths.
// Each ray contributes (tx,ty,n) with n=1. Inner/outer polygon cones
// bracket the circular friction cone. Required per-foot net F + world
// pressure moments sum x*n, y*n, and yaw sum (x*ty-y*tx).
const eps=1e-7, facets=8;
const cross=(p,f)=>p[0]*f[1]-p[1]*f[0];
function system(f,outer){
 const k=f.feet.length,m=3*k+3,A=[],b=f.feet.flatMap(x=>x.F).concat(f.pressure,f.yaw);
 for(let h=0;h<k;h++){
  const {points,mu}=f.feet[h],r=mu*(outer?1/Math.cos(Math.PI/facets):1);
  for(const p of points)for(let j=0;j<facets;j++){
   const theta=2*Math.PI*(j+(outer?.5:0))/facets,x=r*Math.cos(theta),y=r*Math.sin(theta),v=Array(m).fill(0);
   v.splice(3*h,3,x,y,1);v.splice(3*k,3,p[0],p[1],cross(p,[x,y]));A.push(v);
  }
 }
 return {A,b};
}
// Bland phase-I artificial-variable simplex. LP is feasible only if we can
// explicitly reconstruct a nonnegative ray witness with small residual.
// For infeasible status require dual certificate: each original ray has
// nonpositive y*A and y*b>0. Otherwise report unknown.
function phase1({A,b}){
 const m=b.length,n=A.length,N=n+m,sg=b.map(v=>v<0?-1:1),rhs=b.map(Math.abs),basis=Array.from({length:m},(_,i)=>n+i);
 const T=Array.from({length:m},(_,i)=>A.map(c=>c[i]*sg[i]).concat(Array.from({length:m},(_,j)=>i===j?1:0)));
 let count=0;
 for(;count<2000;count++){
  const cost=j=>j<n?0:1,red=Array.from({length:N},(_,j)=>cost(j)-T.reduce((s,row,i)=>s+cost(basis[i])*row[j],0));
  // Enter first improving variable; choose leaving by lex ratio + Bland.
  const e=red.findIndex((v,j)=>v< -1e-10&&!basis.includes(j));
  if(e<0){
   const w=Array(n).fill(0);
   for(let i=0;i<m;i++)if(basis[i]<n)w[basis[i]]=rhs[i];
   const residual=Math.max(...b.map((x,i)=>Math.abs(x-A.reduce((s,col,j)=>s+col[i]*w[j],0))));
   if(residual<=eps&&w.every(x=>x>=-1e-10))return {state:'feasible',count,residual};
   const y=Array.from({length:m},(_,j)=>sg[j]*T.reduce((s,row,i)=>s+cost(basis[i])*row[n+j],0));
   const dy=y.reduce((s,v,i)=>s+v*b[i],0),worst=Math.max(...A.map(col=>y.reduce((s,v,i)=>s+v*col[i],0)));
   // Approximate dual residual compensated by known sum of ray weights = total normal.
   const normal=b.slice(0,m-3).filter((_,i)=>i%3===2).reduce((s,v)=>s+v,0);
   if(dy>Math.max(0,worst)*normal+eps)return {state:'infeasible',count,residual};
   return {state:'unknown',count,residual};
  }
  let l=-1,r=Infinity;
  for(let i=0;i<m;i++)if(T[i][e]>1e-10){
   const x=rhs[i]/T[i][e];
   if(x<r-1e-10||(Math.abs(x-r)<=1e-10&&(l<0||basis[i]<basis[l]))){l=i;r=x;}
  }
  if(l<0)return {state:'unknown',count,residual:1};
  const p=T[l][e];for(let j=0;j<N;j++)T[l][j]/=p;rhs[l]/=p;
  for(let i=0;i<m;i++)if(i!==l){const q=T[i][e];for(let j=0;j<N;j++)T[i][j]-=q*T[l][j];rhs[i]-=q*rhs[l];}
  basis[l]=e;
 }
 return {state:'unknown',count,residual:1};
}
// Necessary even for OUTER cone. Subtract known moment of net foot force at
// each arbitrary foot center; residual pressure shear cannot exceed
// sum mu*N*sec(pi/facets)*max_vertex_distance_to_center.
// This is not a sufficient traction condition; LP fallback mandatory.
function reject(f){
 let centerMoment=0,cap=0;
 for(const x of f.feet){
  const c=[0,1].map(i=>x.points.reduce((s,p)=>s+p[i],0)/x.points.length);
  centerMoment+=cross(c,x.F);cap+=x.mu*x.F[2]/Math.cos(Math.PI/facets)*Math.max(...x.points.map(p=>Math.hypot(p[0]-c[0],p[1]-c[1])));
 }
 return Math.abs(f.yaw-centerMoment)>cap+eps;
}
function classify(f,fast){
 if(fast&&reject(f))return {state:'infeasible',solves:0,pivots:0};
 const a=phase1(system(f,false));
 if(a.state==='feasible')return {state:'feasible',solves:1,pivots:a.count};
 const b=phase1(system(f,true));
 return {state:b.state==='infeasible'?'infeasible':'unknown',solves:2,pivots:a.count+b.count};
}
function rng(s){return ()=>{s=(Math.imul(s,1664525)+1013904223)>>>0;return s/2**32;};}
function make(spec){
 const rand=rng(spec.seed),out=[];
 for(let j=0;j<50;j++){
  const phi=rand()*2*Math.PI,offset=[rand()-.5,rand()-.5],twist=spec.family?1.3:0.5,k=j%4?2:1,feet=[],pressure=[0,0];let yaw=0;
  for(let i=0;i<k;i++){
   const a=.04+.08*rand(),b=.03+.06*rand(),center=[(.5-i)*.4,(rand()-.5)*.3],mu=.2+.7*rand(),F=[0,0,0];
   const points=[[-a,-b],[-a,b],[a,b],[a,-b]].map(([x,y])=>[x+center[0],y+center[1]]).map(([x,y])=>[x*Math.cos(phi)-y*Math.sin(phi)+offset[0],x*Math.sin(phi)+y*Math.cos(phi)+offset[1]]);
   const total=.15+.7*rand();
   for(const p of points){
    const n=total/4,ang=rand()*2*Math.PI,r=mu*n*.7*rand(),x=r*Math.cos(ang),y=r*Math.sin(ang); F[0]+=x;F[1]+=y;F[2]+=n;
    pressure[0]+=p[0]*n;pressure[1]+=p[1]*n;yaw+=cross(p,[x,y]);
   }
   feet.push({points,mu,F});
  }
  // Known inner cone feasible from positive normal/low shear. Infeasible
  // large alternating yaw at fixed net force, pressure; other cases close
  // to torque boundary/offset pressure require LP, not guessed.
  const known=j%5===0?'feasible':j%5===1?'infeasible':'unknown';
  if(j%5===1)yaw+=(j%2?1:-1)*2.2;
  if(j%5===2)yaw+=(rand()-.5)*twist*.24;
  if(j%5===3){pressure[0]+=.3;pressure[1]-=.15;}
  if(j%5===4)yaw+=(rand()-.5)*twist*.45;
  out.push({feet,pressure,yaw,known});
 }
 return out;
}
function evaluate(profile,spec){
 let falseAccept=0,falseReject=0,oracleMismatch=0,parity=0,solves=0,pivots=0,rejects=0;
 const counts={feasible:0,infeasible:0,unknown:0};
 for(const f of make(spec)){
  const ref=classify(f,false),v=profile.mode?classify(f,true):ref;
  counts[v.state]++;solves+=v.solves;pivots+=v.pivots;rejects+=v.solves===0?1:0;parity+=v.state!==ref.state?1:0;
  falseAccept+=v.state==='feasible'&&f.known==='infeasible'?1:0;
  falseReject+=v.state==='infeasible'&&f.known==='feasible'?1:0;
  oracleMismatch+=f.known!=='unknown'&&v.state!==f.known?1:0;
 }
 return {ok:!falseAccept&&!falseReject&&!parity&&!oracleMismatch,loss:(solves*100+pivots+50*(profile.mode?1:0))/1000,counts,solves,pivots,rejects,parity,falseAccept,falseReject,oracleMismatch};
}
module.exports={system,phase1,reject,classify,make,evaluate};
