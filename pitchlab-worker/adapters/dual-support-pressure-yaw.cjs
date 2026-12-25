'use strict';
// Necessary dual-support yaw torque bound for fixed aggregate pressure
// moment Q and known per-foot horizontal/vertical force on a shared plane.
// Let N_i>0, r_i=F_i.xy/N_i, R=total horizontal/total vertical.
// Write shear t_ij=n_ij*r_i+u_ij; each sum_j u_ij=0.
// Under the outer octagon, sum_j |u_ij|^2/n_ij <= N_i*(muOuter_i^2-|r_i|^2).
// For each pressure centroid b_i=E[p_ij], enclosing disk (c_i,radius_i),
// sum_j n_ij|p_ij-b_i|^2 <= N_i*(radius_i^2-|b_i-c_i|^2).
// Jensen over both feet and sum N_i*b_i=Q gives the usable V upper bound:
// V <= sum N_i*radius_i^2 - |Q-sum N_i*c_i|^2/N.
// Base moment is cross(Q,R)+sum_i cross(N_i*b_i,r_i-R).
// Bound the latter's difference from cross(N_i*c_i,r_i-R) by
// sum_i N_i*radius_i*|r_i-R|. (Near-common ratios only; otherwise fallback.)
// Residual yaw sum cross(p_ij-b_i,u_ij) <= sqrt(V*S) by Cauchy-Schwarz.
// Also bound by separate foot variance maxima; retain the minimum.
// Strict rejection only, ambiguity stays with existing inner/outer LP.
const ref=require('./coupled-contact-yaw-cone.cjs');
const old=require('./pressure-conditioned-yaw.cjs');
const outer=1/Math.cos(Math.PI/8);
const cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const d2=(a,b)=>(a[0]-b[0])**2+(a[1]-b[1])**2;
const finite=x=>typeof x==='number'&&Number.isFinite(x);
function reject(f){
 if(!Array.isArray(f?.feet)||f.feet.length!==2||!Array.isArray(f.pressure)||f.pressure.length!==2||
 ![...f.pressure,f.yaw].every(finite)||f.pressure.some(v=>Math.abs(v)>50)||Math.abs(f.yaw)>50)return {rejected:false,checks:0};
 const items=[];
 for(const x of f.feet){
  if(!Array.isArray(x?.F)||x.F.length!==3||!x.F.every(finite)||!finite(x.mu)||x.mu<0||x.mu>1.5||
  x.F[2]<.02||x.F[2]>5||!Array.isArray(x.points)||x.points.length<3||x.points.length>12||
  !x.points.every(p=>Array.isArray(p)&&p.length===2&&p.every(v=>finite(v)&&Math.abs(v)<=8)))return {rejected:false,checks:0};
  const N=x.F[2],r=x.F.slice(0,2).map(v=>v/N),c=[0,1].map(k=>x.points.reduce((s,p)=>s+p[k],0)/x.points.length);
  const radius2=Math.max(...x.points.map(p=>d2(p,c))),delta=(outer*x.mu)**2-d2(r,[0,0]);
  items.push({N,r,c,radius2,delta});
 }
 const N=items.reduce((s,x)=>s+x.N,0),R=[0,1].map(k=>items.reduce((s,x)=>s+x.N*x.r[k],0)/N);
 if(items.some(x=>d2(x.r,R)>.0025))return {rejected:false,checks:0};
 // Fixed bounded artificial normalized units, conservatively enlarged
 // bounds to avoid uncertain float comparisons at the boundary.
 const guard=1e-7*(1+N+Math.abs(f.yaw)+Math.abs(f.pressure[0])+Math.abs(f.pressure[1]));
 if(items.some(x=>x.delta < -guard))return {rejected:true,checks:2};
 const q=[0,1].map(k=>items.reduce((s,x)=>s+x.N*x.c[k],0));
 const v=items.reduce((s,x)=>s+x.N*x.radius2,0)-d2(q,f.pressure)/N;
 if(v < -guard)return {rejected:true,checks:2};
 const S=items.reduce((s,x)=>s+x.N*Math.max(0,x.delta+guard),0);
 let moment=cross(f.pressure,R),correction=0,independent=0;
 for(const x of items){
  const diff=x.r.map((u,k)=>u-R[k]);moment+=x.N*cross(x.c,diff);
  correction+=x.N*Math.sqrt(x.radius2*d2(diff,[0,0]));
  independent+=x.N*Math.sqrt(x.radius2*Math.max(0,x.delta+guard));
 }
 const bound=correction+Math.min(Math.sqrt(Math.max(0,v+guard)*S),independent)+guard;
 return {rejected:Math.abs(f.yaw-moment)>bound,checks:2,bound,moment};
}
function rng(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};}
function make(spec){
 const r=rng(spec.seed),rows=[];
 for(let j=0;j<40;j++){
  const phi=r()*Math.PI*2,co=Math.cos(phi),si=Math.sin(phi),c=[(r()-.5)*2,(r()-.5)*2],feet=[],pressure=[0,0];let yaw=0;
  const mu=.30+.50*r(),ang=r()*2*Math.PI,magnitude=mu*(.6+.27*r()),ratio=[magnitude*Math.cos(ang),magnitude*Math.sin(ang)];
  for(let i=0;i<2;i++){
   const a=.045+.09*r(),b=.03+.045*r(),N=.25+.6*r(),off=(i-.5)*(.21+.15*r());
   const local=[[-a,-b],[-a,b],[a,b],[a,-b]];
   // Alternate trapezoid in independent family / mirrored orientation.
   if(spec.family&&j%3===1)local[0][0]*=.65;
   const points=local.map(([x,y])=>[c[0]+co*x-si*(y+off),c[1]+si*x+co*(y+off)]);
   const ns=j%4===0?[.25,.25,.25,.25]:j%4===1?[.012,.018,.41,.56]:j%4===2?[.003,.012,.012,.973]:[.05,.12,.21,.62];
   const rr=ratio.map((v,k)=>v+(j%13===12?(.10*i*(k===0?1:-1)):((r()-.5)*.007)));
   // Below inradius of inner cone for all known positives. Known cases
   // do not include the deliberately unequal-ratio negative control.
   const F=[rr[0]*N,rr[1]*N,N];
   points.forEach((p,k)=>{const n=N*ns[k];pressure[0]+=p[0]*n;pressure[1]+=p[1]*n;yaw+=n*cross(p,rr);});
   feet.push({points,F,mu});
  }
  const known=j%5===0&&j%13!==12?'feasible':null;
  if(!known)yaw+=(j%2?-1:1)*(.025+r()*(spec.family?.15:.12));
  rows.push({feet,pressure,yaw,known});
 }
 return rows;
}
function evalOne(f,mode){
 if(ref.reject(f))return {state:'infeasible',solves:0,pivots:0,checks:0,newSkip:false};
 if(old.reject(f).rejected)return {state:'infeasible',solves:0,pivots:0,checks:0,newSkip:false};
 const q=mode?reject(f):{rejected:false,checks:0};
 if(q.rejected)return {state:'infeasible',solves:0,pivots:0,checks:q.checks,newSkip:true};
 return {...ref.classify(f,false),checks:q.checks,newSkip:false};
}
function evaluate(profile,spec){
 let solves=0,pivots=0,checks=0,newSkips=0,parity=0,falseAccept=0,falseReject=0,knownFeasible=0;
 const counts={feasible:0,infeasible:0,unknown:0};
 for(const f of make(spec)){
  const b=ref.classify(f,false),out=evalOne(f,profile.mode);
  counts[out.state]++;solves+=out.solves;pivots+=out.pivots;checks+=out.checks;newSkips+=Number(out.newSkip);
  parity+=Number(out.state!==b.state);
  falseAccept+=Number(out.state==='feasible'&&b.state!=='feasible');falseReject+=Number(out.state==='infeasible'&&b.state!=='infeasible');
  knownFeasible+=Number(f.known==='feasible'&&out.state!=='feasible');
 }
 return {ok:!parity&&!falseAccept&&!falseReject&&!knownFeasible,
 loss:(100*solves+pivots+12*checks)/1000,counts,solves,pivots,checks,newSkips,parity,falseAccept,falseReject,knownFeasible};
}
module.exports={reject,make,classify:evalOne,evaluate};
