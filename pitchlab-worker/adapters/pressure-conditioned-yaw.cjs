'use strict';
// Independent public refinement of the existing planar contact-cone
// screening. One loaded foot only, with fixed net shear F, N, pressure
// first moments pN and requested yaw. Outer octagonal cone of the
// reference has |t|<=mu*sec(pi/8)*n. No sufficient feasibility assertion.
// For pbar=pN/N, r=F/N, u_j=t_j-n_j*r:
//   sum u_j=0, sum |u_j|^2/n_j <= N*(muOuter^2-|r|^2).
// Relative yaw about pbar is sum cross(p_j-pbar,u_j); Cauchy-Schwarz
// gives |yaw-cross(pbar,F)|^2 <= N^2*(muOuter^2-|r|^2)*variance.
// Any disk enclosing all points with centre o gives
// variance=E|p-pbar|^2=E|p-o|^2-|pbar-o|^2 <= R^2-|pbar-o|^2.
// This is a strict necessary rejection only. Boundary and multi-foot
// cases fall through. No protected data, code or game runtime.
const reference=require('./coupled-contact-yaw-cone.cjs');
const cap8=1/Math.cos(Math.PI/8);
const finite=x=>typeof x==='number'&&Number.isFinite(x);
const cross=(a,b)=>a[0]*b[1]-a[1]*b[0];
const d2=(a,b)=>(a[0]-b[0])**2+(a[1]-b[1])**2;
function reject(f){
 if(!Array.isArray(f?.feet)||f.feet.length!==1||!Array.isArray(f.pressure)||f.pressure.length!==2)return {rejected:false,checks:0};
 const x=f.feet[0];if(!Array.isArray(x?.points)||!x.points.every(p=>Array.isArray(p)&&p.length===2)||!Array.isArray(x.F)||x.F.length!==3)return {rejected:false,checks:0};
 const p=x.points,N=x.F[2],F=x.F.slice(0,2),mu=x.mu;
 if(![N,...F,...f.pressure,f.yaw,mu,...p.flat()].every(finite)||N<.02||N>5||mu<0||mu>1.5||p.length<3||p.length>12||p.flat().some(v=>Math.abs(v)>8))return {rejected:false,checks:0};
 const pbar=f.pressure.map(v=>v/N),ctr=[0,1].map(k=>p.reduce((s,a)=>s+a[k],0)/p.length),centres=[ctr];
 // Centroid disc is enclosing for arbitrary footprint; for a rectangle
 // its radius gives the exact second-moment identity. No shape assumption.
 let variance=Infinity;
 for(const o of centres)variance=Math.min(variance,Math.max(...p.map(a=>d2(o,a)))-d2(o,pbar));
 const residual=mu*mu*cap8*cap8-(F[0]*F[0]+F[1]*F[1])/(N*N);
 // Fixed normalized artificial domain. Roundoff slack on both necessary
 // bounds; an ambiguous variance/shear boundary must not be rejected.
 const guard=1e-8*(1+Math.abs(pbar[0])+Math.abs(pbar[1])+Math.abs(f.yaw)+N+Math.abs(mu));
 if(variance < -guard||residual < -guard)return {rejected:true,checks:centres.length};
 const bound=N*Math.sqrt(Math.max(0,variance+guard)*Math.max(0,residual+guard));
 return {rejected:Math.abs(f.yaw-cross(pbar,F))>bound+guard,checks:centres.length,bound};
}
function rng(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/2**32;};}
function make(spec){
 const r=rng(spec.seed),rows=[];
 for(let j=0;j<50;j++){
  const phi=r()*2*Math.PI,c=[(r()-.5)*2,(r()-.5)*2],co=Math.cos(phi),si=Math.sin(phi);
  const k=j%5===4?2:1,feet=[],pressure=[0,0];let yaw=0;
  for(let i=0;i<k;i++){
   const a=.04+r()*.11,b=.025+r()*.06,mu=.25+r()*.65,N=.30+r()*.65;
   const points=[[-a,-b],[-a,b],[a,b],[a,-b]].map(p=>[c[0]+i*.3+co*p[0]-si*p[1],c[1]+si*p[0]+co*p[1]]);
   const ns=j%4===0?[.25,.25,.25,.25]:j%4===1?[.02,.03,.4,.55]:j%4===2?[.004,.005,.007,.984]:[.17,.09,.34,.4];
   let F=[0,0,N];const ang=r()*2*Math.PI;
   for(let h=0;h<points.length;h++){
    const n=N*ns[h],p=points[h],d=(spec.family?.75:.84)*r()*mu;
    const t=[d*n*Math.cos(ang+(r()-.5)*.2),d*n*Math.sin(ang+(r()-.5)*.2)];
    F[0]+=t[0];F[1]+=t[1];pressure[0]+=p[0]*n;pressure[1]+=p[1]*n;yaw+=cross(p,t);
   }
   feet.push({points,mu,F});
  }
  // Known-feasible unmodified subset has shear below the inradius
  // of the inner octagon. Other yaw goals vary independently of the
  // bound. The separate baseline bracket is authoritative.
  let known=j%5===0?'feasible':null;
  if(!known)yaw+=(j%2?-1:1)*(.006+r()*(spec.family?.16:.10));
  rows.push({feet,pressure,yaw,known});
 }
 return rows;
}
function classify(f,mode){
 if(reference.reject(f))return {state:'infeasible',solves:0,pivots:0,oldSkip:true,newSkip:false,checks:0};
 const q=mode?reject(f):{rejected:false,checks:0};
 if(q.rejected)return {state:'infeasible',solves:0,pivots:0,oldSkip:false,newSkip:true,checks:q.checks};
 return {...reference.classify(f,false),oldSkip:false,newSkip:false,checks:q.checks};
}
function evaluate(profile,spec){
 let solves=0,pivots=0,oldSkips=0,newSkips=0,checks=0,parity=0,falseAccept=0,falseReject=0,knownFeasible=0;
 const counts={feasible:0,infeasible:0,unknown:0};
 for(const f of make(spec)){
  const b=reference.classify(f,true),out=classify(f,profile.mode);
  // Independent baseline bracket is retained as oracle; counts refer to
  // candidate classification only and not the oracle's test overhead.
  oldSkips+=Number(out.oldSkip);newSkips+=Number(out.newSkip);checks+=out.checks;
  counts[out.state]++;solves+=out.solves;pivots+=out.pivots;
  if(out.state!==b.state)parity++;
  if(out.state==='feasible'&&b.state!=='feasible')falseAccept++;
  if(out.state==='infeasible'&&b.state!=='infeasible')falseReject++;
  if(f.known==='feasible'&&out.state!=='feasible')knownFeasible++;
 }
 // Weighted operation proxy: one extra disk check is conservatively
 // counted as 8 compared with one simplex pivot, plus LP startup 100.
 return {ok:!parity&&!falseAccept&&!falseReject&&!knownFeasible,loss:(100*solves+pivots+checks*8)/1000,
  counts,solves,pivots,oldSkips,newSkips,checks,parity,falseAccept,falseReject,knownFeasible};
}
module.exports={reject,make,classify,evaluate};
