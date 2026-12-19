'use strict';

// Synthetic 1D COM projection after an abandoned objective. The feasible
// stance travel interval and braking acceleration/jerk bounds are supplied by
// artificial fixtures; no anatomy, empirical thresholds or private code.
// Search a symmetric jerk-limited three-segment stop, not a complete mover.
const EPS=1e-9;
function valid(f) {
  return [f.x0,f.v0,f.a0,f.edge,f.deadline,f.A,f.J].every(Number.isFinite)&&
    [1,-1].includes(f.dir)&&f.deadline>0&&f.A>0&&f.J>0&&
    f.dir*(f.edge-f.x0)>=0&&f.dir*f.v0>=0&&Math.abs(f.a0)<=f.A;
}
function advance(s,j,t) {
  return {x:s.x+s.v*t+s.a*t*t/2+j*t*t*t/6,
    v:s.v+s.a*t+j*t*t/2,a:s.a+j*t};
}
function plan(f,J) {
  if(!valid(f)||!Number.isFinite(J)||J<=0||J>f.J)return null;
  // Local coordinate directed along the longitudinal velocity. Never
  // reverse direction before becoming stationary.
  const v0=f.dir*f.v0,a0=f.dir*f.a0,room=f.dir*(f.edge-f.x0);
  if(v0===0&&a0===0)return {J:0,T:0,d:0,peakA:0,segments:[],end:[0,0,0]};
  const p0=Math.sqrt(J*v0+a0*a0/2);
  if(p0+EPS<Math.max(0,-a0))return null;
  const p=Math.min(f.A,Math.max(0,-a0,p0));
  if(!(p>0))return null;
  const t1=Math.max(0,(a0+p)/J),t3=p/J;
  const t2=Math.max(0,(v0+(a0*a0-2*p*p)/(2*J))/p);
  const segments=[[-J,t1],[0,t2],[J,t3]].filter(s=>s[1]>0);
  let s={x:0,v:v0,a:a0},T=0,peakA=Math.abs(a0),minV=v0;
  for(const [j,t] of segments){
    // All extrema within each constant-jerk segment are analytic.
    if(j!==0){const u=-s.a/j;if(u>0&&u<t)minV=Math.min(minV,advance(s,j,u).v);}
    s=advance(s,j,t);T+=t;peakA=Math.max(peakA,Math.abs(s.a));minV=Math.min(minV,s.v);
  }
  const finite=[s.x,s.v,s.a,T,peakA,minV].every(Number.isFinite);
  if(!finite||Math.abs(s.v)>EPS||Math.abs(s.a)>EPS||minV< -EPS||peakA>f.A+EPS||
      s.x< -EPS||s.x>room+EPS||T>f.deadline+EPS)return null;
  return {J,T,d:s.x,peakA,segments,end:[s.x,s.v,s.a]};
}
function search(f,n) {
  let attempts=0;
  const at=j=>{attempts++;return plan(f,j);};
  // Baseline tries a coarse 4-point jerk budget grid. Both variants include
  // the cap and share the same analytic guard; no fabricated stop on failure.
  let lo=0,good=null;
  for(const frac of [0.25,0.5,0.75,1]){
    const J=frac*f.J;const p=at(J);
    if(p!==null){good=p;break;}
    lo=J;
  }
  if(good===null||good.J===0)return {good,attempts};
  // Only accept individually certified lower-slew plans. If feasibility
  // were not monotone, this is still safe, but cannot claim a global optimum.
  for(let k=0;k<n;k++){
    const mid=(lo+good.J)/2,p=at(mid);
    if(p!==null)good=p;else lo=mid;
  }
  return {good,attempts};
}
function evaluate({n},f) {
  if(!valid(f)||![0,4,8,12].includes(n))return {ok:false,loss:1e9};
  const base=search(f,0),r=search(f,n);
  // Same success/failure status as baseline; no overclaim about all human
  // actions. Loss on feasible plans is normalized peak jerk. Infeasible has
  // fixed zero comparison score, not success.
  const ok=(base.good===null)===(r.good===null)&&r.attempts<=4+n&&
    (r.good===null||r.good.J<=base.good.J+EPS);
  if(!r.good)return {ok,loss:0,feasible:false,classification:'no certified stop in searched profile family',attempts:r.attempts};
  const {J,T,d,peakA,end}=r.good;
  return {ok,loss:J/f.J,feasible:true,J,T,d,peakA,endV:f.dir*end[1],endA:f.dir*end[2],margin:f.dir*(f.edge-f.x0)-d,attempts:r.attempts};
}
module.exports={evaluate,plan,search,advance};
