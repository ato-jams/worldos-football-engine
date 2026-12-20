'use strict';
// Independent scalar contact oracle. Only artificial fixed-normal patch
// translation, a spinning sphere, prescribed shoe normal impulse, and a level
// frictionless instantaneous floor reaction are in scope.
const B=require('../ball-core.cjs');
const z=[0,0,1],add=(a,b)=>a.map((v,i)=>v+b[i]),sub=(a,b)=>a.map((v,i)=>v-b[i]),scale=(a,x)=>a.map(v=>v*x),dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0),norm=a=>Math.hypot(...a);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]],unit=a=>norm(a)>0?scale(a,1/norm(a)):[0,0,0];
function rng(seed){let s=seed>>>0;return()=>((s=Math.imul(s,1664525)+1013904223>>>0)/4294967296);}
function setup(f){
 if(!['resting-floor','free-space'].includes(f.regime))return null;
 const rand=rng(f.seed),signed=x=>(2*rand()-1)*x;
 const c=B.config({rho:0,muGround:0,muRoll:0,muTwist:0});
 const ground=f.regime==='resting-floor',n=unit([Math.sqrt(Math.max(0,1-f.nz*f.nz))*Math.cos(f.az),Math.sqrt(Math.max(0,1-f.nz*f.nz))*Math.sin(f.az),f.nz]);
 const ball=B.state([signed(4),signed(4),ground?c.r:2.4],[signed(2),signed(2),ground?f.vz:signed(3)],[signed(10),signed(10),signed(10)]);
 const r=scale(n,-c.r),t0=[signed(f.slip),signed(f.slip),signed(f.slip)],t=sub(t0,scale(n,dot(t0,n)));
 const bodyV=add(add(ball.v,cross(ball.w,r)),add(scale(n,f.closing),t));
 return {c,n,ball,mass:f.mass,mu:f.mu,jn:f.jn,r,bodyV,ground};
}
function parameters(x){
 const {ball,c,mass,n,bodyV,r,mu,jn}=x;
 const pre=sub(add(ball.v,cross(ball.w,r)),bodyV);
 const a=sub(pre,scale(n,dot(pre,n))),t=sub(z,scale(n,n[2])),kt=1/c.m+1/mass+c.r*c.r/c.I;
 return {a,t,kt,n,cap:mu*jn,m:c.m,jn,vz:ball.v[2],pre};
}
function response(p,G){
 const {a,t,kt,n,cap,m,jn,vz}=p;
 const tang=add(a,scale(t,G/m)),q=norm(tang),stick=q<=cap*kt;
 const J=add(scale(n,jn),scale(tang,q===0?0:-Math.min(cap,q/kt)/q));
 const F=m*vz+J[2]+G;
 // Bounds use the positive semidefinite Jacobian of projected tangential impulse.
 let d=1;
 if(stick)d-=dot(t,t)/(m*kt);
 else if(q>0)d-=cap*Math.max(0,dot(t,t)-dot(t,scale(tang,1/q))**2)/(m*q);
 return {J,G,F,stick,q,tang,d};
}
// Independent residual evaluator, avoiding the acceleration derivative and
// direct branch algebra used by the candidate.
function reference(x){
 const {ball,c,mass,n,bodyV,r,mu,jn}=x,kt=1/c.m+1/mass+c.r*c.r/c.I;
 function get(G){
  const vel=add(ball.v,[0,0,G/c.m]),rel=sub(add(vel,cross(ball.w,r)),bodyV);
  const t=sub(rel,scale(n,dot(rel,n))),len=norm(t);
  const J=add(scale(n,jn),len===0?[0,0,0]:scale(t,-Math.min(mu*jn,len/kt)/len));
  return {J,G,F:c.m*ball.v[2]+J[2]+G};
 }
 let lo=0,hi=0,res=get(0);
 if(!x.ground||res.F>=0)return res;
 hi=1;
 while(get(hi).F<0&&hi<1e6)hi*=2;
 for(let i=0;i<100;i++){const m=(lo+hi)/2;if(get(m).F<0)lo=m;else hi=m;}
 return get(hi);
}
function solve(x,mode){
 const p=parameters(x);
 let calls=0;
 function get(G){calls++;return response(p,G);}
 const first=get(0);
 if(!x.ground||first.F>=0)return {...first,calls,branch:'no-floor'};
 if(mode===0){
  let lo=0,hi=Math.max(1e-9,-first.F),s=get(hi);
  for(let i=0;i<12&&s.F<0;i++){hi*=2;s=get(hi);}
  if(s.F<0)throw Error('legacy bracket failed');
  for(let i=0;i<36;i++){const mid=(lo+hi)/2,c=get(mid);if(c.F<0)lo=mid;else{hi=mid;s=c;}}
  return {...s,calls,branch:'bisection'};
 }
 // Unique root because F'(G)>= 1-|t|^2/(m*kt)>0.
 // If no-slip region is self-consistent, solve its linear equation exactly.
 const lower=1-dot(p.t,p.t)/(p.m*p.kt);
 let direct=-(p.m*p.vz+p.jn*p.n[2]-p.a[2]/p.kt)/lower;
 if(direct>=0){
  const s=get(direct);
  if(s.stick&&Math.abs(s.F)<=1e-12)return {...s,calls,branch:'stick'};
 }
 // Slip branch or crossing. The analytic lower derivative bound brackets
 // the root; safeguarded Newton never substitutes a position/velocity clamp.
 let lo=0,hi=-first.F/lower*(1+16*Number.EPSILON),s=get(hi);
 if(s.F<0){hi+=Math.max(1e-12,-s.F/lower*2);s=get(hi);}
 if(s.F<0)throw Error('analytic bracket failed');
 for(let i=0;i<24;i++){
  if(Math.abs(s.F)<=1e-12)return {...s,calls,branch:'safeguarded-newton'};
  if(s.F>=0)hi=s.G;else lo=s.G;
  const candidate=s.G-s.F/s.d;
  s=get(Number.isFinite(candidate)&&candidate>lo&&candidate<hi?candidate:(lo+hi)/2);
 }
 if(Math.abs(s.F)>1e-12)throw Error('unresolved inner floor root');
 return {...s,calls,branch:'safeguarded-newton'};
}
function post(x,result){
 const {c,ball,r,mass,bodyV,n,mu,jn}=x,J=result.J,G=result.G;
 const shoe=B.impulse(ball,J,r,c);
 // This is a roundoff correction of the physical impulse, not a coordinate
 // projection: the verified root is tested separately against reference.
 const floor=x.ground&&G>0?Math.max(0,-shoe.v[2]*c.m):0;
 const b=B.impulse(shoe,scale(z,floor),scale(z,-c.r),c),v=sub(bodyV,scale(J,1/mass));
 const dE=.5*(c.m*(dot(b.v,b.v)-dot(ball.v,ball.v))+c.I*(dot(b.w,b.w)-dot(ball.w,ball.w))+mass*(dot(v,v)-dot(bodyV,bodyV)));
 const nAfter=dot(sub(add(b.v,cross(b.w,r)),v),n);
 const Jn=dot(J,n),Jt=norm(sub(J,scale(n,Jn)));
 // Reconstruct momentum incl. the external floor normal, and equality of
 // energy/non-compression admission tests (arbitrary Jn can be infeasible).
 const dp=add(scale(sub(b.v,ball.v),c.m),scale(sub(v,bodyV),mass));
 const momentum=norm(sub(dp,scale(z,floor)));
 const angular=norm(sub(scale(sub(b.w,ball.w),c.I),cross(r,J)));
 return {J,G:floor,nAfter,dE,Jn,Jt,momentum,angular,b,v,
  admissible:nAfter>=-1e-9&&dE<=1e-9&&(!x.ground||b.v[2]>=-1e-9)&&Jn>=-1e-9&&Jt<=mu*Jn+1e-9&&Math.abs(Jn-jn)<=1e-9};
}
function evaluate(profile,f){
 if(![0,1].includes(profile.mode))throw Error('invalid solver mode');
 const x=setup(f);
 if(!x)return {ok:true,loss:0,scope:'unknown',calls:0,admissible:null,referenceAdmissible:null,falseAccept:0,falseReject:0};
 const exact=reference(x),q=solve(x,profile.mode),a=post(x,q),b=post(x,exact);
 const impulseError=norm(sub(q.J,exact.J)),floorError=Math.abs(q.G-exact.G);
 const velocityError=norm(sub(a.b.v,b.b.v)),spinError=norm(sub(a.b.w,b.b.w)),bodyError=norm(sub(a.v,b.v));
 const forceResidual=x.ground?(q.G>0?Math.abs(q.F):Math.max(0,-q.F)):0;
 const floorComplementarity=x.ground?Math.abs(a.G*a.b.v[2]):0;
 const floorRootCorrection=Math.abs(a.G-q.G),frictionExcess=Math.max(0,a.Jt-x.mu*a.Jn);
 const falseAccept=Number(a.admissible&&!b.admissible),falseReject=Number(!a.admissible&&b.admissible);
 const ok=impulseError<=1e-9&&floorError<=1e-9&&velocityError<=1e-8&&spinError<=1e-7&&bodyError<=1e-8&&forceResidual<=1e-9&&floorRootCorrection<=1e-9&&floorComplementarity<=1e-9&&a.momentum<=1e-9&&a.angular<=1e-9&&frictionExcess<=1e-9&&Math.abs(a.Jn-x.jn)<=1e-9&&a.G>=0&&falseAccept===0&&falseReject===0&&(!x.ground||a.b.v[2]>=-1e-9);
 return {ok,loss:q.calls,scope:'supported-synthetic',calls:q.calls,branch:q.branch,admissible:a.admissible,referenceAdmissible:b.admissible,falseAccept,falseReject,impulseError,floorError,velocityError,spinError,bodyError,forceResidual,floorRootCorrection,floorComplementarity,momentum:a.momentum,angular:a.angular,frictionExcess,normalVelocity:a.nAfter,energyChange:a.dE,referenceEnergyChange:b.dE,normalJ:a.Jn,groundJ:a.G};
}
module.exports={evaluate,setup,parameters,solve,reference};
