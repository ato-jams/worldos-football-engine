'use strict';
// Independent artificial planar contact/recovery proxy. No Sites code,
// empirical limits, anatomical model or private motion records.
const EPS=1e-9, GUARD=2e-7, MAX_DEPTH=10;
const add=(a,b)=>[a[0]+b[0],a[1]+b[1]], sub=(a,b)=>[a[0]-b[0],a[1]-b[1]];
const mul=(a,k)=>[a[0]*k,a[1]*k], dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
const cross=(a,b)=>a[0]*b[1]-a[1]*b[0], perp=a=>[-a[1],a[0]];
const norm=a=>Math.hypot(a[0],a[1]), unit=a=>{const n=norm(a);return n>EPS?mul(a,1/n):[1,0]};
const rot=(v,a)=>[v[0]*Math.cos(a)-v[1]*Math.sin(a),v[0]*Math.sin(a)+v[1]*Math.cos(a)];
const mix=(a,b,u)=>add(mul(a,1-u),mul(b,u));
const finiteVec=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite)&&v.every(x=>Math.abs(x)<=1000);
const finiteAll=(...xs)=>xs.every(Number.isFinite);
const maxNorm=xs=>Math.max(...xs.map(norm));
const choices={times:[5,9,17,33],normals:[1,5,9,17],recoveries:[1,3,5,9]};
function validProfile(p){return p&&Object.keys(choices).every(k=>choices[k].includes(p[k]));}
function normalizeFixture(f){
 if(!f||!['hip','hipV','shoe','shoeV','landing','landingV','ball','ballV','goal','other','otherV','axes','otherAxes'].every(k=>finiteVec(f[k]))||
    !finiteAll(f.yaw,f.otherYaw,f.spin,f.m,f.mf,f.r,f.mu,f.e,f.tMin,f.tMax,f.rMin,f.rMax,f.reach,f.speed,f.accel,f.jerk)||
    f.m<=0||f.m>10||f.mf<=0||f.mf>100||f.r<=.01||f.r>.5||f.mu<0||f.mu>2||f.e<0||f.e>1||
    f.axes.some(x=>x<=.01||x>.5)||f.otherAxes.some(x=>x<=.01||x>.5)||
    f.tMin<.04||f.tMax<=f.tMin||f.tMax>1.5||f.rMin<.04||f.rMax<=f.rMin||f.rMax>1.5||
    f.reach<=0||f.reach>3||f.speed<=0||f.speed>30||f.accel<=0||f.accel>1500||f.jerk<=0||f.jerk>60000||
    ![f.yaw,f.otherYaw].every(x=>Math.abs(x)<=100*Math.PI)||Math.abs(f.spin)>100||f.axes[0]<f.axes[1])return null;
 const point=v=>rot(sub(v,f.hip),-f.yaw), vec=v=>rot(v,-f.yaw);
 // Translation/rotation invariance is evaluated in this local shoe frame.
 return {...f,hip:[0,0],hipV:vec(f.hipV),shoe:point(f.shoe),shoeV:vec(f.shoeV),
  landing:point(f.landing),landingV:vec(f.landingV),ball:point(f.ball),ballV:vec(f.ballV),
  goal:vec(f.goal),other:point(f.other),otherV:vec(f.otherV),otherYaw:f.otherYaw-f.yaw,yaw:0,
  inertia:2/5*f.m*f.r*f.r};
}
const ellipseRadius=(n,axes,yaw=0)=>{const q=rot(n,-yaw);return Math.hypot(axes[0]*q[0],axes[1]*q[1]);};
function ellipseSupport(n,axes,yaw=0){
 const q=rot(n,-yaw),h=ellipseRadius(n,axes,yaw);
 return rot([axes[0]*axes[0]*q[0]/h,axes[1]*axes[1]*q[1]/h],yaw);
}
// Independent nearest-point calculation. For outside ellipse, solve the
// Lagrange multiplier for the Euclidean closest point. No reuse of inverse
// contact-point normal; inside is a witnessed negative gap (not exact depth).
function closestEllipse(point,axes){
 const [a,b]=axes,[x,y]=point, a2=a*a,b2=b*b;
 if(x*x/a2+y*y/b2<=1)return {outside:false,dist:0,normal:[0,0]};
 const g=t=>(a*x/(a2+t))**2+(b*y/(b2+t))**2-1;
 let lo=0,hi=Math.max(a2,b2,norm(point)*Math.max(a,b));
 while(g(hi)>0)hi*=2;
 for(let i=0;i<48;i++){const t=(lo+hi)/2;if(g(t)>0)lo=t;else hi=t;}
 const p=[a2*x/(a2+hi),b2*y/(b2+hi)],d=sub(point,p);
 return {outside:true,dist:norm(d),normal:unit(d),point:p};
}
const inertia=f=>f.inertia??2/5*f.m*f.r*f.r;
function inverseContact(f,n,ballAt){
 const t=perp(n),J=mul(sub(f.goal,f.ballV),f.m),jn=dot(J,n),jt=dot(J,t);
 if(jn<=EPS||Math.abs(jt)>f.mu*jn+EPS)return null;
 const cp=mul(n,-f.r), ballU=add(f.ballV,mul(perp(cp),f.spin));
 const kn=1/f.m+1/f.mf,kt=kn+f.r*f.r/inertia(f);
 // Minimal relative speed delivering the exact target impulse; at cap this
 // represents the no-extra-slip boundary, not arbitrary extra slip energy.
 const U=add(add(ballU,mul(n,jn*kn/(1+f.e))),mul(t,jt*kt));
 return {n,U,center:sub(add(ballAt,cp),ellipseSupport(n,f.axes)),J,jn,jt};
}
// Independent forward impact from actual tangent geometry and incoming
// shoe velocity. No use of desired J or target ball velocity in this solver.
function forwardContact(f,ballAt,shoeAt,U){
 const nearest=closestEllipse(sub(ballAt,shoeAt),f.axes);
 const gap=nearest.dist-f.r;
 if(!nearest.outside||Math.abs(gap)>GUARD)return null;
 const n=nearest.normal,t=perp(n),cp=mul(n,-f.r),I=inertia(f), ballU=add(f.ballV,mul(perp(cp),f.spin));
 const q=sub(U,ballU),closing=dot(q,n),slip=dot(q,t),kn=1/f.m+1/f.mf,kt=kn+f.r*f.r/I;
 if(closing<=EPS)return null;
 const jn=(1+f.e)*closing/kn,jt=Math.max(-f.mu*jn,Math.min(f.mu*jn,slip/kt)),J=add(mul(n,jn),mul(t,jt));
 const ballV=add(f.ballV,mul(J,1/f.m)),spin=f.spin+cross(cp,J)/I,Uout=sub(U,mul(J,1/f.mf));
 const qAfter=sub(Uout,add(ballV,mul(perp(cp),spin)));
 const momentum=norm(add(mul(sub(ballV,f.ballV),f.m),mul(sub(Uout,U),f.mf)));
 const angular=Math.abs(I*(spin-f.spin)-cross(cp,J));
 // The ellipse's orientation is constrained, so its spin is not a degree of
 // freedom. Report the equal counter-couple about the contact point.
 const shoeLever=mul(nearest.point,-1),lockMoment=cross(shoeLever,mul(J,-1));
 const totalAngular=Math.abs(cross(mul(cp,-1),mul(sub(ballV,f.ballV),f.m))+
  I*(spin-f.spin)+cross(shoeLever,mul(sub(Uout,U),f.mf))-lockMoment);
 const energy=(v,w,u)=>.5*f.m*dot(v,v)+.5*I*w*w+.5*f.mf*dot(u,u);
 const energyDelta=energy(ballV,spin,Uout)-energy(f.ballV,f.spin,U);
 const restitution=Math.abs(dot(qAfter,n)+f.e*closing),friction=Math.max(0,Math.abs(jt)-f.mu*jn);
 const postSlip=dot(qAfter,t),slipError=Math.max(0,-slip*postSlip,Math.abs(postSlip)-Math.abs(slip));
 const ok=[momentum,angular,totalAngular,restitution,friction,slipError,Math.max(0,energyDelta)].every(x=>Number.isFinite(x)&&x<=GUARD)&&jn>=0;
 return {ok,n,J,jn,jt,gap,Uout,ballV,spin,momentum,angular,totalAngular,lockMoment,energyDelta,restitution,friction,slipError,closing,slip,postSlip};
}
function controls(p,v,q,w,T){
 // Quintic Bezier P/V/A endpoints with zero entry/exit accelerations on
 // each continuous phase. The impact itself may change velocity by J/mf.
 return [p,add(p,mul(v,T/5)),add(p,mul(v,2*T/5)),sub(q,mul(w,2*T/5)),sub(q,mul(w,T/5)),q];
}
function deriv(b,T){return b.slice(1).map((x,i)=>mul(sub(x,b[i]),(b.length-1)/T));}
function split(b){
 let row=b.slice(),left=[row[0]],right=[row.at(-1)];
 while(row.length>1){row=row.slice(1).map((v,i)=>mix(row[i],v,.5));left.push(row[0]);right.push(row.at(-1));}
 return [left,right.reverse()];
}
function mid(b){let row=b;while(row.length>1)row=row.slice(1).map((v,i)=>mix(row[i],v,.5));return row[0];}
function linearRelative(b,p,v,T){return b.map((x,i)=>sub(add(p,mul(v,T*i/(b.length-1))),x));}
// A separating plane is a continuous certificate for both Minkowski sums:
// each Bernstein control is on the nonintersection side. The plane may
// differ between subintervals. A failed finite search is unknown/rejected,
// not an assertion of global geometric impossibility.
function separate(cp,axes,otherRadius,normalHint=null){
 const q=mid(cp), dirs=[unit(q),[1,0],[-1,0],[0,1],[0,-1]];
 if(normalHint)dirs.unshift(normalHint);
 dirs.push(unit(cp[0]),unit(cp.at(-1)));
 for(const n of dirs){
  const h=ellipseRadius(n,axes)+otherRadius(n);
  const lower=Math.min(...cp.map(x=>dot(x,n)))-h;
  if(lower>=-GUARD/20)return true;
 }
 return false;
}
function certificate(f,phase){
 const {p0,v0,p1,v1,T,at,ball0,ballV,n}=phase;
 const b=controls(p0,v0,p1,v1,T),v=deriv(b,T),a=deriv(v,T),j=deriv(a,T);
 const reach=linearRelative(b,mul(f.hipV,at),f.hipV,T);
 const ball=linearRelative(b,ball0,ballV,T);
 const support=linearRelative(b,add(f.other,mul(f.otherV,at)),f.otherV,T);
 // Free ball cannot intersect the prescribed other shoe. Its relative
 // motion is linear; express in the other ellipse's fixed yaw frame.
 const ballSupport0=rot(sub(ball0,add(f.other,mul(f.otherV,at))),-f.otherYaw);
 const ballSupport1=add(ballSupport0,rot(mul(sub(ballV,f.otherV),T),-f.otherYaw));
 const ballSupport=[ballSupport0,ballSupport1];
 let nodes=0,peakV=0,peakA=0,peakJ=0,peakReach=0,why='unresolved';
 function visit(q,depth){
  nodes++;
  const [v,a,j,r,b,o,bo]=q;
  const maxima=[maxNorm(v),maxNorm(a),maxNorm(j),maxNorm(r)],limits=[f.speed,f.accel,f.jerk,f.reach];
  const kin=maxima.every((x,k)=>x<=limits[k]+EPS);
  const ballSafe=separate(b,f.axes,()=>f.r,n);
  const supportSafe=separate(o,f.axes,u=>ellipseRadius(u,f.otherAxes,f.otherYaw));
  const otherBallSafe=separate(bo,f.otherAxes,()=>f.r);
  if(kin&&ballSafe&&supportSafe&&otherBallSafe){
   peakV=Math.max(peakV,maxima[0]);peakA=Math.max(peakA,maxima[1]);peakJ=Math.max(peakJ,maxima[2]);peakReach=Math.max(peakReach,maxima[3]);return true;
  }
  // Endpoint/midpoint witnesses speed rejection. A support hull that has
  // no found separating direction is merely uncertified.
  for(let k=0;k<4;k++)if([q[k][0],q[k].at(-1),mid(q[k])].some(x=>norm(x)>limits[k]+EPS)){
   why=['speed','accel','jerk','reach'][k];return false;
  }
  if(!ballSafe&&[b[0],b.at(-1),mid(b)].some(x=>closestEllipse(x,f.axes).dist<f.r-GUARD)){
   why='ball-overlap';return false;
  }
  if(!otherBallSafe&&[bo[0],bo.at(-1),mid(bo)].some(x=>closestEllipse(x,f.otherAxes).dist<f.r-GUARD)){
   why='other-ball-overlap';return false;
  }
  if(depth===MAX_DEPTH){why=!ballSafe?'ball-uncertified':!supportSafe?'support-uncertified':!otherBallSafe?'other-ball-uncertified':'kinematics-uncertified';return false;}
  const pairs=q.map(split);
  return visit(pairs.map(p=>p[0]),depth+1)&&visit(pairs.map(p=>p[1]),depth+1);
 }
 const ok=visit([v,a,j,reach,ball,support,ballSupport],0);
 return {ok,reason:ok?null:why,nodes,peakV,peakA,peakJ,peakReach,b};
}
function grid(lo,hi,n){return n===1?[(lo+hi)/2]:Array.from({length:n},(_,i)=>lo+(hi-lo)*i/(n-1));}
function search(profile,raw){
 const f=normalizeFixture(raw);if(!f||!validProfile(profile))return null;
 const desired=sub(f.goal,f.ballV),nd=norm(desired);
 let tried=0,inverseRejected=0,preRejected=0,impactRejected=0,recoveryRejected=0,approachCertified=0,recoveryCertified=0,nodes=0;
 if(nd<=1e-8)return {kind:'no-impulse-requested',best:null,loss:0,tried,inverseRejected,preRejected,impactRejected,recoveryRejected,approachCertified,recoveryCertified,nodes};
 let best=null,bestLoss=2, n0=unit(desired);
 const cone=Math.atan(f.mu),angles=grid(-cone,cone,profile.normals);
 // mu=0 collapses the normal grid. Deduplicate exact geometric hypotheses.
 const unique=[...new Set(angles.map(x=>Math.abs(x)<EPS?0:x))];
 const times=grid(f.tMin,f.tMax,profile.times),recoveries=grid(f.rMin,f.rMax,profile.recoveries);
 for(const T of times){
  const ballAt=add(f.ball,mul(f.ballV,T));
  for(const theta of unique){
   tried++;const n=rot(n0,theta),inv=inverseContact(f,n,ballAt);
   if(!inv||norm(inv.U)>f.speed+EPS||norm(sub(inv.center,mul(f.hipV,T)))>f.reach+EPS){inverseRejected++;continue}
   // The lower bound cannot exceed final cost; pruning is safe and applies
   // identically to all grid resolutions. Never skip feasibility guards.
   const minimum=.15*(T+recoveries[0])/(f.tMax+f.rMax)+.30*(norm(inv.U)/f.speed)**2;
   if(minimum>bestLoss+EPS)continue;
   const pre=certificate(f,{p0:f.shoe,v0:f.shoeV,p1:inv.center,v1:inv.U,T,at:0,ball0:f.ball,ballV:f.ballV,n});
   nodes+=pre.nodes;
   if(!pre.ok){preRejected++;continue}
   approachCertified++;
   const actualCenter=pre.b.at(-1),actualU=deriv(pre.b,T).at(-1);
   const preResidual=Math.max(norm(sub(pre.b[0],f.shoe)),norm(sub(deriv(pre.b,T)[0],f.shoeV)),
    norm(sub(actualCenter,inv.center)),norm(sub(actualU,inv.U)));
   const hit=forwardContact(f,ballAt,actualCenter,actualU);
   if(preResidual>GUARD||!hit?.ok||norm(sub(hit.ballV,f.goal))>.02||Math.abs(cross(hit.n,n))>GUARD){impactRejected++;continue}
   for(const R of recoveries){
    const G=T+R, endpoint=add(f.landing,mul(f.hipV,G)),outV=add(f.landingV,f.hipV);
    const low=.15*G/(f.tMax+f.rMax)+.30*(norm(inv.U)/f.speed)**2;
    if(low>bestLoss+EPS)continue;
    const post=certificate(f,{p0:actualCenter,v0:hit.Uout,p1:endpoint,v1:outV,T:R,at:T,ball0:ballAt,ballV:hit.ballV,n:hit.n});
    nodes+=post.nodes;
    if(!post.ok){recoveryRejected++;continue}
    recoveryCertified++;
    const score=low+.30*(Math.max(pre.peakA,post.peakA)/f.accel)**2+.25*(Math.max(pre.peakJ,post.peakJ)/f.jerk)**2;
    if(score<bestLoss-EPS){
     bestLoss=score;best={T,R,theta,center:actualCenter,U:actualU,hit,pre,post,preResidual,
      landing:endpoint,landingV:outV,targetError:norm(sub(hit.ballV,f.goal))};
    }
   }
  }
 }
 return {kind:best?'contact-and-recovery-certified':'no-certified-plan',best,loss:bestLoss,tried,inverseRejected,preRejected,impactRejected,recoveryRejected,approachCertified,recoveryCertified,nodes};
}
function evaluate(profile,f){
 const r=search(profile,f);if(!r)return {ok:false,loss:2,classification:'invalid-input'};
 const {best,...result}=r;
 if(!best)return {ok:true,...result,feasible:false};
 const {T,R,theta,center,U,hit,pre,post,preResidual,landing,landingV,targetError}=best;
 // A valid recovery certificate always starts at the independently solved
 // postimpact velocity and position and retains the specified endpoint.
 const endpointResidual=Math.max(norm(sub(post.b[0],center)),norm(sub(post.b.at(-1),landing)),
   norm(sub(deriv(post.b,R)[0],hit.Uout)),norm(sub(deriv(post.b,R).at(-1),landingV)));
 const ok=hit.ok&&pre.ok&&post.ok&&preResidual<GUARD&&endpointResidual<GUARD&&targetError<=.02;
 return {ok,...result,feasible:true,T,R,theta,center,U,hit,landing,landingV,targetError,preResidual,endpointResidual,
  approach:{peakV:pre.peakV,peakA:pre.peakA,peakJ:pre.peakJ,peakReach:pre.peakReach},
  recovery:{peakV:post.peakV,peakA:post.peakA,peakJ:post.peakJ,peakReach:post.peakReach}};
}
module.exports={evaluate,search,normalizeFixture,ellipseSupport,ellipseRadius,closestEllipse,inverseContact,forwardContact,controls,deriv,certificate,grid,choices};
