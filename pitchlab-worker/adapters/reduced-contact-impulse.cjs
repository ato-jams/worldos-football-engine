'use strict';
// Public artificial free translating COM + independent relative contact point.
// Ball is a sphere; no simultaneous support impulse or full body rotation.
// Optional endpoint-only frozen yaw mobility is represented explicitly.
// Scalar contact mass is an effective world-point mass, not a measured limb mass.
const EPS=1e-8, Z=[0,0,0];
const add=(a,b)=>a.map((x,i)=>x+b[i]), sub=(a,b)=>a.map((x,i)=>x-b[i]), mul=(a,k)=>a.map(x=>x*k);
const dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), norm=a=>Math.hypot(...a), cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const unit=a=>norm(a)>0?mul(a,1/norm(a)):Z.slice();
const vec=a=>Array.isArray(a)&&a.length===3&&a.every(x=>Number.isFinite(x)&&Math.abs(x)<1000);
function scope(f){
 return f&&f.externalImpulseKnownZero===true&&f.translationalModel===true&&
  [f.M,f.mEff,f.mb,f.r,f.I,f.e,f.mu,f.dt,f.tau].every(Number.isFinite)&&
  f.M>=1&&f.M<=200&&f.mEff>=.02&&f.mEff<=.999*f.M&&
  f.mb>=.02&&f.mb<=10&&f.r>=.01&&f.r<=1&&f.I>=1e-7&&f.I<=10&&
  f.e>=0&&f.e<=1&&f.mu>=0&&f.mu<=2&&f.dt>=1e-6&&f.dt<=.2&&f.tau>=0&&f.tau<=f.dt&&
  [f.V,f.q,f.vb,f.w,f.n,f.p,f.pb,f.pq].every(vec)&&Math.abs(norm(f.n)-1)<1e-10&&
  (f.yaw===false||f.yaw===true&&f.tau===f.dt&&vec(f.yawArm)&&Number.isFinite(f.yawRate)&&Math.abs(f.yawRate)<100&&
   Number.isFinite(f.yawI)&&f.yawI>=.01&&f.yawI<1000&&1/f.mEff-1/f.M-dot(yawAxis(f),yawAxis(f))/f.yawI>1e-5);
}
function relativeMass(f){return 1/(1/f.mEff-1/f.M)}
function yawAxis(f){return f.yaw?[-f.yawArm[1],f.yawArm[0],0]:Z.slice()}
function relative(f,V,q,omega){return sub(sub(q,V),mul(yawAxis(f),omega))}
function invRelative(f,v){
 const k=1/f.mEff-1/f.M,a=yawAxis(f);
 // Sherman-Morrison for k I - a a^T / Iyaw.
 return f.yaw?add(mul(v,1/k),mul(a,dot(a,v)/(k*(k*f.yawI-dot(a,a))))):mul(v,1/k);
}
function makeImpulse(f){
 const n=f.n,offset=mul(n,-f.r);
 const u=sub(add(f.vb,cross(f.w,offset)),f.q),vn=dot(u,n),inverse=1/f.mb+1/f.mEff;
 if(vn>=0)return {J:Z.slice(),jn:0,jt:0,offset,u,vn};
 const jn=-(1+f.e)*vn/inverse,ut=sub(u,mul(n,vn)),jt=Math.min(f.mu*jn,norm(ut)/(inverse+f.r*f.r/f.I)),J=add(mul(n,jn),mul(unit(ut),-jt));
 return {J,jn,jt,offset,u,vn};
}
function energy(f,V,q,omega,vb,w){
 const u=relative(f,V,q,omega);
 return .5*(f.M*dot(V,V)+dot(u,invRelative(f,u))+(f.yaw?f.yawI*omega*omega:0)+f.mb*dot(vb,vb)+f.I*dot(w,w));
}
function proposal(f,mode){
 const imp=makeImpulse(f),J=imp.J,deltaWorld=mul(J,-1/f.mEff),deltaCOM=mul(J,-1/f.M),a=yawAxis(f),preYaw=f.yaw?f.yawRate:0,preRel=relative(f,f.V,f.q,preYaw);
 // mode 0 models legacy omitted COM recoil, wrapped by admission below.
 // mode 1 is the exact relative-coordinate decomposition.
 // negative controls 2 double-counts COM in world point, 3 delays COM drift to end.
 const V=mode===0?f.V.slice():add(f.V,deltaCOM);
 const dYaw=f.yaw&&mode!==0?-dot(a,J)/f.yawI:0,omega=preYaw+dYaw;
 const deltaRel=mode===0||mode===2?deltaWorld:sub(sub(deltaWorld,deltaCOM),mul(a,dYaw));
 const q=add(add(V,mul(a,omega)),add(preRel,deltaRel)),vb=add(f.vb,mul(J,1/f.mb)),w=add(f.w,mul(cross(imp.offset,J),1/f.I));
 const drift=(p,u,v,tau)=>add(add(p,mul(u,tau)),mul(v,f.dt-tau));
 const p=drift(f.p,f.V,V,mode===3?f.dt:f.tau),pb=drift(f.pb,f.vb,vb,f.tau),pq=drift(f.pq,f.q,q,f.tau);
 return {V,q,vb,w,p,pb,pq,J,deltaCOM,deltaRel,omega,dYaw,imp};
}
function guard(f,s){
 // No unknowns accepted. All profiles use this exact guard.
 const imp=makeImpulse(f),J=imp.J,expWorld=add(f.q,mul(J,-1/f.mEff)),
   uPost=sub(add(s.vb,cross(s.w,imp.offset)),s.q),
   expV=add(f.V,mul(J,-1/f.M)),expVB=add(f.vb,mul(J,1/f.mb));
 const momentum=norm(add(mul(sub(s.V,f.V),f.M),mul(sub(s.vb,f.vb),f.mb)));
 const preYaw=f.yaw?f.yawRate:0,a=yawAxis(f),
  generalized=norm(add(invRelative(f,sub(relative(f,s.V,s.q,s.omega),relative(f,f.V,f.q,preYaw))),J)),
  yawResidual=f.yaw?Math.abs(f.yawI*(s.omega-preYaw)+dot(a,J)):Math.abs(s.omega);
 const world=norm(sub(s.q,expWorld)),ball=norm(sub(s.vb,expVB)),
   ballSpin=norm(sub(mul(sub(s.w,f.w),f.I),cross(imp.offset,J)));
 const restit=imp.vn<0?Math.abs(dot(uPost,f.n)+f.e*imp.vn):norm(J);
 const friction=Math.max(0,norm(sub(J,mul(f.n,dot(J,f.n))))-f.mu*dot(J,f.n),-dot(J,f.n));
 const E0=energy(f,f.V,f.q,preYaw,f.vb,f.w),E1=energy(f,s.V,s.q,s.omega,s.vb,s.w);
 const deltaE=dot(imp.u,J)+.5*((1/f.mb+1/f.mEff)*dot(J,J)+dot(cross(imp.offset,J),cross(imp.offset,J))/f.I);
 const energyMismatch=Math.abs(E1-E0-deltaE),energyGain=Math.max(0,E1-E0);
 const drift=(p,u,v)=>add(add(p,mul(u,f.tau)),mul(v,f.dt-f.tau));
 const phaseDrift=Math.max(norm(sub(s.p,drift(f.p,f.V,expV))),norm(sub(s.pb,drift(f.pb,f.vb,expVB))),norm(sub(s.pq,drift(f.pq,f.q,expWorld))));
 const impulseError=norm(sub(s.J,J));
 const ok=[momentum,generalized,world,ball,ballSpin,restit,friction,phaseDrift,impulseError,yawResidual].every(x=>Number.isFinite(x)&&x<EPS)&&
 Number.isFinite(energyMismatch+energyGain)&&energyMismatch<=EPS*Math.max(1,E0)&&energyGain<=EPS*Math.max(1,E0);
 return {ok,momentum,generalized,world,ball,ballSpin,restit,friction,phaseDrift,impulseError,yawResidual,energyMismatch,energyGain};
}
function solve(f,mode){
 if(!scope(f))return {state:'unknown',reason:'outside-zero-external-impulse-translation-scope'};
 const q=proposal(f,mode),check=guard(f,q),closing=q.imp.vn<0;
 // A rejected proposal has no committed state; its residual is diagnostic only.
 if(!check.ok)return {state:'withheld',closing,check,reason:'physical-admission'};
 return {state:'witness',closing,check,output:q};
}
function rng(seed){return ()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296}}
function cases(spec){
 const r=rng(spec.seed),out=[];
 for(let j=0;j<spec.count;j++){
  const fam=spec.family??0,rv=amp=>Array.from({length:3},()=>amp*(2*r()-1)),angle=2*Math.PI*r();
  const n=fam?unit(rv(1)):[Math.cos(angle),Math.sin(angle),0],mb=.15+.9*r(),radius=.04+.16*r();
  const M=(fam?25:40)+(fam?100:50)*r(),mEff=M*(fam?.07+.78*r():.012+.16*r()),I=mb*radius*radius*(.25+.4*r());
  const V=rv(fam?3:1),q=add(V,rv(fam?3:1.5)),w=rv(fam?6:2),tangent=rv(fam?4:2);
  const vt=sub(tangent,mul(n,dot(n,tangent))),vn=(j%5===0?1:-1)*(.012+3*r()),
   offset=mul(n,-radius),vb=sub(add(q,add(vt,mul(n,vn))),cross(w,offset));
  const dt=fam?.0002+.015*r():.001+.005*r(),yaw=spec.yaw===true, tau=yaw?dt:j%17===0?0:j%19===0?dt:dt*r();
  const f={externalImpulseKnownZero:true,translationalModel:true,yaw,M,mEff,mb,r:radius,I,e:j%11===0?1:r(),mu:j%13===0?0:r(),dt,tau,V,q,vb,w,n,p:rv(5),pb:rv(5),pq:rv(5)};
  if(yaw){
   const arm=rv(.5),a=[-arm[1],arm[0],0],k=1/mEff-1/M;
   f.yawArm=arm;f.yawRate=2*r()-1;f.yawI=Math.max(.02,dot(a,a)/k/(.12+.79*r()));
   if(j%53===52)f.yawI=.001; // deliberately inadmissible inertia
  }
  if(j%31===30)f.externalImpulseKnownZero=false;
  if(j%37===36)f.translationalModel=false;
  if(j%43===42)f.mEff=f.M;
  out.push(f);
 }
 return out;
}
function evaluate(profile,spec){
 let entries=0,unknown=0,closing=0,accepted=0,withheld=0,guardFailures=0,scopeErrors=0,loss=0,work=0,meanJ=0;
 const maxima={momentum:0,generalized:0,world:0,ball:0,ballSpin:0,restit:0,friction:0,phaseDrift:0,impulseError:0,yawResidual:0,energyMismatch:0,energyGain:0};
 for(const f of cases(spec)){
  const s=solve(f,profile.mode);
  if(s.state==='unknown'){unknown++;if(scope(f))scopeErrors++;continue}
  entries++;work++;if(s.closing)closing++;
  if(s.state==='witness'){accepted++;if(!s.check.ok)guardFailures++}
  else{withheld++;if(!s.closing||s.check.ok)guardFailures++}
  // Score: fraction of in-scope verified candidate opportunities withheld.
  // Baseline need not be falsely represented as a physically admitted output.
  if(s.closing&&s.state==='withheld')loss++;
  for(const k in maxima)maxima[k]=Math.max(maxima[k],s.check[k]);
  if(s.closing){meanJ+=norm(makeImpulse(f).J);work++}
 }
 return {ok:!guardFailures&&!scopeErrors,loss:closing?loss/closing:0,entries,unknown,closing,accepted,withheld,guardFailures,scopeErrors,work,meanJ:closing?meanJ/closing:0,...maxima};
}
module.exports={scope,relativeMass,makeImpulse,proposal,guard,solve,cases,evaluate};
