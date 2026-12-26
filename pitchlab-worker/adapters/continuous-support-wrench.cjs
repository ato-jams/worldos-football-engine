'use strict';
// Artificial planar constant-height, single fixed flat support. No private
// code, measured human limits or body pose, yaw or multi-contact assumptions.
const g=9.81,eps=1e-8,clamp=(x,a,b)=>Math.max(a,Math.min(b,x)),finite=x=>Number.isFinite(x);
function scope(f){
 return !!f&&f.planar===true&&f.fixedSupport===true&&f.constantHeight===true&&f.constantNormal===true&&
 ['m','z','T','x','v','F0','p0','Frequest','L0','L1','left','right','mu','maxForceRate','maxPointNormalRate'].every(k=>finite(f[k]))&&
 f.m>=1&&f.m<=250&&f.z>=.2&&f.z<=2&&f.T>=1e-5&&f.T<=.2&&f.right-f.left>=.01&&f.right-f.left<=2&&f.mu>=0&&f.mu<=2&&
 f.maxForceRate>=0&&f.maxPointNormalRate>=0&&Math.abs(f.F0)<=f.mu*f.m*g+eps&&f.p0>=f.left-eps&&f.p0<=f.right+eps;
}
function ranges(f){const N=f.m*g,s=f.right-f.left,pRate=f.maxPointNormalRate*s/N;return {N,s,pRate,fl:Math.max(-f.mu*N,f.F0-f.maxForceRate*f.T),fu:Math.min(f.mu*N,f.F0+f.maxForceRate*f.T),pl:Math.max(f.left,f.p0-pRate*f.T),pu:Math.min(f.right,f.p0+pRate*f.T)};}
function relation(f,r){
 const d=(f.L1-f.L0)/f.T;
 const a=2*f.x+f.v*f.T+f.F0*f.T*f.T/(4*f.m)-f.p0-f.z*f.F0/r.N-2*d/r.N;
 const b=f.T*f.T/(12*f.m)-f.z/r.N;
 return {a,b};
}
function point(f,F,p,t){
 const u=t/f.T,force=f.F0+u*(F-f.F0),pressure=f.p0+u*(p-f.p0),x=f.x+f.v*t+f.F0*t*t/(2*f.m)+(F-f.F0)*t*t*t/(6*f.m*f.T),v=f.v+f.F0*t/f.m+(F-f.F0)*t*t/(2*f.m*f.T),N=f.m*g;
 const w=(pressure-f.left)/(f.right-f.left);
 return {x,v,force,pressure,normal:[N*(1-w),N*w],shear:[force*(1-w),force*w],M:N*(x-pressure)-f.z*force};
}
function proposal(f,F,p){const end=point(f,F,p,f.T),r=ranges(f);
 const dL=f.T*(r.N*(f.x+f.v*f.T/2+(3*f.F0+F)*f.T*f.T/(24*f.m)-(f.p0+p)/2)-f.z*(f.F0+F)/2);
 return {F,p,x:end.x,v:end.v,L:f.L0+dL,J:(f.F0+F)*f.T/2,startF:f.F0,startP:f.p0};
}
function propose(f,mode){
 if(!scope(f)||![0,1].includes(mode))return {proposal:null,branches:0};
 const r=ranges(f),{a,b}=relation(f,r);
 let lo=r.fl,hi=r.fu,branches=1;
 if(mode===1){
  if(Math.abs(b)<1e-15){if(a<r.pl-eps||a>r.pu+eps)return {proposal:null,branches};}
  else {const u=(r.pl-a)/b,v=(r.pu-a)/b;lo=Math.max(lo,Math.min(u,v));hi=Math.min(hi,Math.max(u,v));}
  branches++;
 }
 if(lo>hi+eps)return {proposal:null,branches};
 const F=clamp(f.Frequest,lo,hi),p=a+b*F;
 return {proposal:proposal(f,F,p),branches};
}
// Independent reference: clip the line (integral torque from exact
// 3/8 quadrature) against rectangle edges. Do not use candidate relation or
// candidate kinematics. Linear endpoint force integral, pressure integral,
// and double integration of force independently use cubic Hermite constants.
function independently(f,F,p){
 const N=f.m*g,T=f.T;
 const x1=f.x+T*f.v+T*T*(2*f.F0+F)/(6*f.m),v1=f.v+T*(f.F0+F)/(2*f.m);
 const xat=u=>(2*u**3-3*u*u+1)*f.x+(u**3-2*u*u+u)*T*f.v+(-2*u**3+3*u*u)*x1+(u**3-u*u)*T*v1;
 const moment=u=>N*(xat(u)-(1-u)*f.p0-u*p)-f.z*((1-u)*f.F0+u*F);
 return {L:f.L0+T/8*(moment(0)+3*moment(1/3)+3*moment(2/3)+moment(1)),x:x1,v:v1,J:T*(f.F0+F)/2};
}
function oracle(f){
 if(!scope(f))return {ok:false,reason:'scope',branches:0};
 const r=ranges(f);if(r.fl>r.fu+eps||r.pl>r.pu+eps)return {ok:false,reason:'bounds',branches:0};
 const edges=[[r.fl,r.pl,r.fl,r.pu],[r.fl,r.pu,r.fu,r.pu],[r.fu,r.pu,r.fu,r.pl],[r.fu,r.pl,r.fl,r.pl]],points=[];
 for(const [a,b,c,d] of edges){
  const C=independently(f,a,b).L-f.L1,D=independently(f,c,d).L-f.L1;
  if(Math.abs(C)<=1e-10)points.push([a,b]);if(Math.abs(D)<=1e-10)points.push([c,d]);
  if(C*D<0){const t=C/(C-D);points.push([a+t*(c-a),b+t*(d-b)]);}
 }
 if(!points.length)return {ok:false,reason:'empty',branches:4};
 points.sort((a,b)=>a[0]-b[0]);const a=points[0],b=points.at(-1),F=clamp(f.Frequest,a[0],b[0]);
 const t=b[0]-a[0]>1e-12?(F-a[0])/(b[0]-a[0]):0,p=a[1]+t*(b[1]-a[1]);
 return {ok:true,F,p,...independently(f,F,p),branches:4};
}
function admission(f,q){
 const bad=reason=>({ok:false,reason});
 if(!scope(f)||!q||!['F','p','x','v','L','J','startF','startP'].every(k=>finite(q[k])))return bad('scope');
 const r=ranges(f);
 if(Math.abs(q.startF-f.F0)>eps||Math.abs(q.startP-f.p0)>eps)return bad('continuity');
 if(q.F<r.fl-eps||q.F>r.fu+eps||q.p<r.pl-eps||q.p>r.pu+eps)return bad('support-friction-rate');
 const w=independently(f,q.F,q.p),linear=Math.abs(f.m*(q.v-f.v)-q.J),angular=Math.max(Math.abs(w.L-f.L1),Math.abs(w.L-q.L)),position=Math.abs(w.x-q.x),impulse=Math.abs(w.J-q.J);
 // At every u in [0,1], affine F and p preserve friction and support
 // through convexity. N_j affine, T_j=F N_j/N implies both point cones.
 // Supplemental sample verifies force/torque reconstruction separately.
 let pointResidual=0,cone=0,negative=0,pointRate=0,prev=null;
 for(let k=0;k<=12;k++){
  const u=k/12,t=f.T*u,z=point(f,q.F,q.p,t),N=r.N;
  pointResidual=Math.max(pointResidual,Math.abs(z.normal[0]+z.normal[1]-N),
   Math.abs(z.shear[0]+z.shear[1]-z.force),Math.abs((z.normal[0]*f.left+z.normal[1]*f.right)/N-z.pressure),
   Math.abs((z.x-f.left)*z.normal[0]+(z.x-f.right)*z.normal[1]-f.z*(z.shear[0]+z.shear[1])-z.M));
  for(let j=0;j<2;j++){
   cone=Math.max(cone,Math.abs(z.shear[j])-f.mu*z.normal[j]);negative=Math.max(negative,-z.normal[j]);
   if(prev)pointRate=Math.max(pointRate,Math.abs(z.normal[j]-prev.normal[j])/(f.T/12));
  }prev=z;
 }
 const rateExcess=Math.max(0,pointRate-f.maxPointNormalRate,Math.abs(q.F-f.F0)/f.T-f.maxForceRate);
 if(linear>eps||angular>eps||position>eps||impulse>eps||pointResidual>eps||cone>eps||negative>eps||rateExcess>1e-5)return bad('ledger');
 return {ok:true,linear,angular,position,impulse,pointResidual,cone,negative,rateExcess};
}
function seedRng(seed){let s=seed>>>0;return ()=>{s=(Math.imul(s,1664525)+1013904223)>>>0;return s/4294967296;};}
function fixtures({family,seed,count}){
 if(![0,1].includes(family)||!Number.isSafeInteger(seed)||!Number.isSafeInteger(count)||count<1||count>10000)throw Error('fixture');
 const R=seedRng(seed),mix=(a,b)=>a+(b-a)*R(),out=[];
 for(let i=0;i<count;i++){
  const m=mix(50,94),z=mix(.60,1.02),T=family?mix(.00018,.016):mix(.0004,.020),N=m*g,span=mix(.14,.34),left=mix(-2,2),right=left+span,mu=mix(.30,.76),maxForceRate=mix(900,6400),maxPointNormalRate=mix(400,3100);
  const F0=mix(-.18,.18)*N,p0=left+span*mix(.13,.87),x0=p0+z*F0/N+(i%5===0?mix(-.015,.015):0),v=mix(-.4,.4),L0=mix(-.7,.7),f={m,z,T,x:x0,v,F0,p0,Frequest:0,L0,L1:L0,left,right,mu,maxForceRate,maxPointNormalRate,planar:true,fixedSupport:true,constantHeight:true,constantNormal:true};
  const r=ranges(f),wF=mix(r.fl,r.fu),wp=mix(r.pl,r.pu);
  f.L1=independently(f,wF,wp).L; // witness only; solver never sees it
  f.Frequest=i%2?mix(r.fl,r.fu):F0+mix(-3,3)*maxForceRate*T;
  if(i%11===0)f.L1+=N*span*T*(i%22===0?1:-1); // explicit inaccessible targets
  if(i%29===0)f.constantHeight=false;
  out.push(f);
 }return out;
}
function evaluate(profile,fixture){
 const fs=fixtures(fixture);let opportunities=0,unknown=0,accepted=0,withheld=0,invalidAdmitted=0,oracleFailures=0,branches=0,oracleBranches=0,loss=0,maxForceDiff=0,maxPressureDiff=0,linear=0,angular=0,position=0,impulse=0,pointResidual=0,cone=0,rateExcess=0;
 if(![0,1].includes(profile.mode))return {ok:false,loss:1,reason:'profile'};
 for(const f of fs){
  const o=oracle(f),p=propose(f,profile.mode),a=admission(f,p.proposal);branches+=p.branches;oracleBranches+=o.branches;
  if(!o.ok){unknown++;if(a.ok)invalidAdmitted++;continue;}
  opportunities++;
  const ref=admission(f,{F:o.F,p:o.p,x:o.x,v:o.v,L:o.L,J:o.J,startF:f.F0,startP:f.p0});
  if(!ref.ok){oracleFailures++;continue;}
  if(!a.ok){withheld++;loss+=1;continue;}
  accepted++;const q=p.proposal;
  const fErr=Math.abs(q.F-o.F),pErr=Math.abs(q.p-o.p);maxForceDiff=Math.max(maxForceDiff,fErr);maxPressureDiff=Math.max(maxPressureDiff,pErr);
  if(fErr>eps||pErr>eps)loss+=Math.min(1,fErr/Math.max(1,f.maxForceRate*f.T));
  linear=Math.max(linear,a.linear);angular=Math.max(angular,a.angular);position=Math.max(position,a.position);impulse=Math.max(impulse,a.impulse);pointResidual=Math.max(pointResidual,a.pointResidual);cone=Math.max(cone,a.cone);rateExcess=Math.max(rateExcess,a.rateExcess);
 }
 return {ok:opportunities>0&&invalidAdmitted===0&&oracleFailures===0,loss:opportunities?loss/opportunities:1,opportunities,unknown,accepted,withheld,invalidAdmitted,oracleFailures,branches,oracleBranches,maxForceDiff,maxPressureDiff,linear,angular,position,impulse,pointResidual,cone,rateExcess};
}
module.exports={scope,ranges,relation,point,proposal,propose,independently,oracle,admission,fixtures,evaluate};
