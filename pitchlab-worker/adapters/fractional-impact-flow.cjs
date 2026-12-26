'use strict';
// Artificial, single event, fixed-normal plane and sphere; constant linear
// acceleration and axial torque per phase. No human/support feasibility claim.
// Uses the published endpoint reduced mobility solve at the *actual* local event.
const impact=require('./reduced-contact-impulse.cjs');
const add=(a,b)=>a.map((v,i)=>v+b[i]), sub=(a,b)=>a.map((v,i)=>v-b[i]), scale=(a,k)=>a.map(v=>v*k);
const dot=(a,b)=>a.reduce((s,v,i)=>s+v*b[i],0), norm=a=>Math.hypot(...a), cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const zeros=[0,0,0], EPS=2e-8, unit=a=>scale(a,1/norm(a)), finite=x=>typeof x==='number'&&Number.isFinite(x),
 vec=x=>Array.isArray(x)&&x.length===3&&x.every(v=>finite(v)&&Math.abs(v)<1000),
 near=(a,b,t=EPS)=>finite(a)&&finite(b)&&Math.abs(a-b)<=t*Math.max(1,Math.abs(a),Math.abs(b)),
 nearv=(a,b,t=EPS)=>vec(a)&&vec(b)&&norm(sub(a,b))<=t*Math.max(1,norm(a),norm(b));
const clone=structuredClone;
function flowValid(a){return a&&['body','ball','point'].every(k=>vec(a[k]))&&finite(a.yaw)&&Math.abs(a.yaw)<1000}
function stateValid(s){return s&&['p','v','pb','vb','q','vq','w'].every(k=>vec(s[k]))&&['yaw','heading','t'].every(k=>finite(s[k])&&Math.abs(s[k])<1000)}
function scope(f){return Boolean(f&&f.instantSupportImpulseKnownZero===true&&f.fixedNormal===true&&f.singleEvent===true&&
 [f.M,f.mEff,f.mb,f.r,f.I,f.Iyaw,f.e,f.mu,f.dt].every(finite)&&f.M>=1&&f.M<=200&&f.mEff>=.02&&f.mEff<f.M&&f.mb>=.02&&f.mb<=10&&f.r>=.01&&f.r<=1&&f.I>=1e-7&&f.I<10&&f.Iyaw>=.01&&f.Iyaw<1000&&f.e>=0&&f.e<=1&&f.mu>=0&&f.mu<=2&&f.dt>=1e-5&&f.dt<=.1&&vec(f.n)&&Math.abs(norm(f.n)-1)<1e-11&&stateValid(f.start)&&flowValid(f.pre)&&flowValid(f.post))}
function advance(s,a,h){
 const out=clone(s);
 for(const [p,v,k] of [['p','v','body'],['pb','vb','ball'],['q','vq','point']]){
  out[p]=add(add(s[p],scale(s[v],h)),scale(a[k],.5*h*h));out[v]=add(s[v],scale(a[k],h));
 }
 out.heading=s.heading+s.yaw*h+.5*a.yaw*h*h;out.yaw=s.yaw+a.yaw*h;out.t=s.t+h;
 return out;
}
const gap=(f,s)=>dot(sub(s.pb,s.q),f.n)-f.r;
const closing=(f,s)=>dot(sub(s.vb,s.vq),f.n);
function root(f){
 // Certified monotone closing interval only. Other roots intentionally unknown.
 const g0=gap(f,f.start),e=advance(f.start,f.pre,f.dt),g1=gap(f,e);
 if(g0<=1e-9||g1>=-1e-9||Math.max(closing(f,f.start),closing(f,e))>=-1e-8)return null;
 let l=0,h=f.dt;
 for(let i=0;i<52;i++){const mid=(l+h)/2;if(gap(f,advance(f.start,f.pre,mid))>0)l=mid;else h=mid}
 const tau=(l+h)/2;return tau>1e-8*f.dt&&tau<(1-1e-8)*f.dt?tau:null;
}
function solveAt(f,s,tau){
 // A local endpoint solve: geometry and arm evaluated at the verified split state.
 const point=sub(s.pb,scale(f.n,f.r)),arm=sub(point,s.p);
 const iface={M:f.M,mEff:f.mEff,mb:f.mb,r:f.r,I:f.I,e:f.e,mu:f.mu,dt:tau,tau,V:s.v,q:s.vq,vb:s.vb,w:s.w,n:f.n,p:s.p,pb:s.pb,pq:s.q,yaw:true,yawI:f.Iyaw,yawRate:s.yaw,yawArm:arm,externalImpulseKnownZero:true,translationalModel:true};
 if(!impact.scope(iface))return null;
 const out=impact.solve(iface,1);
 if(out.state!=='witness'||!out.closing)return null;
 const o=out.output,post={...clone(s),v:o.V,vq:o.q,vb:o.vb,w:o.w,yaw:o.omega};
 return {time:s.t,fraction:tau/f.dt,normal:clone(f.n),point,arm,pre:clone(s),post,J:o.J,seed:{p:clone(s.q),v:clone(o.q),a:clone(f.pre.point)}};
}
// Different oracle: quadratic formula (stable positive root), closed phase flow;
// impulse restitution/friction directly in world coordinates, not solveAt.
function oracle(f){
 if(!scope(f))return null;
 const C=gap(f,f.start),B=closing(f,f.start),A=.5*dot(sub(f.pre.ball,f.pre.point),f.n);
 if(C<=1e-9||C+B*f.dt+A*f.dt*f.dt>=-1e-9||Math.max(B,B+2*A*f.dt)>=-1e-8)return null;
 const D=B*B-4*A*C;if(D<=0)return null;const tau=2*C/(-B+Math.sqrt(D));
 if(!(tau>1e-8*f.dt&&tau<(1-1e-8)*f.dt))return null;
 function drift(s,a,h){const o={...s}; for(const [p,v,k] of [['p','v','body'],['pb','vb','ball'],['q','vq','point']]){o[v]=s[v].map((x,i)=>x+h*a[k][i]);o[p]=s[p].map((x,i)=>x+.5*h*(s[v][i]+o[v][i]));}o.yaw=s.yaw+h*a.yaw;o.heading=s.heading+.5*h*(s.yaw+o.yaw);o.t=s.t+h;return o}
 const pre=drift(f.start,f.pre,tau),point=sub(pre.pb,scale(f.n,f.r)),arm=sub(point,pre.p),k=1/f.mEff-1/f.M,a=[-arm[1],arm[0],0];
 if(k-dot(a,a)/f.Iyaw<=1e-5||tau<1e-6)return null;
 const offset=scale(f.n,-f.r),u=sub(add(pre.vb,cross(pre.w,offset)),pre.vq),vn=dot(u,f.n),inv=1/f.mb+1/f.mEff;
 const nn=-(1+f.e)*vn/inv;if(!(nn>0))return null;
 const ut=sub(u,scale(f.n,vn)),t=norm(ut),jT=t===0?zeros:scale(ut,-Math.min(f.mu*nn/t,1/(inv+f.r*f.r/f.I)));
 const J=add(scale(f.n,nn),jT),dyaw=-dot(a,J)/f.Iyaw;
 const post={...pre,v:sub(pre.v,scale(J,1/f.M)),vq:sub(pre.vq,scale(J,1/f.mEff)),vb:add(pre.vb,scale(J,1/f.mb)),w:add(pre.w,scale(cross(offset,J),1/f.I)),yaw:pre.yaw+dyaw};
 const tail=f.dt-tau,G=dot(sub(f.post.ball,f.post.point),f.n),opening=closing(f,post);
 if(opening<=1e-8||Math.min(opening,opening+G*tail)<=1e-8)return null; // no second collision proven in monotone remainder
 return {tau,point,arm,J,pre,post,end:drift(post,f.post,tail),a,k};
}
const equalState=(a,b)=>stateValid(a)&&stateValid(b)&&['p','v','pb','vb','q','vq','w'].every(k=>nearv(a[k],b[k]))&&['yaw','heading','t'].every(k=>near(a[k],b[k]));
function propose(f,mode,n=1){
 if(!scope(f)||![1,2,4,8].includes(n))return null;
 const tau=root(f);if(tau==null)return null;
 let s=clone(f.start),flow=[];
 const phase=(h,a,tag)=>{for(let i=0;i<n;i++){const before=clone(s);s=advance(s,a,h/n);flow.push({phase:tag,h:h/n,before,after:clone(s),acceleration:clone(a)});}};
 phase(mode===0?f.dt:tau,f.pre,'prefix'); // old delayed-endpoint alternative; guarded rejection, not live legacy behavior
 const ev=solveAt(f,s,tau);if(!ev)return null;
 s=clone(ev.post);
 if(mode!==0)phase(f.dt-tau,f.post,'suffix');
 return {subdivisions:n,fraction:ev.fraction,flow,event:ev,end:s};
}
function admission(f,p,o=oracle(f)){
 if(!o||!p||!p.event||!p.end||![1,2,4,8].includes(p.subdivisions)||!Array.isArray(p.flow)||p.flow.length!==2*p.subdivisions)return {ok:false,reason:'structure'};
 const n=p.subdivisions,e=p.event;
 if(!near(p.fraction,o.tau/f.dt,1e-10)||!near(e.fraction,o.tau/f.dt,1e-10)||!near(e.time,f.start.t+o.tau,1e-11)||!nearv(e.normal,f.n,1e-11)||!nearv(e.point,o.point)||!nearv(e.arm,o.arm)||!nearv(e.J,o.J)||!equalState(e.pre,o.pre)||!equalState(e.post,o.post)||!e.seed||!nearv(e.seed.p,o.pre.q)||!nearv(e.seed.v,o.post.vq)||!nearv(e.seed.a,f.pre.point))return {ok:false,reason:'event/motion-seed'};
 let s=f.start,phaseSum=[0,0],force=[0,0,0],ballForce=[0,0,0],torque=0,maxStep=0;
 for(let i=0;i<p.flow.length;i++){
  const seg=p.flow[i],ix=i<n?0:1,a=ix?f.post:f.pre,h=(ix?f.dt-o.tau:o.tau)/n;
  if(i===n)s=e.post;
  if(!seg||seg.phase!==(ix?'suffix':'prefix')||!near(seg.h,h,1e-12)||!flowValid(seg.acceleration)||!['body','ball','point'].every(k=>nearv(seg.acceleration[k],a[k]))||!near(seg.acceleration.yaw,a.yaw)||!equalState(seg.before,s)||!equalState(seg.after,advance(s,a,h)))return {ok:false,reason:'flow/ownership'};
  phaseSum[ix]+=seg.h;force=add(force,scale(a.body,f.M*seg.h));ballForce=add(ballForce,scale(a.ball,f.mb*seg.h));torque+=f.Iyaw*a.yaw*seg.h;
  maxStep=Math.max(maxStep,Math.abs(seg.after.t-seg.before.t-seg.h));s=seg.after;
  if(i===n-1&&!equalState(s,e.pre))return {ok:false,reason:'pre-event-link'};
 }
 if(!equalState(s,p.end)||!equalState(p.end,o.end))return {ok:false,reason:'terminal/ownership'};
 const momentum=norm(sub(add(scale(sub(p.end.v,f.start.v),f.M),scale(sub(p.end.vb,f.start.vb),f.mb)),add(force,ballForce)));
 const yaw=Math.abs(f.Iyaw*(p.end.yaw-f.start.yaw)-torque+dot(o.a,e.J));
 const pointRecoil=norm(add(sub(e.post.vq,e.pre.vq),scale(e.J,1/f.mEff)));
 const rootGap=Math.abs(gap(f,e.pre)),endGap=gap(f,p.end),position=norm(sub(p.end.p,o.end.p)),time=Math.abs(phaseSum[0]+phaseSum[1]-f.dt);
 if([momentum,yaw,pointRecoil,rootGap,time,maxStep].some(x=>!finite(x)||x>EPS)||endGap<0)return {ok:false,reason:'closure'};
 return {ok:true,momentum,yaw,pointRecoil,rootGap,endGap,position,time,maxStep};
}
function rng(seed){return()=>{seed=(Math.imul(seed,1664525)+1013904223)>>>0;return seed/4294967296}}
function fixtures(spec){
 const r=rng(spec.seed),out=[];
 for(let j=0;j<spec.count;j++){
  const fam=spec.family??0,rv=k=>Array.from({length:3},()=>k*(2*r()-1)),ang=2*Math.PI*r(),n=fam?unit(rv(1)):[Math.cos(ang),Math.sin(ang),0],dt=.001+.024*r(),tau=dt*(.03+.94*r()),rB=.05+.18*r(),M=35+90*r(),mEff=1+8*r(),mb=.2+.7*r(),p=rv(4),q=add(p,rv(.45)),v=rv(2),vq=add(v,rv(2)),speed=.15+2.2*r(),dv=rv(1),rel=sub(dv,scale(n,dot(dv,n))),vb=add(vq,add(rel,scale(n,-speed))),pre={body:rv(3),ball:rv(1),point:rv(1),yaw:4*(r()-.5)},post={body:rv(3),ball:rv(1),point:rv(1),yaw:4*(r()-.5)};
  const A=dot(sub(pre.ball,pre.point),n),g0=speed*tau-.5*A*tau*tau;
  // Force suffix relative state to be opening without replacing a position.
  const D=dot(sub(post.ball,post.point),n);if(D<0)post.ball=add(post.ball,scale(n,-D));
  const pb=add(q,scale(n,rB+g0)),I=mb*rB*rB*.4,Iyaw=3+22*r();
  const f={M,mEff,mb,r:rB,I,Iyaw,e:.15+.8*r(),mu:r(),dt,n,start:{p,v,pb,vb,q,vq,w:rv(4),yaw:2*r()-1,heading:rv(1)[0],t:rv(.3)[0]},pre,post,instantSupportImpulseKnownZero:true,fixedNormal:true,singleEvent:true};
  if(j%19===18)f.instantSupportImpulseKnownZero=false;
  else if(j%23===22)f.singleEvent=false;
  else if(j%29===28)f.start.pb=add(q,scale(n,rB-.001));
  else if(j%31===30)f.start.vb=add(vq,scale(n,1));
  out.push(f);
 }
 return out;
}
function evaluate(profile,spec){
 let opportunities=0,unknown=0,withheld=0,accepted=0,invalidAdmitted=0,guardRegressions=0,flowSteps=0,oracleFailures=0;
 const maxima={momentum:0,yaw:0,pointRecoil:0,rootGap:0,position:0,time:0,maxStep:0},refinement={position:0,velocity:0,yaw:0,ballVelocity:0};
 for(const f of fixtures(spec)){
  const o=oracle(f);if(!o){unknown++;const p=propose(f,profile.mode);if(admission(f,p,o).ok)invalidAdmitted++;continue}opportunities++;
  let first=null;
  for(const n of [1,2,4,8]){
   const p=propose(f,profile.mode,n);flowSteps+=p?.flow.length??0;
   const a=admission(f,p,o);
   if(!a.ok){withheld++;if(profile.mode===1)oracleFailures++;continue}accepted++;
   if(!first)first=p;
   else{refinement.position=Math.max(refinement.position,norm(sub(first.end.p,p.end.p)));refinement.velocity=Math.max(refinement.velocity,norm(sub(first.end.v,p.end.v)));refinement.yaw=Math.max(refinement.yaw,Math.abs(first.end.yaw-p.end.yaw));refinement.ballVelocity=Math.max(refinement.ballVelocity,norm(sub(first.end.vb,p.end.vb)));}
   if(!equalState(p.end,o.end))invalidAdmitted++;
   Object.keys(maxima).forEach(k=>maxima[k]=Math.max(maxima[k],a[k]));
  }
 }
 const total=4*opportunities;
 return {ok:!invalidAdmitted&&!guardRegressions&&!oracleFailures,loss:total?withheld/total:0,opportunities,unknown,withheld,accepted,invalidAdmitted,guardRegressions,oracleFailures,flowSteps,...maxima,...Object.fromEntries(Object.entries(refinement).map(([k,v])=>['refine'+k,v]))};
}
module.exports={scope,advance,root,oracle,solveAt,propose,admission,fixtures,evaluate};
