'use strict';
// PitchLab v0.72 ball-only numerical capability; standalone CommonJS wrapper.
const window={};

(function(){const aero={mu:1.81e-5,rho:1.225},rad=.11;function coefficients(re,sp,perp,reverse=false){
  // Kiratidis & Leinweber, 式(5),(7)–(9), 表1の Teamgeist パラメータ。
  // ρ を変えた場合、標準環境で同じ Re になる対気速度に換算。測定域外の補正は頭打ちにする。
  const u=Math.min(35,re*aero.mu/(2*rad*aero.rho));
  const base=.144+.3487/(1+Math.exp((u-12.58)/1.071))+
    .01*(u-23.17)/(35-23.17)/(1+Math.exp((23.17-u)/1.071));
  const cd=base+.514*Math.min(.31,sp);
  const cl=1.15*Math.min(.31,perp)**.83*Math.max(0,.4927-cd)/(.4927-.24166);
  return {cd,cl};
}
window.PitchLab={coefficients};})();

(function(root){'use strict';
const V=(x=0,y=0,z=0)=>[x,y,z], add=(a,b)=>a.map((x,i)=>x+b[i]), sub=(a,b)=>a.map((x,i)=>x-b[i]), mul=(a,k)=>a.map(x=>x*k), dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0), cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]], norm=a=>Math.hypot(...a), unit=a=>norm(a)>1e-12?mul(a,1/norm(a)):V(), clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const spinTools={};
function flightFrame(v){
 if(!valid3(v))throw RangeError('速度は有限の3成分です');
 const forward=norm(v)>1e-12?unit(v):[1,0,0],h=Math.hypot(forward[0],forward[1]);
 const left=h>1e-12?[-forward[1]/h,forward[0]/h,0]:[0,1,0];
 return {forward,left,up:cross(forward,left),fallback:norm(v)<=1e-12};
}
spinTools.frame=flightFrame;
function composeSpin(v,{back=0,side=0,gyro=0}={}){
 if(![back,side,gyro].every(Number.isFinite))throw RangeError('回転数は有限値です');
 const f=flightFrame(v);return mul(add(add(mul(f.left,-back),mul(f.up,side)),mul(f.forward,gyro)),Math.PI/30);
}
spinTools.compose=composeSpin;
function decomposeSpin(v,w){
 if(!valid3(w))throw RangeError('角速度は有限の3成分です');
 const f=flightFrame(v),k=30/Math.PI;return {back:-dot(w,f.left)*k,side:dot(w,f.up)*k,gyro:dot(w,f.forward)*k,total:norm(w)*k};
}
spinTools.decompose=decomposeSpin;
function axisSpin(azimuth,elevation,rpm){
 if(![azimuth,elevation,rpm].every(Number.isFinite)||Math.abs(elevation)>90||rpm<0)throw RangeError('軸の仰角は±90度、回転数は0以上です');
 const a=azimuth*Math.PI/180,e=elevation*Math.PI/180,k=rpm*Math.PI/30;
 return [Math.cos(e)*Math.cos(a)*k,Math.cos(e)*Math.sin(a)*k,Math.sin(e)*k];
}
function polarSpin(w){if(!valid3(w))throw RangeError('角速度は有限の3成分です');const speed=norm(w);return {rpm:speed*30/Math.PI,azimuth:speed?Math.atan2(w[1],w[0])*180/Math.PI:0,elevation:speed?Math.atan2(w[2],Math.hypot(w[0],w[1]))*180/Math.PI:90,defined:speed>1e-12,axis:unit(w)};}
spinTools.axis=axisSpin;spinTools.polar=polarSpin;
function describeSpin(v,w,c){
 if(!valid3(v)||!valid3(w))throw RangeError('速度・角速度は有限の3成分です');
 const u=v,speed=norm(u),rpm=norm(w)*30/Math.PI,along=speed>1e-12?dot(w,unit(u)):0;
 const transverse=speed>1e-12?norm(cross(w,unit(u))):0,defined=speed>1e-12&&norm(w)>1e-12;
 const f=force(v,w,c);
 return {...decomposeSpin(u,w),rpm,gyroRPM:along*30/Math.PI,effectiveRPM:transverse*30/Math.PI,angle:defined?Math.acos(clamp(dot(unit(w),unit(u)),-1,1))*180/Math.PI:null,axisDefined:defined,airspeed:speed,spinRatio:f.spinRatio,perpRatio:f.perpRatio,lift:f.lift.slice(),drag:f.drag.slice()};
}
spinTools.describe=describeSpin;
function normaliseQ(q){
 if(!Array.isArray(q)||q.length!==4||!q.every(Number.isFinite))throw RangeError('姿勢は有限4成分です');
 const scale=Math.max(...q.map(Math.abs));if(scale===0)throw RangeError('姿勢の長さは0にできません');
 const a=q.map(x=>x/scale),n=norm(a);if(scale*n<=1e-12)throw RangeError('姿勢の長さが小さすぎます');return a.map(x=>x/n);
}
function multiplyQ(a,b){
 if(![a,b].every(q=>Array.isArray(q)&&q.length===4&&q.every(Number.isFinite)))throw RangeError('姿勢の積は有限4成分を指定します');
 const out=[a[0]*b[0]-dot(a.slice(1),b.slice(1)),...add(add(mul(b.slice(1),a[0]),mul(a.slice(1),b[0])),cross(a.slice(1),b.slice(1)))];
 if(!out.every(Number.isFinite))throw RangeError('姿勢の積が数値範囲を超えました');return out;
}
function rotateQ(q,v){if(!valid3(v))throw RangeError('回転対象は3成分です');q=normaliseQ(q);const t=mul(cross(q.slice(1),v),2);return add(add(v,mul(t,q[0])),cross(q.slice(1),t));}
function turnQ(q,delta){if(!valid3(delta)||!Number.isFinite(norm(delta)))throw RangeError('回転量は有限の3成分です');const angle=norm(delta),k=angle>1e-12?Math.sin(angle/2)/angle:.5;return normaliseQ(multiplyQ([Math.cos(angle/2),...mul(delta,k)],normaliseQ(q)));}
function posePath(q,wa,wb,h,tXY=h,tZ=h){
 if(![wa,wb].every(valid3)||![h,tXY,tZ,norm(wa),norm(wb)].every(Number.isFinite)||h<0||tXY<0||tZ<0||tXY>h||tZ>h)throw RangeError('姿勢積分の角速度・時間が不正です');
 if(h===0)return normaliseQ(q);
 const end=[tXY,tXY,tZ].map(x=>clamp(x,0,h)),cuts=[0,...new Set(end.filter(x=>x>0&&x<h)),h].sort((a,b)=>a-b);
 const omega=t=>wa.map((x,i)=>end[i]>1e-15?x+(wb[i]-x)*Math.min(1,t/end[i]):wb[i]);
 let out=normaliseQ(q);
 for(let k=1;k<cuts.length;k++){
  const begin=cuts[k-1],len=cuts[k]-begin,a0=omega(begin),a1=omega(cuts[k]);
  if(norm(cross(unit(a0),unit(a1)))<1e-12){out=turnQ(out,mul(add(a0,a1),len/2));continue}
  const n=Math.max(1,Math.ceil(Math.max(norm(a0),norm(a1))*len/.2));
  if(n>4096)throw RangeError('変化する回転軸の積分が計算上限を超えました');const dt=len/n;
  for(let j=0;j<n;j++){
   const t=begin+j*dt,f=(z,time)=>mul(multiplyQ([0,...omega(time)],z),.5),a=f(out,t),b=f(add(out,mul(a,dt/2)),t+dt/2),d=f(add(out,mul(b,dt/2)),t+dt/2),e=f(add(out,mul(d,dt)),t+dt);
   out=normaliseQ(add(out,mul(add(add(a,mul(b,2)),add(mul(d,2),e)),dt/6)));
  }
 }
 return out;
}
spinTools.pose={path:posePath,normalise:normaliseQ,multiply:multiplyQ,rotate:rotateQ,turn:turnQ};
const STILL_AIR=Object.freeze([0,0,0]);
const defaults={liftProjection:1,m:.43,r:.11,g:9.81,rho:1.225,muAir:1.81e-5,wind:STILL_AIR,loss:10,eGround:.55,muGround:.45,muRoll:.025,muTwist:.018,ePost:.6,muPost:.2,eNet:.1,muNet:.4,dt:1/480};
function config(o={}){const c={...defaults,...o};for(const k of Object.keys(defaults)){if(k==='wind')continue;if(!Number.isFinite(c[k])||c[k]<0)throw Error('Invalid '+k);}if(![0,1].includes(c.liftProjection)||c.m<=0||c.r<=0||c.muAir<=0||c.dt<=0||c.dt>1/240||c.loss>=100||[c.eGround,c.ePost,c.eNet].some(e=>e>1)||!Array.isArray(c.wind)||c.wind.length!==3||!c.wind.every(Number.isFinite))throw Error('Invalid configuration');c.wind=STILL_AIR;c.I=2*c.m*c.r*c.r/3;c.inverseMass=1/c.m;c.aeroScale=.5*c.rho*Math.PI*c.r*c.r;c.reScale=2*c.r*c.rho/c.muAir;c.spinDecay=Math.log1p(-c.loss/100)/18*c.rho/1.225;c.gravity=Object.freeze([0,0,-c.g*(c.m-c.rho*4*Math.PI*c.r**3/3)]);return Object.freeze(c);}
function state(p=V(0,0,.11),v=V(),w=V(),q=[1,0,0,0]){if(![p,v,w].every(a=>Array.isArray(a)&&a.length===3&&a.every(Number.isFinite)))throw Error('Invalid state');return {p:p.slice(),v:v.slice(),w:w.slice(),q:normaliseQ(q),t:0,events:[],out:false};}
function force(v,w,c){
 const u=v,s=norm(v),omega=norm(w),cr=cross(w,v),crossSpeed=norm(cr),q=c.aeroScale*s*s,Re=c.reScale*s,sp=s>1e-10?c.r*omega/s:0,perp=s>1e-10?c.r*crossSpeed/(s*s):0;
 const axisFactor=s>1e-12&&omega>1e-12?clamp(crossSpeed/(omega*s),0,1):0,coeff=root.PitchLab.coefficients(Re,sp,c.liftProjection===1?sp:perp),effectiveCL=coeff.cl*(c.liftProjection===1?axisFactor:1);
 const drag=mul(u,s>1e-12?-q*coeff.cd/s:0),lift=mul(cr,crossSpeed>1e-12?q*effectiveCL/crossSpeed:0),alpha=mul(w,c.spinDecay*s),torque=mul(alpha,c.I),gravity=c.gravity;
 return {a:[(drag[0]+lift[0])*c.inverseMass,(drag[1]+lift[1])*c.inverseMass,(drag[2]+lift[2]+gravity[2])*c.inverseMass],alpha,drag,lift,torque,gravity,airspeed:s,Re,spinRatio:sp,perpRatio:perp,cd:coeff.cd,cl:effectiveCL,clReference:coeff.cl,axisFactor,rangeExceeded:sp>.31||Re*1.81e-5/(2*.11*1.225)>35};
}
function air(s,c,h){const f=(v,w)=>force(v,w,c),a=f(s.v,s.w),v2=add(s.v,mul(a.a,h/2)),w2=add(s.w,mul(a.alpha,h/2)),b=f(v2,w2),v3=add(s.v,mul(b.a,h/2)),w3=add(s.w,mul(b.alpha,h/2)),d=f(v3,w3),v4=add(s.v,mul(d.a,h)),w4=add(s.w,mul(d.alpha,h)),e=f(v4,w4),sum=(x,y,z,k)=>mul(add(add(x,mul(y,2)),add(mul(z,2),k)),h/6);return {...s,q:turnQ(s.q||[1,0,0,0],sum(s.w,w2,w3,w4)),p:add(s.p,sum(s.v,v2,v3,v4)),v:add(s.v,sum(a.a,b.a,d.a,e.a)),w:add(s.w,sum(a.alpha,b.alpha,d.alpha,e.alpha)),t:s.t+h};}
function valid3(x){return Array.isArray(x)&&x.length===3&&x.every(Number.isFinite)}
function impulse(s,J,offset,c){
  if(!valid3(J)||!valid3(offset))throw TypeError('衝撃量・作用点は有限の3成分です');
  return {...s,v:add(s.v,mul(J,1/c.m)),w:add(s.w,mul(cross(offset,J),1/c.I))};}
function collide(s,n,e,mu,c){
  if(!valid3(n)||norm(n)<=1e-12||!Number.isFinite(e)||e<0||e>1||!Number.isFinite(mu)||mu<0)throw RangeError('不正な接触条件');
  n=unit(n);
  const r=mul(n,-c.r),u=add(s.v,cross(s.w,r)),vn=dot(u,n);if(vn>=0)return s;const jn=-(1+e)*c.m*vn,ut=sub(u,mul(n,vn)),jt=Math.min(mu*jn,norm(ut)/(1/c.m+c.r*c.r/c.I));return impulse(s,add(mul(n,jn),mul(unit(ut),-jt)),r,c);}
function impact(a,n,type,e,mu,c){
 const b=collide(a,n,e,mu,c);
 if(b===a)return a;
 const J=mul(sub(b.v,a.v),c.m);
 return {...b,events:a.events.concat({type,t:a.t,p:a.p.slice(),n:n.slice(),J,inV:a.v.slice(),outV:b.v.slice(),inW:a.w.slice(),outW:b.w.slice()})};
}
function support(s,c,h){
 const f=force(s.v,s.w,c),N=Math.max(0,-f.a[2]*c.m);
 if(f.a[2]>0)return air(s,c,h);
 const u=V(s.v[0]-c.r*s.w[1],s.v[1]+c.r*s.w[0],0),speed=norm(u);
 const rel=V(f.a[0]-c.r*f.alpha[1],f.a[1]+c.r*f.alpha[0],0),dir=unit(u);
 const rate=c.muGround*N*(1/c.m+c.r*c.r/c.I)-dot(rel,dir);
 const sideways=norm(sub(rel,mul(dir,dot(rel,dir))));
 if(speed>1e-9&&rate>0&&sideways*h<1e-9){
   const t=speed/rate;
   if(t<h-1e-12)return supportCore(supportCore(s,c,t,false),c,h-t,true);
 }
 return supportCore(s,c,h,true);
}
function supportCore(s,c,h,rolling){
 const f=force(s.v,s.w,c),N=Math.max(0,-f.a[2]*c.m);
 let travel=h;
 let a={...s,v:add(s.v,mul(f.a,h)),w:add(s.w,mul(f.alpha,h))};
 a.v[2]=0;
 const r=V(0,0,-c.r),slip=add(a.v,cross(a.w,r));slip[2]=0;
 const jt=Math.min(c.muGround*N*h,norm(slip)/(1/c.m+c.r*c.r/c.I));
 a=impulse(a,mul(unit(slip),-jt),r,c);
 if(rolling&&norm(add(a.v,cross(a.w,r)).slice(0,2))<1e-7){
   const vh=V(a.v[0],a.v[1],0),rate=c.muRoll*N/(c.m+c.I/c.r**2),dv=Math.min(norm(vh),rate*h);
   if(rate>0&&norm(vh)<rate*h&&norm(V(f.a[0],f.a[1],0))<1e-12)travel=norm(vh)/rate;
   a.v=sub(a.v,mul(unit(vh),dv));a.w=[-a.v[1]/c.r,a.v[0]/c.r,a.w[2]];
 }
 const tw=c.muTwist*N*c.r*h/c.I;
 a.w[2]-=Math.sign(a.w[2])*Math.min(Math.abs(a.w[2]),tw);
 const zRate=c.muTwist*N*c.r/c.I+Math.abs(f.alpha[2]),zTime=a.w[2]===0&&zRate>0?Math.min(h,Math.abs(s.w[2])/zRate):h;
 a.q=posePath(s.q||[1,0,0,0],s.w,a.w,h,travel,zTime);
 a.p=add(s.p,mul(add(s.v,a.v),travel/2));a.p[2]=c.r;a.t=s.t+h;return a;
}
const parts=[];for(const k of [-1,1]){const x=k*52.44,back=k*54.5;for(const y of [-3.72,3.72])parts.push({id:'post',lo:V(x,y,0),hi:V(x,y,2.5),r:.06});parts.push({id:'bar',lo:V(x,-3.72,2.5),hi:V(x,3.72,2.5),r:.06});const a=Math.min(x,back),b=Math.max(x,back);parts.push({id:'net',lo:V(back,-3.72,0),hi:V(back,3.72,2.5),r:0},{id:'net',lo:V(a,-3.72,2.5),hi:V(b,3.72,2.5),r:0});for(const y of [-3.72,3.72])parts.push({id:'net',lo:V(a,y,0),hi:V(b,y,2.5),r:0});}
function contact(p,part,c,velocity=V()){
 const q=p.map((x,i)=>clamp(x,part.lo[i],part.hi[i])),d=sub(p,q),l=norm(d);
 let n;
 if(l>1e-12)n=mul(d,1/l);
 else{
   const perp=velocity.map((x,i)=>part.lo[i]===part.hi[i]?-x:0);
   if(norm(perp)>1e-12)n=unit(perp);
   else{
     const axis=part.lo.findIndex((x,i)=>x===part.hi[i]);
     n=V();n[axis]=axis===2?1:-Math.sign(part.lo[axis]||1);
   }
 }
 return {gap:l-c.r-part.r,n};
}
// 移動線分を各面の延長で区切る。区間ごとに最近点までの距離の二乗は二次関数。
function sweepSphere(o,to,part,c){
 const d=sub(to,o),r=c.r+part.r, cuts=[0,1];
 for(let i=0;i<3;i++){
  if(Math.max(o[i],to[i])<part.lo[i]-r-1e-10||Math.min(o[i],to[i])>part.hi[i]+r+1e-10)return null;
  if(Math.abs(d[i])>1e-15)for(const face of [part.lo[i],part.hi[i]]){
   const f=(face-o[i])/d[i];if(f>0&&f<1)cuts.push(f);
  }
 }
 cuts.sort((a,b)=>a-b);
 for(let k=1;k<cuts.length;k++){
  const l=cuts[k-1],h=cuts[k],mid=(l+h)/2;
  let A=0,D=0,C=-r*r;
  for(let i=0;i<3;i++){
   const q=o[i]+mid*d[i];
   if(q>=part.lo[i]&&q<=part.hi[i])continue;
   const a=o[i]-(q<part.lo[i]?part.lo[i]:part.hi[i]);
   A+=d[i]*d[i];D+=a*d[i];C+=a*a;
  }
  const discr=D*D-A*C;
  if(A<1e-24||discr<0)continue;
  const f=(-D-Math.sqrt(discr))/A;
  if(f<l-1e-9||f>h+1e-9)continue;
  const point=add(o,mul(d,clamp(f,0,1))),n=contact(point,part,c,d).n;
  if(dot(n,d)<-1e-14)return {f:clamp(f,0,1),n,part};
 }
 return null;
}
const FIELD_LIMITS=[52.5,34];
function outside(p,c){
 return Math.abs(p[0])>FIELD_LIMITS[0]+c.r || Math.abs(p[1])>FIELD_LIMITS[1]+c.r;
}
// Clip the travelled segment against the two pairs of planes at which the
// whole ball clears a line. A diagonal corner skim may have two crossings.
function mark(a,b,c){
 const was=outside(a.p,c),out=outside(b.p,c),hasExited=!!a.hasExited||was;
 const endState={...b,out,hasExited};
 if(!was&&!out)return endState;

 let enter=-Infinity,leave=Infinity,entryAxes=0,exitAxes=0;
 const delta=sub(b.p,a.p),eps=1e-13;
 for(let axis=0;axis<2;axis++){
  const limit=FIELD_LIMITS[axis]+c.r,start=a.p[axis],d=delta[axis];
  if(d===0){
   if(Math.abs(start)>limit)return endState;
   continue;
  }
  const f0=(-limit-start)/d,f1=(limit-start)/d,lo=Math.min(f0,f1),hi=Math.max(f0,f1);
  if(lo>enter+eps)entryAxes=1<<axis;
  else if(Math.abs(lo-enter)<=eps)entryAxes|=1<<axis;
  if(hi<leave-eps)exitAxes=1<<axis;
  else if(Math.abs(hi-leave)<=eps)exitAxes|=1<<axis;
  enter=Math.max(enter,lo);
  leave=Math.min(leave,hi);
 }
 const events=[];
 const emit=(f,axes,exiting)=>{
  const p=add(a.p,mul(delta,clamp(f,0,1)));
  const type=!exiting?'reenter':axes===3?'corner':axes===2?'touchline':
   Math.abs(p[1])+c.r<=3.66&&p[2]+c.r<=2.44&&p[2]>=c.r-1e-7?'goal geometry':'goal line';
  const firstExit=exiting&&!hasExited;
  events.push({type,p,t:a.t+(b.t-a.t)*clamp(f,0,1),firstExit,
   goalCandidate:firstExit&&type==='goal geometry',
   end:axes&1?(p[0]>0?'right':'left'):(p[1]>0?'top':'bottom')});
 };
 // A segment that only touches a corner while both endpoints are out
 // has no interval inside. Endpoint contact is a valid in-bounds state.
 if(was&&out&&Math.min(1,leave)-Math.max(0,enter)<=eps)return endState;
 if(was)emit(enter,entryAxes,false);
 if(out)emit(leave,exitAxes,true);
 return {...endState,hasExited:hasExited||out,events:b.events.concat(events)};
}
function nearFrame(a,b,c){
 const r=c.r+.061;
 return Math.max(Math.abs(a[0]),Math.abs(b[0]))>=52.44-r&&
   Math.min(a[0],b[0])<54.5+r&&Math.max(a[0],b[0])>-54.5-r&&
   Math.min(a[1],b[1])<3.72+r&&Math.max(a[1],b[1])>-3.72-r&&Math.min(a[2],b[2])<=2.5+r;
}
function resolveOverlap(a,c){
 if(!nearFrame(a.p,a.p,c))return a;
 for(const part of parts){
  const {gap,n}=contact(a.p,part,c,a.v);
  if(gap<-1e-10)a={...a,p:add(a.p,mul(n,-gap))};
 }
 return a;
}
function restingSurface(a,c){
 if(a.v[2]!==0||!nearFrame(a.p,a.p,c))return null;
 for(const p of parts){
  if(p.id==='post')continue;
  if(Math.abs(a.p[2]-p.hi[2]-p.r-c.r)>1e-8)continue;
  if(a.p[0]<p.lo[0]-1e-9||a.p[0]>p.hi[0]+1e-9||a.p[1]<p.lo[1]-1e-9||a.p[1]>p.hi[1]+1e-9)continue;
  return p;
 }
 return null;
}
function step(s,c,h=c.dt){
 if(!Number.isFinite(h)||h<=0||h>c.dt+1e-12)throw RangeError('時間刻み');
 if((s.p[2]>c.r+1e-8||s.v[2]>0)&&h>2e-9){
  const end=air(s,c,h);
  if(nearFrame(s.p,end.p,c)){
   let split=h;
   for(let axis=0;axis<3;axis++)if(s.v[axis]*end.v[axis]<0){
    let lo=0,hi=h;for(let i=0;i<32;i++){const m=(lo+hi)/2;if(air(s,c,m).v[axis]*s.v[axis]>0)lo=m;else hi=m}
    if(hi>1e-9&&hi<h-1e-9)split=Math.min(split,hi);
   }
   if(split<h)return step(step(s,c,split),c,h-split);
  }
 }
 let a=resolveOverlap(s,c),left=h;
 for(let it=0;it<16&&left>1e-13;it++){
  if(a.p[2]<c.r)a={...a,p:[a.p[0],a.p[1],c.r]};
  if(a.p[2]<=c.r+1e-10&&a.v[2]<-1e-8)a=impact(a,[0,0,1],'ground',c.eGround,c.muGround,c);
  const grounded=a.p[2]<=c.r+1e-10&&a.v[2]<=0;
  const roof=restingSurface(a,c);
  const advance=roof?((a,c,t)=>{
    const supported=dt=>{
      const local={...a,p:[a.p[0],a.p[1],c.r]},b=support(local,{...c,muGround:roof.id==='net'?c.muNet:c.muPost},dt);
      b.p[2]+=a.p[2]-c.r;return b;
    };
    const inside=b=>b.p[0]>=roof.lo[0]&&b.p[0]<=roof.hi[0]&&b.p[1]>=roof.lo[1]&&b.p[1]<=roof.hi[1];
    const end=supported(t);if(inside(end))return end;
    let lo=0,hi=t;for(let i=0;i<32;i++){const m=(lo+hi)/2;if(inside(supported(m)))lo=m;else hi=m}
    return air(supported(lo),c,t-lo);
  }):grounded?support:air;
    const b=advance(a,c,left);
  let first=null;
  if(!grounded&&b.p[2]<=c.r+1e-12&&b.v[2]<0){
   let lo=0,hi=left;
   for(let k=0;k<32;k++){const m=(lo+hi)/2;if(advance(a,c,m).p[2]<=c.r)hi=m;else lo=m}
   first={time:hi,n:[0,0,1],type:'ground'};
  }
  if(nearFrame(a.p,b.p,c))for(const part of parts){
   const hit=sweepSphere(a.p,b.p,part,c);
   if(!hit)continue;
   let time=hit.f*left,n=hit.n;
   for(let k=0;k<5;k++){
     const at=advance(a,c,time),q=contact(at.p,part,c,at.v);
     n=q.n;
     const slope=dot(at.v,n);
     if(Math.abs(q.gap)<1e-12||slope>=-1e-9)break;
     time=clamp(time-q.gap/slope,0,left);
   }
   const at=advance(a,c,time),q=contact(at.p,part,c,at.v);
   if(q.gap>1e-11||dot(q.n,at.v)>=-1e-11||first&&time>=first.time)continue;
   first={time,n:q.n,part,type:part.id};
  }
  if(!first){a=mark(a,b,c);left=0;break}
  const {time,n,type,part}=first;
  let at=time>0?advance(a,c,time):{...a,p:a.p.slice()};
  if(part)at.p=add(at.p,mul(n,-contact(at.p,part,c).gap));else at.p[2]=c.r;
  at=mark(a,at,c);
  const e=type==='ground'?c.eGround:type==='net'?c.eNet:c.ePost;
  const mu=type==='ground'?c.muGround:type==='net'?c.muNet:c.muPost;
  a=impact(at,n,type,e,mu,c);
  // 反発の予想高さが 0.01 mm 未満なら次の静止接触にまとめる。離床入力は対象外。
  if(n[2]>1-1e-9&&c.g>0&&a.v[2]**2/(2*c.g)<.00001){
    a={...a,v:[a.v[0],a.v[1],0]};
  }
  left-=time;
  if(part)a.p=add(a.p,mul(n,1e-10));
 }
 if(left>1e-13)a={...a,t:s.t+h};
 return a;
}
function run(s,c,seconds=12){
  if(!Number.isFinite(seconds)||seconds<0||seconds>600||seconds/c.dt>500000)throw RangeError('計算時間の範囲外');
  s={...s,out:outside(s.p,c),hasExited:!!s.hasExited||outside(s.p,c)};
  const a=[s],limit=s.t+seconds,count=Math.ceil(seconds/c.dt);
  for(let i=1;i<=count;i++){
    const h=Math.min(c.dt,limit-s.t);
    if(h<=0)break;
    s=step(s,c,h);
    if(![...s.p,...s.v,...s.w,...s.q].every(Number.isFinite)||Math.abs(norm(s.q)-1)>1e-8)throw Error('数値発散');
    if(i%4===0||i===count)a.push(s);
  }
  if(Klast(a)!==s)a.push(s);
  return a;
}
function Klast(a){return a[a.length-1]}
function fromU(o){
 const t=o.t??0;if(!Number.isFinite(t)||t<0)throw RangeError('時刻が不正です');
 return {...state([o.x,o.y,o.z].map(x=>x/10000),[o.vx,o.vy,o.vz].map(x=>x/10000),[o.wx,o.wy,o.wz],o.q),t};
}
function toU(a){
 const [x,y,z]=mul(a.p,10000),[vx,vy,vz]=mul(a.v,10000),[wx,wy,wz]=a.w;
 return {x,y,z,vx,vy,vz,wx,wy,wz,q:normaliseQ(a.q||[1,0,0,0]),t:a.t};
}
function turfConfig(o={}){return config({eGround:.59,muRoll:.114,...o})}
function kick(s,J,offset,c){
 if(!valid3(J)||!valid3(offset)||norm(offset)>c.r+1e-9)throw RangeError('作用点は球中心から半径以内に指定してください');
 const a=impulse(s,J,offset,c);
 return {...a,events:s.events.concat({type:'kick',t:s.t,p:add(s.p,offset),J:J.slice(),offset:offset.slice(),inV:s.v.slice(),outV:a.v.slice(),inW:s.w.slice(),outW:a.w.slice()})};
}
function strike(s,body,c){
 const {normal,velocity,mass,e=.5,mu=.4}=body;
 if(!valid3(normal)||norm(normal)<=1e-12||!valid3(velocity)||!(mass>0)||!(Number.isFinite(mass)||mass===Infinity)||!Number.isFinite(e)||e<0||e>1||!Number.isFinite(mu)||mu<0)throw RangeError('移動接触体の条件が不正です');
 const n=unit(normal),offset=mul(n,-c.r),u=sub(add(s.v,cross(s.w,offset)),velocity),vn=dot(u,n),inverse=1/c.m+1/mass;
 if(vn>=0)return {ball:s,bodyVelocity:velocity.slice(),J:V()};
 const jn=-(1+e)*vn/inverse,ut=sub(u,mul(n,vn)),jt=Math.min(mu*jn,norm(ut)/(inverse+c.r*c.r/c.I)),J=add(mul(n,jn),mul(unit(ut),-jt)),a=impulse(s,J,offset,c);
 const event={type:'body',t:s.t,p:add(s.p,offset),n,J,inV:s.v.slice(),outV:a.v.slice(),inW:s.w.slice(),outW:a.w.slice()};
 return {ball:{...a,events:s.events.concat(event)},bodyVelocity:sub(velocity,mul(J,1/mass)),J};
}
function verify(){
 const checks=[],test=(name,fn)=>{try{const detail=fn();checks.push({name,pass:true,detail})}catch(e){checks.push({name,pass:false,detail:e.message})}},equal=(a,b,t=1e-8)=>{if(!Number.isFinite(a)||Math.abs(a-b)>t)throw Error(a+' / '+b)},ok=(q,text)=>{if(!q)throw Error(text)};
 const vacuum=config({rho:0}),last=a=>a[a.length-1];
 test('真空の放物運動',()=>{const a=last(run(state([0,0,2.11],[3,-2,4]),vacuum,.2));equal(a.p[0],.6);equal(a.p[1],-.4);equal(a.p[2],2.11+.8-.1962);return '解析解との位置誤差 1e−8 m 以内'});
 test('抗力の仕事と揚力の直交',()=>{const c=config(),v=[23,-2,3],w=[2,-35,8],f=force(v,w,c);ok(dot(f.drag,v)<=0,'抗力が加速');equal(dot(f.lift,v),0);equal(dot(f.lift,w),0)});
 test('回転を反転すると揚力が反転',()=>{const c=config(),v=[20,0,0],a=force(v,[0,-30,0],c),b=force(v,[0,30,0],c);equal(a.lift[2],-b.lift[2]);ok(a.lift[2]>0,'バックスピンの向き')});
 test('回転軸と対気速度が平行なら揚力ゼロ',()=>equal(norm(force([20,0,0],[20,0,0],config()).lift),0));
 test('衝撃の反発係数',()=>{const s=collide(state([0,0,.11],[0,0,-3]),[0,0,1],.6,0,vacuum);equal(s.v[2],1.8)});
 test('滑りから純転がりへ',()=>{const c=config({rho:0,muGround:.5,muRoll:0}),a=last(run(state([0,0,.11],[10,0,0]),c,1));equal(a.v[0],6,1e-7);equal(a.v[0]-c.r*a.w[1],0,1e-7)});
 test('接触前後の運動量保存',()=>{const c=config({rho:0,g:0}),q=strike(state(),{normal:[1,0,0],velocity:[10,0,0],mass:2,e:1,mu:0},c);equal(c.m*q.ball.v[0]+2*q.bodyVelocity[0],20)});
 test('途中時刻からの再開',()=>{let s=state();s.t=.125;equal(last(run(s,vacuum,.01)).t,.135)});
 test('高速球のネット通過を防ぐ',()=>{const c=config({rho:0,g:0,eNet:1,muNet:0}),s=last(run(state([54.38,0,1],[40,0,0]),c,.01));ok(s.v[0]<0&&s.events.some(e=>e.type==='net'),'反射なし')});
 test('時間刻みを半分にした空中積分',()=>{const s=state([0,0,5],[25,3,4],[0,-38,10]),a=last(run(s,config(),.6)),b=last(run(s,config({dt:1/960}),.6)),error=norm(sub(a.p,b.p));equal(error,0,1e-6);return '位置差 '+error.toExponential(3)+' m'});
 return {total:checks.length,passed:checks.filter(q=>q.pass).length,checks};
}
function rollingSpin(v,r,twist=0){
 if(!valid3(v)||!Number.isFinite(r)||r<=0||!Number.isFinite(twist)||Math.abs(v[2])>1e-10)throw RangeError('転がりは水平速度・正の半径で指定します');
 return [-v[1]/r,v[0]/r,twist];
}
function contactReport(s,c){
 const slip=add(s.v,cross(s.w,[0,0,-c.r]));slip[2]=0;
 const translation=.5*c.m*dot(s.v,s.v),rotation=.5*c.I*dot(s.w,s.w);
 return {slip,slipSpeed:norm(slip),translation,rotation,kinetic:translation+rotation,potential:c.m*c.g*s.p[2],rollingSpin:[-s.v[1]/c.r,s.v[0]/c.r,s.w[2]]};
}
spinTools.rolling=rollingSpin;spinTools.contact=contactReport;
function solveKick(s,targetV,targetW,c){
 if(!valid3(targetV)||!valid3(targetW))throw RangeError('目標速度・回転は有限3成分です');
 const J=mul(sub(targetV,s.v),c.m),L=mul(sub(targetW,s.w),c.I),j=norm(J),ell=norm(L),tol=1e-9*Math.max(1,ell);
 if(j<=1e-12)return {feasible:ell<=tol,reason:ell<=tol?'変化なし':'偶力が必要',J,offset:V(),residualTorque:L};
 const residual=mul(unit(J),dot(L,unit(J))),minimal=mul(cross(J,L),1/(j*j)),distance=norm(minimal);
 if(norm(residual)>tol)return {feasible:false,reason:'力積に平行な回転変化には偶力が必要',J,requiredOffset:distance,residualTorque:residual};
 if(distance>c.r+1e-10)return {feasible:false,reason:'必要な作用点が球面の外',J,requiredOffset:distance,residualTorque:residual};
 const offset=sub(minimal,mul(unit(J),Math.sqrt(Math.max(0,c.r*c.r-distance*distance))));
 return {feasible:true,reason:'球面の点力積で実現可能',J,offset,requiredOffset:distance,residualTorque:residual};
}
spinTools.solveKick=solveKick;
const spinCatalog=Object.freeze([
 ['zero','無回転'],['back','バックスピン'],['top','トップスピン'],['left','横回転・左'],['right','横回転・右'],
 ['backLeft','斜め・バックスピン＋左'],['backRight','斜め・バックスピン＋右'],['topLeft','斜め・トップスピン＋左'],['topRight','斜め・トップスピン＋右'],
 ['gyro','対気ジャイロ'],['antiGyro','逆向き対気ジャイロ'],['backGyro','バックスピン＋ジャイロ'],['topGyro','トップスピン＋ジャイロ']
].map(([key,label])=>Object.freeze({key,label})));
function namedSpin(key,v,c,rpm=300){
 if(!Number.isFinite(rpm)||rpm<0||!valid3(v)||!spinCatalog.some(a=>a.key===key))throw RangeError('回転の種類・回転数が不正です');
 const f=flightFrame(v),back=mul(f.left,-1),up=[0,0,1],axes={zero:V(),back,top:mul(back,-1),left:up,right:mul(up,-1),backLeft:add(back,up),backRight:sub(back,up),topLeft:sub(up,back),topRight:mul(add(back,up),-1),gyro:f.forward,antiGyro:mul(f.forward,-1),backGyro:add(back,f.forward),topGyro:sub(f.forward,back)};
 return mul(unit(axes[key]),rpm*Math.PI/30);
}
spinTools.catalog=spinCatalog;spinTools.named=namedSpin;
function compareSpin(s,c,keys,rpm,seconds){
 if(!Array.isArray(keys)||!keys.length||keys.length>6||new Set(keys).size!==keys.length||!Number.isFinite(seconds)||seconds<=0||seconds>60||!Number.isFinite(rpm)||rpm<0||rpm>6000+1e-9)throw RangeError('比較は1〜6種類、0〜60秒、0〜6000rpmです');
 return keys.map(key=>{
  const item=spinCatalog.find(a=>a.key===key);if(!item)throw RangeError('不明な比較条件');
  const initial={...state(s.p,s.v,namedSpin(key,s.v,c,rpm),s.q),t:s.t};
  return {key,label:item.label,initial,data:run(initial,c,seconds)};
 });
}
spinTools.compare=compareSpin;
function spinSummary(data,c){
 if(!Array.isArray(data)||!data.length)throw RangeError('軌道がありません');
 const start=data[0],end=Klast(data),h=Math.hypot(start.v[0],start.v[1]),f=h>1e-12?[start.v[0]/h,start.v[1]/h,0]:[1,0,0],l=[-f[1],f[0],0],event=end.events.find(e=>e.type==='ground');
 const projection=p=>({forward:dot(sub(p,start.p),f),lateral:dot(sub(p,start.p),l)});
 let maxHeight=-Infinity;for(const s of data)maxHeight=Math.max(maxHeight,s.p[2]);
 return {maxHeight,maxHeightMethod:'sampled',landing:event?{t:event.t,p:event.p.slice(),...projection(event.p),beforeRPM:norm(event.inW)*30/Math.PI,afterRPM:norm(event.outW)*30/Math.PI}:null,end:{t:end.t,p:end.p.slice(),...projection(end.p),rpm:norm(end.w)*30/Math.PI},initialRPM:norm(start.w)*30/Math.PI,contactCount:end.events.filter(e=>e.inW).length};
}
spinTools.summary=spinSummary;
function launchVelocity(speed,heading,elevation){
 if(!Number.isFinite(speed)||speed<0)throw RangeError('速さは0以上です');
 return axisSpin(heading,elevation,speed*30/Math.PI);
}
function launchAngles(v){const p=polarSpin(v);return {speed:norm(v),heading:p.azimuth,elevation:p.elevation,defined:p.defined};}
spinTools.velocity=launchVelocity;spinTools.launch=launchAngles;
function rescaleSpin(w,rpm,fallback=[0,0,1]){
 if(!valid3(w)||!valid3(fallback)||norm(fallback)<=1e-12||!Number.isFinite(rpm)||rpm<0)throw RangeError('軸・回転数が不正です');
 return mul(unit(norm(w)>1e-12?w:fallback),rpm*Math.PI/30);
}
function tiltSpin(w,axis,degrees){
 if(!valid3(w)||!valid3(axis)||norm(axis)<=1e-12||!Number.isFinite(degrees))throw RangeError('傾ける軸・角度が不正です');
 return rotateQ(turnQ([1,0,0,0],mul(unit(axis),degrees*Math.PI/180)),w);
}
spinTools.rescale=rescaleSpin;spinTools.tilt=tiltSpin;
function randomSpin(seed,rpm){
 if(!Number.isInteger(seed)||seed<0||seed>4294967295||!Number.isFinite(rpm)||rpm<0)throw RangeError('seedは32bit非負整数、rpmは0以上です');
 let n=seed>>>0;const next=()=>{n=(Math.imul(1664525,n)+1013904223)>>>0;return n/4294967296};
 const z=2*next()-1,a=2*Math.PI*next(),r=Math.sqrt(Math.max(0,1-z*z));
 return {w:mul([r*Math.cos(a),r*Math.sin(a),z],rpm*Math.PI/30),seed,nextSeed:n};
}
spinTools.random=randomSpin;
function validateSettings(o){
 const normKeys=keys=>Math.hypot(...keys.map(k=>o[k]));
 if(!Object.values(o).every(Number.isFinite))throw RangeError('初期条件は有限の数値です');
 if(normKeys(['wx','wy','wz'])>6000+1e-9)throw RangeError('画面の計算上限は合計6000 rpmです');
 if(normKeys(['vx','vy','vz'])>200+1e-10)throw RangeError('画面の速度の計算上限は200 m/sです');
 if(['x','y','z'].some(k=>Math.abs(o[k])>1e6))throw RangeError('画面の座標範囲は±1000000 mです');
 return o;
}
function changeSpinSettings(input,mode,args={}){
 const o={...input,windX:0,windY:0,windZ:0},v=[o.vx,o.vy,o.vz],w=[o.wx,o.wy,o.wz].map(x=>x*Math.PI/30),c=config({...o,wind:[o.windX,o.windY,o.windZ]});
 if(!Object.values(o).every(Number.isFinite)||!valid3(v)||!valid3(w))throw RangeError('初期条件は有限値です');
 let out;
 if(mode==='named')out=namedSpin(args.key,v,c,args.rpm);
 else if(mode==='axis')out=axisSpin(args.azimuth,args.elevation,args.rpm);
 else if(mode==='components')out=composeSpin(v,args);
 else if(mode==='reverse')out=mul(w,-1);
 else if(mode==='strength')out=rescaleSpin(w,args.rpm,args.axis);
 else if(mode==='tilt')out=tiltSpin(w,args.axis,args.degrees);
 else if(mode==='random')out=randomSpin(args.seed,args.rpm).w;
 else if(['roll','overRoll','reverseRoll'].includes(mode)){
  o.z=c.r;o.vz=0;const ratio=mode==='overRoll'?2:mode==='reverseRoll'?-1:1;out=rollingSpin([o.vx*ratio,o.vy*ratio,0],c.r,args.twist??0);
 }else if(mode==='launch'){
  [o.vx,o.vy,o.vz]=launchVelocity(args.speed,args.heading,args.elevation);return validateSettings(o);
 }else throw RangeError('不明な回転操作');
 [o.wx,o.wy,o.wz]=out.map(x=>x*30/Math.PI);return validateSettings(o);
}
const defaultComparison=['zero','back','top','left','backLeft','gyro'];
function readSession(value,defaults){
 const o=typeof value==='string'?JSON.parse(value):value;
 if(!o||o.schema!=='pitchlab-ball-session/v1'||!['0.8','0.9'].includes(o.version)||!o.settings||o.units?.position!=='m'||o.units?.velocity!=='m/s'||o.units?.spin!=='rpm')throw Error('設定ファイルの形式または単位が異なります');
 const keys=Object.keys(defaults),required=keys.filter(k=>o.version==='0.9'||k!=='liftProjection');
 if(Object.keys(o.settings).some(k=>!keys.includes(k))||required.some(k=>!Number.isFinite(o.settings[k])))throw Error('設定の項目が不正です');
 const settings={...defaults,...o.settings,windX:0,windY:0,windZ:0};if(o.version==='0.8'&&'liftProjection'in defaults)settings.liftProjection=0;
 if(!Number.isFinite(o.time)||o.time<0||o.time>settings.duration||settings.duration<=0||settings.duration>60||settings.z<.11)throw Error('保存時刻・初期条件が不正です');
 validateSettings(settings);config({...settings,wind:[settings.windX,settings.windY,settings.windZ]});
 const ui={choice:'custom',rpm:Math.hypot(settings.wx,settings.wy,settings.wz)||300,seed:42,compareKeys:defaultComparison.slice(),comparison:null,rate:1,unit:'m',...(o.ui||{})};
 const validKeys=a=>Array.isArray(a)&&a.length<=6&&new Set(a).size===a.length&&a.every(k=>spinCatalog.some(x=>x.key===k));
 if(!['custom',...spinCatalog.map(x=>x.key)].includes(ui.choice)||!Number.isFinite(ui.rpm)||ui.rpm<0||ui.rpm>6000+1e-9||!Number.isInteger(ui.seed)||ui.seed<0||ui.seed>4294967295||!validKeys(ui.compareKeys)||![.1,.25,.5,1,2,4].includes(ui.rate)||!['m','u'].includes(ui.unit))throw Error('回転操作の保存内容が不正です');
 if(ui.comparison&&(!validKeys(ui.comparison.keys)||!ui.comparison.keys.length||!Number.isFinite(ui.comparison.rpm)||ui.comparison.rpm<0||ui.comparison.rpm>6000+1e-9))throw Error('比較条件の保存内容が不正です');
 return {settings,time:o.time,ui,version:o.version};
}
function writeSession(settings,time,ui){
 return JSON.stringify({schema:'pitchlab-ball-session/v1',version:'0.9',units:{position:'m',velocity:'m/s',spin:'rpm'},settings:{...settings},time,ui},null,2);
}
function trajectoryCSV(records,c){
 const header=['t_s','x_m','y_m','z_m','vx_ms','vy_ms','vz_ms','wx_rads','wy_rads','wz_rads','qw','qx','qy','qz','total_rpm','transverse_rpm','gyro_rpm','axis_angle_deg','drag_N','lift_N','Re','Cd','Cl_effective','Cl_reference','spin_ratio','perp_ratio','axis_factor','kinetic_J','rotation_J','ground_slip_ms','events'];
 let previous=0;const rows=[header.join(',')];
 for(const s of records){
  const f=force(s.v,s.w,c),d=describeSpin(s.v,s.w,c),e=contactReport(s,c),events=s.events.slice(previous).map(a=>a.type+'@'+a.t.toPrecision(10)).join('|');previous=s.events.length;
  const values=[s.t,...s.p,...s.v,...s.w,...s.q,d.rpm,d.effectiveRPM,d.gyroRPM,d.angle??'',norm(f.drag),norm(f.lift),f.Re,f.cd,f.cl,f.clReference,f.spinRatio,f.perpRatio,f.axisFactor,e.kinetic,e.rotation,s.p[2]<=c.r+1e-6&&Math.abs(s.v[2])<1e-8?e.slipSpeed:''];
  rows.push(values.map(x=>typeof x==='number'?x.toPrecision(12):x).join(',')+',"'+events.replaceAll('"','""')+'"');
 }
 return rows.join('\n');
}
function compareCSV(tracks,c){
 if(!Array.isArray(tracks)||!tracks.length)throw RangeError('先に比較を計算してください');
 const rows=[];
 for(const track of tracks){
  const csv=trajectoryCSV(track.data,c).split('\n');if(!rows.length)rows.push('rotation,'+csv[0]);
  for(const line of csv.slice(1))rows.push('"'+track.key.replaceAll('"','""')+'",'+line);
 }
 return rows.join('\n');
}
spinTools.csv=trajectoryCSV;spinTools.compareCSV=compareCSV;
function spinDomain(v,w,c){
 const f=force(v,w,c),speed=f.airspeed,omega=norm(w),equivalentSpeed=f.Re*1.81e-5/(2*.11*1.225);
 const highSpin=speed>1e-10&&f.spinRatio>.31,highSpeed=equivalentSpeed>35,oblique=omega>1e-10&&speed>1e-10&&f.axisFactor>1e-6&&f.axisFactor<1-1e-6;
 const messages=[c.liftProjection===1?'Bray型の外積＋2018年係数の混合近似。':'従来のS⊥投影で比較中。'];
 if(speed<=1e-10)messages.push('対気速度が0のため、回転比Sと軸角は未定義。空力は0です。');
 if(highSpin)messages.push('S > 0.31：空力係数の回転依存を上限固定しています。高回転域の実球精度は未検証です。');
 if(highSpeed)messages.push('等価速度 > 35 m/s：係数を上限固定しています。');
 if(oblique)messages.push('斜め軸の角度依存は混合モデルで、球種別の実測校正前です。');
 if(omega<1e-10)messages.push('無回転の不規則な揺れ（knuckle）は未実装です。');
 return {highSpin,highSpeed,oblique,spinRatioDefined:speed>1e-10,equivalentSpeed,messages};
}
spinTools.domain=spinDomain;
function verifySpin(){
 const checks=[],equal=(a,b,t=1e-8)=>{if(!Number.isFinite(a)||Math.abs(a-b)>t)throw Error(a+' ≠ '+b)},same=(a,b,t=1e-8)=>a.forEach((x,i)=>equal(x,b[i],t)),assert=(v,m)=>{if(!v)throw Error(m||'条件不一致')},test=(name,fn)=>{try{fn();checks.push({name,pass:true})}catch(e){checks.push({name,pass:false,detail:e.message})}},c=config(),vac=config({rho:0,g:0});
 test('13種類の合計rpm',()=>{for(const p of spinCatalog)equal(norm(namedSpin(p.key,[25,2,6],c,300))*30/Math.PI,p.key==='zero'?0:300)});
 test('斜め45度の合計rpm',()=>equal(norm(composeSpin([25,0,0],{back:300/Math.sqrt(2),side:300/Math.sqrt(2)}))*30/Math.PI,300));
 test('任意回転軸の往復',()=>{const w=axisSpin(126,-28,455),p=polarSpin(w);same(axisSpin(p.azimuth,p.elevation,p.rpm),w)});
 test('無風固定のジャイロ',()=>{const c=config({wind:[0,5,1]}),v=[24,0,3],w=namedSpin('gyro',v,c,300);equal(norm(force(v,w,c).lift),0)});
 test('Bray型のsinθ投影',()=>{const a=force([25,0,0],[0,30,0],c),b=force([25,0,0],[15*Math.sqrt(3),15,0],c);equal(norm(b.lift)/norm(a.lift),.5)});
 test('回転反転の力対称性',()=>{const v=[24,-2,6],w=[8,-26,13];same(force(v,w,c).lift,mul(force(v,mul(w,-1),c).lift,-1))});
 test('無風でMagnus力の仕事は0',()=>{const c=config({wind:[4,2,1]}),v=[20,1,4],w=[3,-20,10];equal(dot(force(v,w,c).lift,sub(v,c.wind)),0)});
 test('世界角速度の姿勢更新',()=>{const q=turnQ([1,0,0,0],[0,0,Math.PI/2]),a=air(state([0,0,1],V(),[Math.PI/2,0,0],q),vac,1);same(rotateQ(a.q,[1,0,0]),[0,0,1])});
 test('巨大な有限姿勢を正規化',()=>same(normaliseQ([1e308,1e308,1e308,1e308]),[.5,.5,.5,.5]));
 test('瞬間衝撃では姿勢が連続',()=>{const s=state([0,0,c.r],[3,2,-4],[10,-30,5],turnQ([1,0,0,0],[.5,.2,.7]));same(collide(s,[0,0,1],.6,.5,c).q,s.q)});
 test('転がり停止までの回転量',()=>{const c=config({rho:0,muRoll:.1}),v=.003,s=state([0,0,c.r],[v,0,0],[0,v/c.r,0]),a=support(s,c,.02);same(a.q,turnQ(s.q,[0,a.p[0]/c.r,0]),1e-9)});
 test('接触の総運動エネルギー',()=>{const s=state([0,0,c.r],[7,2,-4],[10,-35,14]),a=collide(s,[0,0,1],.6,.5,c);assert(contactReport(a,c).kinetic<=contactReport(s,c).kinetic+1e-8)});
 test('1点キックの軸制約',()=>assert(!solveKick(state(),[20,0,0],[30,0,0],c).feasible));
 test('回転比較の初速保持',()=>{const s=state([0,0,3],[20,1,4]),a=compareSpin(s,c,['back','top'],300,.05);for(const x of a){same(x.initial.p,s.p);same(x.initial.v,s.v)}assert(Klast(a[0].data).p[2]>Klast(a[1].data).p[2])});
 test('u座標の姿勢保持',()=>{const s=state([1e-6,0,1],V(),V(),turnQ([1,0,0,0],[.4,-.3,.2])),a=fromU(toU(s));same(a.p,s.p);same(a.q,s.q)});
 test('回転軸の乱数再現',()=>same(randomSpin(42,300).w,randomSpin(42,300).w));
 return {passed:checks.filter(x=>x.pass).length,total:checks.length,checks};
}
spinTools.verify=verifySpin;
root.SpinController=Object.freeze({validate:validateSettings,change:changeSpinSettings,encode:writeSession,decode:readSession});
function spinEvent(e,c){
 if(!e||![e.inV,e.outV,e.inW,e.outW].every(valid3))throw RangeError('速度・回転を持つ接触事象を選んでください');
 const energy=(v,w)=>.5*c.m*dot(v,v)+.5*c.I*dot(w,w),before=energy(e.inV,e.inW),after=energy(e.outV,e.outW);
 return {type:e.type,t:e.t,beforeRPM:norm(e.inW)*30/Math.PI,afterRPM:norm(e.outW)*30/Math.PI,beforeComponents:e.inW.map(x=>x*30/Math.PI),afterComponents:e.outW.map(x=>x*30/Math.PI),axisChange:norm(e.inW)>1e-9&&norm(e.outW)>1e-9?Math.acos(clamp(dot(unit(e.inW),unit(e.outW)),-1,1))*180/Math.PI:null,energyBefore:before,energyAfter:after,energyChange:after-before,angularImpulse:mul(sub(e.outW,e.inW),c.I)};
}
spinTools.event=spinEvent;
root.BallPhysics=Object.freeze({windMode:'still-air',spin:Object.freeze(spinTools),mode:'continuous-motion',units:'SI',unitsPerMetre:10000,verify,strike,kick,turfConfig,sweepSphere,fromU,toU,config,state,force,air,impulse,collide,support,step,run,contact,mark,parts,defaults});
})(typeof window==='undefined'?globalThis:window);


module.exports=window.BallPhysics;
