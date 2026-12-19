'use strict';
// Synthetic constant-height, zero-angular-momentum 2-D LIPM. No anatomical model.
const g=9.81, eps=1e-9;
const finite=Number.isFinite, clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
const vec=x=>Array.isArray(x)&&x.length===2&&x.every(y=>finite(y)&&Math.abs(y)<=20);
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]),mul=(a,k)=>a.map(x=>x*k);
const norm=a=>Math.hypot(...a),dot=(a,b)=>a[0]*b[0]+a[1]*b[1];
function valid(f){
 return f&&['com','velocity','oldFoot','newFoot','halfPatch'].every(k=>vec(f[k]))
 &&f.halfPatch.every(x=>x>=.01&&x<=.15)&&finite(f.heading)&&Math.abs(f.heading)<=2*Math.PI
 &&finite(f.h)&&f.h>=.45&&f.h<=1.4&&finite(f.mu)&&f.mu>=.1&&f.mu<=1.2
 &&finite(f.tLand)&&f.tLand>=0&&f.tLand<=.7&&finite(f.transfer)&&f.transfer>=.08&&f.transfer<=1
 &&finite(f.dwell)&&f.dwell>=.05&&f.dwell<=.45&&finite(f.slew)&&f.slew>=.2&&f.slew<=30
 &&finite(f.jerk)&&f.jerk>=10&&f.jerk<=2000&&finite(f.nextSpeed)&&f.nextSpeed>=.05&&f.nextSpeed<=2
 &&finite(f.nextRadius)&&f.nextRadius>=.02&&f.nextRadius<=.4&&finite(f.captureTol)&&f.captureTol>=.0001&&f.captureTol<=.03;
}
const capture=(x,v,w)=>add(x,mul(v,1/w));
// Exact analytic step of the continuous model for affine pressure point u(t).
// y=x-u solves y''=w*w*y; z=y'=v-u' solves z''=w*w*z.
// ||y||^2 and ||z||^2 are convex in time, so their maxima are at endpoints.
function step(x,v,u0,u1,T,w,h){
 if(T===0)return {x:x.slice(),v:v.slice(),friction:norm(sub(x,u0))/h,jerk:w*w*norm(v)};
 const k=mul(sub(u1,u0),1/T),y=sub(x,u0),z=sub(v,k),c=Math.cosh(w*T),s=Math.sinh(w*T);
 const y1=add(mul(y,c),mul(z,s/w)), z1=add(mul(y,w*s),mul(z,c));
 return {x:add(u1,y1),v:add(k,z1),friction:Math.max(norm(y),norm(y1))/h,jerk:w*w*Math.max(norm(z),norm(z1))};
}
function fromFixture(f){
 // Old foot centre is the origin: supports translation without large global cancellation.
 const x=sub(f.com,f.oldFoot),v=f.velocity.slice(),newFoot=sub(f.newFoot,f.oldFoot);
 const ex=[Math.cos(f.heading),Math.sin(f.heading)],ey=[-ex[1],ex[0]],w=Math.sqrt(g/f.h);
 return {x,v,newFoot,ex,ey,w};
}
function patchOffset(end,c,f){
 const d=sub(end,c.newFoot);return [dot(d,c.ex),dot(d,c.ey)];
}
function inPatch(end,c,f){
 return patchOffset(end,c,f).every((x,i)=>Math.abs(x)<=f.halfPatch[i]+eps);
}
function project(goal,c,f,fraction){
 const d=patchOffset(goal,c,f).map((x,i)=>clamp(x,-fraction*f.halfPatch[i],fraction*f.halfPatch[i]));
 return add(c.newFoot,add(mul(c.ex,d[0]),mul(c.ey,d[1])));
}
function simulate(f,c,mid,end){
 const half=f.transfer/2,d0=[0,0],dm=mul(end,mid);
 const loadSlew=Math.max(mid,1-mid)/half;
 const inSupport=mid>=0&&mid<=1&&inPatch(end,c,f);
 let x=c.x,v=c.v,friction=0,jerk=0;
 const advance=(u0,u1,T)=>{
  const r=step(x,v,u0,u1,T,c.w,f.h);x=r.x;v=r.v;
  friction=Math.max(friction,r.friction);jerk=Math.max(jerk,r.jerk);
 };
 advance(d0,d0,f.tLand);advance(d0,dm,half);advance(dm,end,half);
 const cp=capture(x,v,c.w),error=norm(sub(cp,end)),terminalX=x,terminalV=v;
 advance(end,end,f.dwell);
 const nextX=x,nextV=v,nextError=norm(sub(capture(nextX,nextV,c.w),end));
 const nextDistance=norm(sub(nextX,end)),nextSpeed=norm(nextV);
 const finiteState=[...terminalX,...terminalV,...nextX,...nextV,error,nextError,friction,jerk].every(finite);
 let reason=null;
 if(!inSupport)reason='pressure-outside-patch';
 else if(loadSlew>f.slew+eps)reason='load-slew';
 else if(!finiteState)reason='nonfinite';
 else if(friction>f.mu-eps)reason='friction';
 else if(jerk>f.jerk-eps)reason='jerk';
 const viable=reason===null;
 const ready=viable&&error<=f.captureTol&&nextError<=f.captureTol&&nextDistance<=f.nextRadius&&nextSpeed<=f.nextSpeed;
 if(viable&&!ready){
  if(error>f.captureTol||nextError>f.captureTol)reason='uncaptured';
  else if(nextDistance>f.nextRadius)reason='next-position';
  else reason='next-velocity';
 }
 const rawLoss=viable?(ready?Math.min(.999,nextError/f.captureTol):2+Math.min(5,nextError/Math.max(.1,f.captureTol))):10;
 // Ranking only: sub-nanounit differences do not select expensive duplicate quality.
 const loss=Math.round(rawLoss*1e9)/1e9;
 return {viable,ready,reason,loss,mid,end,offset:patchOffset(end,c,f),loadSlew,friction,jerk,
  error,nextError,nextDistance,nextSpeed,terminalX,terminalV,nextX,nextV};
}
function terminalErrorVector(f,c,mid,end){
 const half=f.transfer/2,dm=mul(end,mid),origin=[0,0];
 let r=step(c.x,c.v,origin,origin,f.tLand,c.w,f.h);
 r=step(r.x,r.v,origin,dm,half,c.w,f.h);
 r=step(r.x,r.v,dm,end,half,c.w,f.h);
 return sub(capture(r.x,r.v,c.w),end);
}
function desiredPressure(f,c,mid){
 // Error at transfer completion is affine in final pressure point.
 // Its response along both axes is the same scalar since this isotropic model
 // uses a common scalar load share on each foot and constant height.
 const e0=terminalErrorVector(f,c,mid,[0,0]),e1=terminalErrorVector(f,c,mid,[1,0]);
 const response=e1[0]-e0[0];
 if(!finite(response)||Math.abs(response)<eps)return c.newFoot.slice();
 return mul(e0,-1/response);
}
function evaluate(p,f){
 if(!valid(f)||!p||!Number.isInteger(p.midSamples)||p.midSamples<0||p.midSamples>11||
 !finite(p.patchFraction)||p.patchFraction<0||p.patchFraction>1)return {ok:false,loss:10,reason:'invalid-input'};
 const c=fromFixture(f);
 let attempts=1,best=simulate(f,c,.5,c.newFoot),chosen=best;
 if(p.midSamples>0&&f.transfer*f.slew>=1-eps){
  const lo=Math.max(0,1-f.transfer*f.slew/2),hi=Math.min(1,f.transfer*f.slew/2);
  let mids=[.5];
  if(p.midSamples>1)for(let i=0;i<p.midSamples;i++)mids.push(lo+(hi-lo)*i/(p.midSamples-1));
  mids=[...new Set(mids)];
  for(const mid of mids){
   const target=project(desiredPressure(f,c,mid),c,f,p.patchFraction);
   // Follow the projected endpoint correction partway if friction or finite
   // dwell makes the full correction unexecutable. No state is forced.
   for(const fraction of [0,.25,.5,.75,1]){
    const end=add(c.newFoot,mul(sub(target,c.newFoot),fraction));
    const q=simulate(f,c,mid,end);++attempts;
    if(q.viable&&q.loss<chosen.loss-1e-12)chosen=q;
   }
  }
 }
 const ok=chosen.loss<=best.loss+eps&&(!chosen.viable||
  (chosen.friction<=f.mu&&chosen.jerk<=f.jerk&&chosen.loadSlew<=f.slew+eps&&inPatch(chosen.end,c,f)));
 // An infeasible proposal is not an accepted motion. Return explicit refusal
 // and diagnostics; no transfer or stable capture is claimed.
 if(!chosen.viable)return {ok,loss:10,status:'refused',ready:false,viable:false,reason:chosen.reason,attempts,
   rejected:{friction:chosen.friction,jerk:chosen.jerk,loadSlew:chosen.loadSlew},plan:null};
 return {...chosen,ok,attempts,status:chosen.ready?'ready':'uncaptured',
  plan:chosen.ready?{mid:chosen.mid,end:chosen.end}:null};
}
module.exports={evaluate,step,fromFixture,simulate,desiredPressure};
