'use strict';
// Artificial 2.5D two-link leg/foot search. This is an engineering screen,
// not a human limit or a copy of the private PitchLab runtime.
const EPS=1e-9;
const add=(a,b)=>a.map((x,i)=>x+b[i]),sub=(a,b)=>a.map((x,i)=>x-b[i]);
const mul=(a,k)=>a.map(x=>x*k),norm=a=>Math.hypot(...a),mix=(a,b,u)=>add(mul(a,1-u),mul(b,u));
const grid=(a,b,n)=>n===1?[(a+b)/2]:Array.from({length:n},(_,i)=>a+(b-a)*i/(n-1));
const choices={times:[3,5,7,9],knees:[1,3,5,7],clearances:[1,3,5,7]};
const validProfile=p=>p&&Object.keys(choices).every(k=>choices[k].includes(p[k]));
function controls(p0,v0,a0,p1,v1,a1,T){
 return [p0,add(p0,mul(v0,T/5)),add(add(p0,mul(v0,2*T/5)),mul(a0,T*T/20)),
  add(sub(p1,mul(v1,2*T/5)),mul(a1,T*T/20)),sub(p1,mul(v1,T/5)),p1];
}
function bezier(b,u){let q=b.map(x=>x.slice());while(q.length>1){const next=q.slice(1);q=next.map((x,i)=>mix(q[i],x,u));}return q[0]}
function deriv(b,T){return b.slice(1).map((x,i)=>mul(sub(x,b[i]),(b.length-1)/T))}
function finite3(x){return Array.isArray(x)&&x.length===3&&x.every(Number.isFinite)}
function normalize(f){
 const vectors=['hip','hipV','swing','swingV','stance','ball','ballV','targetV'];
 const scalars=['upper','lower','tMin','tMax','mu','mass','maxLoad','supportHalfX','supportHalfY','footRadius','ballRadius'];
 if(!f||!vectors.every(k=>finite3(f[k]))||!scalars.every(k=>Number.isFinite(f[k])))return null;
 if(f.upper<=.1||f.lower<=.1||f.tMin<.08||f.tMax<=f.tMin||f.mu<0||f.mass<=0||f.maxLoad<=0||f.footRadius<=0||f.ballRadius<=0)return null;
 return structuredClone(f);
}
function option(f,T,knee,clearance){
 const ballAt=add(f.ball,mul(f.ballV,T));
 const dv=sub(f.targetV,f.ballV),n=norm(dv)>EPS?mul(dv,1/norm(dv)):[1,0,0];
 const endpoint=sub(ballAt,mul(n,f.ballRadius+f.footRadius));
 const desiredFootV=add(f.ballV,mul(dv,.55));
 const b=controls(f.swing,f.swingV,[0,0,0],endpoint,desiredFootV,[0,0,0],T);
 // Knee sample changes the physically checked hip-height envelope instead of
 // naming a technique. It is a bounded search variable only.
 const samples=32,vel=deriv(b,T),acc=deriv(vel,T),reasons=[];
 let peakSpeed=0,peakAccel=0,peakReach=0,minKnee=Infinity,maxKnee=-Infinity,minFloor=Infinity,minStance=Infinity,minBall=Infinity,minMargin=Infinity,maxLoad=0,maxFriction=0;
 for(let i=0;i<=samples;i++){
  const u=i/samples;
  // Degree-six zero-P/V/A endpoint bubble. Knee is a signed lateral
  // articulation variable and clearance is vertical; neither is a label.
  const s=64*(u**3-3*u**4+3*u**5-u**6),ds=(192*u*u-768*u**3+960*u**4-384*u**5)/T,dds=(384*u-2304*u*u+3840*u**3-1920*u**4)/(T*T),bubble=[0,.08*knee,clearance];
  const p=add(bezier(b,u),mul(bubble,s)),v=add(bezier(vel,u),mul(bubble,ds)),a=add(bezier(acc,u),mul(bubble,dds)),hip=add(f.hip,mul(f.hipV,u*T));
  const r=norm(sub(p,hip)),reach=r/(f.upper+f.lower);peakReach=Math.max(peakReach,reach);
  const cosK=(f.upper*f.upper+f.lower*f.lower-r*r)/(2*f.upper*f.lower);
  const kneeAngle=Math.acos(Math.max(-1,Math.min(1,cosK)));minKnee=Math.min(minKnee,kneeAngle);maxKnee=Math.max(maxKnee,kneeAngle);
  peakSpeed=Math.max(peakSpeed,norm(v));peakAccel=Math.max(peakAccel,norm(a));minFloor=Math.min(minFloor,p[2]);
  minStance=Math.min(minStance,norm(sub(p,f.stance))-2*f.footRadius);
  const currentBall=add(f.ball,mul(f.ballV,u*T));if(i<samples)minBall=Math.min(minBall,norm(sub(p,currentBall))-f.footRadius-f.ballRadius);
  const com=add(hip,[.02*a[0],.02*a[1],0]),margin=Math.min(f.supportHalfX-Math.abs(com[0]-f.stance[0]),f.supportHalfY-Math.abs(com[1]-f.stance[1]));
  minMargin=Math.min(minMargin,margin);const load=1+norm(a)/(9.81*5);maxLoad=Math.max(maxLoad,load);maxFriction=Math.max(maxFriction,norm(a.slice(0,2))/9.81-f.mu*load);
  if(!Number.isFinite(kneeAngle))reasons.push('joint');
 }
 const p0=bezier(b,0),p1=bezier(b,1),v0=bezier(vel,0),v1=bezier(vel,1),a0=bezier(acc,0),a1=bezier(acc,1);
 const continuity=Math.max(norm(sub(p0,f.swing)),norm(sub(p1,endpoint)),norm(sub(v0,f.swingV)),norm(sub(v1,desiredFootV)),norm(a0),norm(a1));
 const guards={peakSpeed,peakAccel,peakReach,minKnee,maxKnee,minFloor,minStance,minBall,minMargin,maxLoad,maxFriction,continuity};
 const witnessed=peakSpeed>7.4+EPS||peakAccel>350+EPS||peakReach>.9975+EPS||minKnee<.12-EPS||maxKnee>3.02+EPS||minFloor<-.00002-EPS||minStance<-.00002-EPS||minBall<-.00002-EPS||minMargin<-.00002-EPS||maxLoad>f.maxLoad+EPS||maxFriction>1e-6||continuity>1e-7||reasons.length;
 const near=!witnessed&&[.9975-peakReach,minFloor+.00002,minStance+.00002,minBall+.00002,minMargin+.00002].some(x=>x<2e-5);
 const classification=witnessed?'rejected':near?'unknown':'supported';
 const loss=(classification==='supported'?0:.8)+(peakAccel/350)**2*.35+(peakSpeed/7.4)**2*.2+(peakReach/.9975)**2*.15+T*.05;
 return {classification,loss,T,knee,clearance,endpoint,desiredFootV,guards};
}
function evaluate(profile,raw){
 const f=normalize(raw);if(!f||!validProfile(profile))return {ok:false,loss:2,classification:'invalid-input'};
 let best=null,tried=0;
 for(const T of grid(f.tMin,f.tMax,profile.times))for(const knee of grid(-.22,.22,profile.knees))for(const clearance of grid(.025,.14,profile.clearances)){
  tried++;const q=option(f,T,knee,clearance);
  if(!best||q.loss<best.loss-1e-12||Math.abs(q.loss-best.loss)<=1e-12&&[q.T,q.knee,q.clearance].some((x,i)=>x<[best.T,best.knee,best.clearance][i]-1e-12)){best=q}
 }
 return {ok:true,loss:best.loss,classification:best.classification,tried,solution:best};
}
module.exports={evaluate,option,normalize,controls,deriv,bezier,choices};
