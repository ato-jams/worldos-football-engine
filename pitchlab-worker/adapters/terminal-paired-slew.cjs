'use strict';

// Independent synthetic horizontal tracker, not the Sites implementation.
// Ground force is bounded by friction. The yaw proxy uses a prescribed
// support moment arm, not measured joint torque or center of pressure.
const clamp=(v,lo,hi)=>Math.max(lo,Math.min(hi,v));
const smooth=u=>{const q=clamp(u,0,1);return q*q*(3-2*q);};
const reference=Object.freeze({rise:10000,release:10000,earlyGain:18,lateGain:18,transition:0.45});
function simulate(p,f){
 const {rise,release,earlyGain,lateGain,transition}=p;
 if(![rise,release,earlyGain,lateGain,transition].every(Number.isFinite)||rise<=0||release<=0||earlyGain<0||lateGain<0||transition<0||transition>0.8) throw new RangeError('invalid controller');
 const {samples,duration,distance,entrySpeed,overshoot,lateralArm,transferStart,transferEnd,mu,mass}=f;
 if(!Number.isInteger(samples)||samples<3||![duration,distance,entrySpeed,overshoot,lateralArm,transferStart,transferEnd,mu,mass].every(Number.isFinite)||duration<=0||mass<=0||mu<=0||transferEnd<=transferStart) throw new RangeError('invalid synthetic fixture');
 const dt=duration/(samples-1), cap=3.2;
 const path=Array.from({length:samples},(_,k)=>{
  const u=k/(samples-1),q=clamp(u/.42,0,1);
  return distance*u**3*(10-15*u+6*u*u)+duration*entrySpeed*(u-6*u**3+8*u**4-3*u**5)+overshoot*64*q**3*(1-q)**3;
 });
 let x=0,v=entrySpeed,oldForce=0,drive=0,brake=0,yawPeak=0,yawEnergy=0,positiveRise=0,signedSlew=0,ok=true,friction=0;
 for(let k=1;k<samples;k++){
  const next=Math.min(k+1,samples-1),u=k/(samples-1);
  const feed=(path[next]-path[k-1])/((next-k+1)*dt);
  const gain=earlyGain+(lateGain-earlyGain)*smooth((u-transition)/.22);
  const target=(feed+gain*(path[k]-x-v*dt))*smooth((1-u)/.22);
  const requested=(target-v)/dt,prev=Math.max(oldForce/mass,0);
  const high=Math.min(cap,prev+rise*dt);
  const low=prev>0?prev-release*dt:-Infinity;
  // Friction projection is last, so the rate limit cannot manufacture
  // available ground load; never interpret its tolerance as a human bound.
  const a=clamp(clamp(requested,low,high),-mu*9.81,mu*9.81);
  const nextV=v+a*dt;
  x+=(v+nextV)*dt/2;v=nextV;
  const force=mass*a,arm=lateralArm*(1-smooth((u-transferStart)/(transferEnd-transferStart)));
  const yaw=-arm*force;
  drive=Math.max(drive,force);brake=Math.max(brake,-force);
  yawPeak=Math.max(yawPeak,Math.abs(yaw));yawEnergy+=yaw*yaw;
  signedSlew=Math.max(signedSlew,Math.abs(force-oldForce)/dt);
  positiveRise=Math.max(positiveRise,(Math.max(0,force)-Math.max(0,oldForce))/dt);
  friction=Math.max(friction,Math.abs(a)/9.81);
  ok&&=Number.isFinite(x)&&Number.isFinite(v)&&v>=-1e-9&&friction<=mu+1e-9;
  oldForce=force;
 }
 return {ok,drive,brake,yawPeak,yawRms:Math.sqrt(yawEnergy/(samples-1)),positiveRise,signedSlew,friction,endError:Math.abs(x-distance),endSpeed:Math.abs(v)};
}
function evaluate(profile,fixture){
 const b=simulate(reference,fixture),r=simulate(profile,fixture),eps=1e-7;
 const ok=r.ok&&b.ok&&['drive','brake','yawPeak','yawRms','signedSlew','friction'].every(k=>r[k]<=b[k]+eps)&&r.endError<=b.endError+.001&&r.endSpeed<=b.endSpeed+.001;
 return {...r,ok,loss:r.positiveRise};
}
module.exports={evaluate,simulate,reference};
