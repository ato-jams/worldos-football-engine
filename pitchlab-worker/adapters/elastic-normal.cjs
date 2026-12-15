'use strict';
// Independent analytic 1-D five-sample collision approximation.
// All inputs are artificial. No human motion or shoe geometry data.
const DT=1/480, LIMIT=.00225;
function evaluate(profile,f){
 const {leading,trailing}=profile;
 const weights=[.09,leading,1-.18-leading-trailing,trailing,.09];
 const {impulse,mass,effectiveFootMass,incoming}=f;
 if(![impulse,mass,effectiveFootMass,incoming].every(Number.isFinite)||
 impulse<=0||mass<=0||effectiveFootMass<=0)throw Error('invalid fixture');
 if(weights.some(x=>!Number.isFinite(x)||x<=0||x>.32+1e-12))
  return {ok:false,loss:1e12};
 const forces=weights.map(w=>w*impulse/DT),peakForce=Math.max(...forces);
 const reducedMass=1/(1/mass+1/effectiveFootMass);
 const stiffness=Math.max(Math.PI**2*reducedMass/(5*DT)**2,peakForce/LIMIT);
 let x=0,v=incoming,sum=0;
 const anchors=[];
 for(let j=0;j<5;j++){
  anchors.push(x+forces[j]/stiffness);
  v+=weights[j]*impulse/mass;x+=v*DT;sum+=weights[j]*impulse;
 }
 const velocities=anchors.slice(1).map((x,j)=>(x-anchors[j])/DT);
 const acceleration=velocities.slice(1).map((v,j)=>(v-velocities[j])/DT);
 const entryMismatch=Math.abs(velocities[0]-incoming);
 const exitMismatch=Math.abs(v-velocities.at(-1));
 // Penalize join-speed changes over a declared synthetic swing ramp.
 const peakAcceleration=Math.max(...acceleration.map(Math.abs),entryMismatch/.020,exitMismatch/.020);
 const rms=Math.sqrt(acceleration.reduce((s,a)=>s+a*a,0)/acceleration.length);
 const peakIndentation=peakForce/stiffness;
 const ok=Number.isFinite(peakAcceleration)&&peakIndentation<=LIMIT+1e-12&&
 Math.abs(sum-impulse)<1e-12&&Math.abs(v-incoming-impulse/mass)<1e-12;
 return {ok,loss:peakAcceleration+.2*rms,weights,peakAcceleration,rms,
 peakForce,peakIndentation,stiffness,entryMismatch,exitMismatch,exitVelocity:v,impulse:sum};
}
module.exports={evaluate};
