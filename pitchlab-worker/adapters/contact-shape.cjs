'use strict';
// Isolated 1-D normal-impulse screen. Artificial conditions, not
// empirical motion or a full boot-ball contact simulation.
const DT=1/480;
function evaluate(profile,f){
 const {end,shoulder}=profile;
 const weights=[end,shoulder,1-2*end-2*shoulder,shoulder,end];
 const {impulse,mass,stiffness,incoming}=f;
 if(![impulse,mass,stiffness,incoming].every(Number.isFinite)||impulse<=0||mass<=0||stiffness<=0)throw Error('invalid fixture');
 if(weights.some(w=>!Number.isFinite(w)||w<=0||w>.32+1e-12)||Math.abs(weights.reduce((a,b)=>a+b,0)-1)>1e-12)
  return {ok:false,loss:1e12};
 const force=weights.map(w=>impulse*w/DT);
 let x=0,v=incoming,total=0;
 const anchors=[-DT*incoming];
 for(let i=0;i<weights.length;i++){
  anchors.push(x+force[i]/stiffness);
  total+=impulse*weights[i];v+=impulse*weights[i]/mass;x+=v*DT;
 }
 anchors.push(x);
 const accelerations=anchors.slice(1,-1).map((p,i)=>(anchors[i+2]-2*p+anchors[i])/(DT*DT));
 const peakAcceleration=Math.max(...accelerations.map(Math.abs));
 const rms=Math.sqrt(accelerations.reduce((s,a)=>s+a*a,0)/accelerations.length);
 const peakForce=Math.max(...force);
 const allForce=[0,...force,0];
 const forceRate=Math.max(...allForce.slice(1).map((x,i)=>Math.abs(x-allForce[i])/DT));
 const ok=Math.abs(total-impulse)<1e-12&&Math.abs(v-incoming-impulse/mass)<1e-12&&peakForce<=.32*impulse/DT+1e-10&&anchors.every(Number.isFinite);
 return {ok,loss:peakAcceleration+.2*rms,weights,peakAcceleration,rms,peakForce,forceRate,peakIndentation:peakForce/stiffness,exitVelocity:v,impulse:total,frames:weights.length};
}
module.exports={evaluate};
