'use strict';
const B=require('../ball-core.cjs');
const {FRAME_SECONDS:FRAME,frameConfig,advanceFrame}=require('../ball-frame.cjs');
const dist=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]));
function evaluate(profile,caseDef){
 if(![1,2,3,4].includes(profile.substeps))throw new Error('invalid substeps');
 const refSubsteps=8, frames=Math.round(caseDef.seconds/FRAME);
 if(frames<1||frames>480*6)throw new Error('invalid length');
 const cfg=frameConfig(caseDef.config,profile.substeps);
 const refCfg=frameConfig(caseDef.config,refSubsteps);
 let s=B.state(caseDef.p,caseDef.v,caseDef.w),r=B.state(caseDef.p,caseDef.v,caseDef.w);
 let maxPositionError=0,maxVelocityError=0,maxPenetration=0,ok=true;
 for(let f=1;f<=frames;f++){
  s=advanceFrame(s,cfg,profile.substeps);r=advanceFrame(r,refCfg,refSubsteps);
  maxPositionError=Math.max(maxPositionError,dist(s.p,r.p));
  maxVelocityError=Math.max(maxVelocityError,dist(s.v,r.v));
  maxPenetration=Math.max(maxPenetration,cfg.r-s.p[2]);
  if(![...s.p,...s.v,...s.w,...s.q,s.t].every(Number.isFinite)||
      Math.abs(Math.hypot(...s.q)-1)>1e-8||Math.abs(s.t-f*FRAME)>1e-8||s.p[2]<cfg.r-1e-8)ok=false;
 }
 const eventTypes=s.events.map(e=>e.type),referenceTypes=r.events.map(e=>e.type);
 if(JSON.stringify(eventTypes)!==JSON.stringify(referenceTypes)||s.out!==r.out)ok=false;
 const eventTimeError=eventTypes.length===referenceTypes.length?Math.max(0,...s.events.map((e,i)=>Math.abs(e.t-r.events[i].t))):1;
 // Engineering numerical error, not measured realism. Normalize velocity to a 1 ms
 // displacement and time to a 1 m/s displacement. Preserve the 480 Hz external tick.
 const loss=maxPositionError+.001*maxVelocityError+eventTimeError;
 return {ok,loss,maxPositionError,maxVelocityError,eventTimeError,maxPenetration,eventTypes,referenceTypes,
   outerFrames:frames,innerSteps:frames*profile.substeps,referenceSubsteps:refSubsteps};
}
module.exports={evaluate};
