'use strict';
const B=require('./ball-core.cjs');
const FRAME_SECONDS=1/480;
// Preserve the public simulation tick; the finer integration is isolated to ball dynamics.
// The default remains the original PitchLab behavior until a candidate is integrated.
function frameConfig(options={},substeps=1){
 if(![1,2,3,4,8].includes(substeps))throw new RangeError('Unsupported substep count');
 return B.config({...options,dt:FRAME_SECONDS/substeps});
}
function advanceFrame(state,config,substeps=1){
 if(![1,2,3,4,8].includes(substeps)||Math.abs(config.dt*substeps-FRAME_SECONDS)>1e-12)
  throw new RangeError('Ball substeps must cover exactly one external frame');
 let result=state;
 for(let k=0;k<substeps;k++)result=B.step(result,config);
 return result;
}
module.exports={FRAME_SECONDS,frameConfig,advanceFrame};
