'use strict';
function group(split,n=16){
 const base=split==='train'?53941:670321;
 return Array.from({length:n},(_,index)=>({id:split+'-'+String(index+1).padStart(2,'0'),split,index,seed:base+8191*index}));
}
module.exports={
 id:'synthetic-discrete-pva-recovery-prefilter',
 adapter:'adapters/discrete-pva-prefilter.cjs',
 evidence:'Artificial 3D endpoint-polynomial point paths with discrete finite differences, pre-impact velocity guard, and independent rotating cuboid/sphere sample checks. No human measurement, game source or archive data. Rejection witness only; not continuous/contact/full-body feasibility.',
 baseline:{mode:0},training:group('train'),holdout:group('holdout'),
 candidates:[{mode:1},{mode:2},{mode:3},{mode:4},{mode:5}],batchSize:5,minImprovement:1,maxHoldoutRegression:0
};
