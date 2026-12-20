'use strict';
const group=split=>Array.from({length:16},(_,index)=>({id:split+'-'+String(index+1).padStart(2,'0'),index,seed:(split==='train'?490147:928511)+index*9239}));
module.exports={
 id:'synthetic-touchdown-pivot-rate-parity',adapter:'adapters/touchdown-pivot-rate.cjs',
 evidence:'Independent artificial sagittal sole segment in 3D yaw direction, actual consecutive landing sample versus old support rate and zero reset, exact floor-anchor/pivot switch and independent next-tick discrete guard oracle. No game source, archive, human measurements, force or anatomical feasibility.',
 baseline:{mode:0},training:group('train'),holdout:group('holdout'),candidates:[{mode:1},{mode:2}],batchSize:2,minImprovement:.001,maxHoldoutRegression:0
};
