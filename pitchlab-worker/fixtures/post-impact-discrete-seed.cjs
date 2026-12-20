'use strict';
const group=(split)=>Array.from({length:16},(_,index)=>({id:split+'-'+String(index+1).padStart(2,'0'),index,seed:(split==='train'?829993:1847731)+index*9209}));
module.exports={
 id:'synthetic-post-impact-discrete-seed-parity',
 adapter:'adapters/post-impact-discrete-seed.cjs',
 evidence:'Already-public ball-core.cjs split-tick strike with artificial 3D rigid-point foot samples, actual momentum/spin/event checks, both-foot sampled histories and next-tick acceleration guard. Numerical parity of a synthetic state boundary only; no private source, archive, human measurements, anatomical feasibility or gameplay claim.',
 baseline:{mode:0},training:group('train'),holdout:group('holdout'),
 candidates:[{mode:1},{mode:2},{mode:3},{mode:4}],batchSize:4,minImprovement:.001,maxHoldoutRegression:0
};
