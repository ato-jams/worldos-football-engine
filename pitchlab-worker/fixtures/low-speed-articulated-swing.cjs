'use strict';
const base={hip:[0,0,.79],hipV:[.04,0,0],swing:[-.12,.09,.02],swingV:[0,0,0],stance:[0,-.11,0],ball:[.38,.06,.11],ballV:[.16,.02,0],targetV:[.55,.12,0],upper:.43,lower:.44,tMin:.28,tMax:.66,mu:.90,mass:70,maxLoad:2.4,supportHalfX:.28,supportHalfY:.22,footRadius:.055,ballRadius:.11};
const f=(id,i,holdout=false)=>{const side=i%2?1:-1,band=Math.floor(i/2)%5;return {id,...structuredClone(base),hipV:[.02+.012*(i%5),side*.006,0],swing:[-.16+.012*band,side*(.075+.008*(i%3)),.018],stance:[.01,-side*(.10+.006*(i%4)),0],ball:[.33+.009*(i%7),side*(.035+.007*(i%4)),.11],ballV:[.08+.025*(i%6),side*.018,0],targetV:[.32+.055*(i%8),side*(.04+.025*(i%5)),0],mu:.72+.05*(i%5),tMin:.25+.01*(i%3),tMax:.58+.015*(i%4),upper:.41+.006*(i%4),lower:.43+.005*(i%3),supportHalfY:.205+.006*(i%4),...(holdout?{mass:66+(i%6)*3,maxLoad:2.25+.04*(i%4)}:{})};};
const training=Array.from({length:40},(_,i)=>f(`train-${String(i).padStart(2,'0')}`,i));
const holdout=Array.from({length:24},(_,i)=>f(`held-${String(i).padStart(2,'0')}`,i+41,true));
const candidates=[
 [5,1,1],[7,1,1],[9,1,1],[3,3,1],[3,5,1],[3,7,1],[3,1,3],[3,1,5],[3,1,7],
 [5,3,1],[7,5,1],[9,7,1],[5,1,3],[7,1,5],[9,1,7],
 [3,3,3],[3,5,5],[3,7,7],[5,3,3],[7,5,5],[9,7,7],[9,3,3],[5,7,3],[5,3,7]
].map(([times,knees,clearances])=>({times,knees,clearances}));
module.exports={id:'synthetic-low-speed-articulated-swing-retiming',adapter:'adapters/low-speed-articulated-swing.cjs',evidence:'Artificial 2.5D two-link leg and foot trajectory search from a low-speed two-support state. Engineering screening only: no human-measured limits, private data, named techniques, or claim of biological feasibility.',baseline:{times:3,knees:1,clearances:1},training,holdout,candidates,batchSize:24,minImprovement:.0001,maxHoldoutRegression:1e-9,matrixShards:4};
