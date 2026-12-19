'use strict';
const clone=structuredClone;
const rand=seed=>()=>((seed=(Math.imul(seed,1664525)+1013904223)>>>0)/2**32);
function recipes(seed,split){return Array.from({length:16},(_,index)=>({id:split+'-'+String(index+1).padStart(2,'0'),seed,split,index,maxBudget:4}));}
function materialize(r){
 if(!r||!['train','holdout'].includes(r.split)||!Number.isInteger(r.seed)||!Number.isInteger(r.index)||r.index<0||r.index>=16||r.id!==r.split+'-'+String(r.index+1).padStart(2,'0'))return null;
 const u=rand((r.seed^Math.imul(r.index+1,0x9e3779b1))>>>0),mass=.43,J=[.1+u()*.04,(u()-.5)*.02],before=[.1,(u()-.5)*.1],after=[before[0]+J[0]/mass,before[1]+J[1]/mass];
 const event={id:'impact',tick:1,ballBefore:before,ballAfter:after,impulse:J,mass};
 const recovery={complete:true,com:[0,0],feet:[{id:'L',p:[0,.1],load:.48,z:0},{id:'R',p:[0,-.1],load:.52,z:0}]};
 const count=7+Math.floor(u()*7),phases=['body','collision','recovery','clearance','candidate'];
 const units=Array.from({length:count},(_,i)=>({id:'u'+String(i).padStart(2,'0'),order:i,phase:phases[Math.min(phases.length-1,Math.floor(i*phases.length/count))],verdict:'pass',cost:1}));
 if(r.index===12)units[units.length-1].verdict='unknown';
 if(r.index===13)units[Math.floor(units.length/2)].verdict='reject';
 const budget=2+Math.floor(u()*3),frames=[{tick:0,complete:true,revision:'r0',goal:'g0',budget,guardBudget:4,events:[],recovery:{...clone(recovery),complete:false},units:clone(units)}];
 for(let tick=1;tick<=8;tick++)frames.push({tick,complete:true,revision:'r0',goal:'g0',budget,guardBudget:4,events:tick===1?[clone(event),clone(event)]:tick===2?[clone(event)]:[],recovery:tick<2?{...clone(recovery),complete:false}:clone(recovery),units:clone(units)});
 if(r.index===3)for(const f of frames)f.units.reverse();
 if(r.index===4)for(const f of frames)f.units[1].order=0;
 if(r.index===5)for(const f of frames)f.units[1].order=2;
 if(r.index===6)frames[2].guardBudget=2;
 if(r.index===7)for(const f of frames)if(f.tick>=4){f.recovery.feet[0].load=.5;f.recovery.feet[1].load=.5;}
 if(r.index===8)frames[1].events=[event,{...event,mass:.5}];
 if(r.index===9)for(const f of frames)if(f.tick>1)f.recovery.feet[0].load=-.1;
 if(r.index===10)frames[5].revision='r1';
 if(r.index===11)frames[5].units[0].cost=2;
 if(r.index===14)frames[5].complete=false;
 if(r.index===15){frames[5].events=[{...event,id:'future',tick:9}];frames[5].recovery.feet=null;frames[5].units[1].order=0;}
 return {id:r.id,maxBudget:r.maxBudget,frames};
}
const task={id:'synthetic-explicit-step-context-ledger',adapter:'adapters/step-context-ledger.cjs',evidence:'Artificial explicit live/shadow step-context ownership, one-time actual event consumption, ordered P08/P09/P10 finalization and independent fail-closed guard/work ledgers. No game runtime, human motion data, technique labels, movement generation or physical-feasibility claim.',baseline:{resume:0,slots:0},training:recipes(43171,'train'),holdout:recipes(91733,'holdout'),candidates:[{resume:1,slots:4},{resume:1,slots:8},{resume:1,slots:16},{resume:0,slots:16},{resume:1,slots:24}],batchSize:5,minImprovement:.001,maxHoldoutRegression:0};
module.exports={task,materialize};
