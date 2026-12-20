'use strict';
// Timing is informational, outside the deterministic worker score. Do not
// count the verification oracle as avoided work in the real pipeline.
const {performance}=require('node:perf_hooks'),a=require('./adapters/com-support-reach-intersection.cjs'),t=require('./fixtures/com-support-reach-intersection.cjs');
const fixtures=t.holdout.flatMap(f=>Array.from({length:14},(_,i)=>a.makeFixture(f,i)));
const trials=7,reps=40,run=(mode,reps)=>{
 const start=performance.now(),counts={pass:0,reject:0,unknown:0,exactCalls:0,samples:0};
 for(let i=0;i<reps;i++)for(const f of fixtures){
  const z=a.pipeline(f,mode);counts[z.kind]++;counts.exactCalls+=z.actualCalls;counts.samples+=z.samples;
 }
 return {ms:(performance.now()-start)/reps,counts:Object.fromEntries(Object.entries(counts).map(([k,v])=>[k,v/reps]))};
};
const reports=[[],[],[]];
for(const mode of [0,1,2])run(mode,20);
for(let j=0;j<trials;j++)for(const mode of j%2?[2,1,0]:[0,1,2])reports[mode].push(run(mode,reps));
const summary=reports.map((r,mode)=>({mode,medianMs:r.map(x=>x.ms).sort((a,b)=>a-b)[Math.floor(trials/2)],runsMs:r.map(x=>x.ms),counts:r[0].counts}));
console.log(JSON.stringify({node:process.version,fixtures:fixtures.length,trials,reps,summary},null,2));
