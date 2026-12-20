'use strict';
// Informational wall-time only. Includes each full candidate's feasibility
// and witness; excludes independent comparison oracle. Count that as part
// of the verification task, not an application saving.
const {performance}=require('node:perf_hooks'),a=require('./adapters/variable-load-cop-interval.cjs'),t=require('./fixtures/variable-load-cop-interval.cjs');
const fixtures=t.holdout.flatMap(f=>Array.from({length:20},(_,i)=>a.makeFixture(f,i)));
const trials=7,reps=50,run=(mode,reps)=>{
 const start=performance.now(),counts={feasible:0,empty:0,unknown:0,exactCalls:0,pairVertices:0,triples:0,supportEvaluations:0,inequalities:0};
 for(let i=0;i<reps;i++)for(const f of fixtures){
  const z=a.pipeline(f,mode);counts[z.kind]++;counts.exactCalls+=z.actualCalls;for(const k of ['pairVertices','triples','supportEvaluations','inequalities'])counts[k]+=z[k];
 }
 return {ms:(performance.now()-start)/reps,counts:Object.fromEntries(Object.entries(counts).map(([k,v])=>[k,v/reps]))};
};
const reports=[[],[],[]];for(const mode of [0,1,2])run(mode,25);
for(let j=0;j<trials;j++)for(const mode of j%2?[2,1,0]:[0,1,2])reports[mode].push(run(mode,reps));
console.log(JSON.stringify({node:process.version,fixtures:fixtures.length,trials,reps,summary:reports.map((r,mode)=>({mode,medianMs:r.map(x=>x.ms).sort((a,b)=>a-b)[Math.floor(trials/2)],runsMs:r.map(x=>x.ms),counts:r[0].counts}))},null,2));
