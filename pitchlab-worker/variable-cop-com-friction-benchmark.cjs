'use strict';
// Informational pipeline timing; excludes independent comparison oracle.
const {performance}=require('node:perf_hooks'),a=require('./adapters/variable-cop-com-friction.cjs'),t=require('./fixtures/variable-cop-com-friction.cjs');
const f=t.holdout.flatMap(f=>Array.from({length:20},(_,i)=>a.makeFixture(f,i))),trials=7,reps=30,modes=[0,1,2,3];
const run=(mode,reps)=>{
 const start=performance.now(),cnt={nonempty:0,empty:0,unknown:0,actualCalls:0,pairs:0,edges:0,triples:0,planeVisits:0,projectionCandidates:0,supportEvaluations:0,shareExactCalls:0};
 for(let i=0;i<reps;i++)for(const x of f){const z=a.pipeline(x,mode);cnt[z.kind]++;for(const k of Object.keys(cnt).slice(3))cnt[k]+=z[k];}
 return {ms:(performance.now()-start)/reps,counts:Object.fromEntries(Object.entries(cnt).map(([k,v])=>[k,v/reps]))};
};
const reports=modes.map(()=>[]);for(const mode of modes)run(mode,15);
for(let j=0;j<trials;j++)for(const mode of j%2?modes.slice().reverse():modes)reports[mode].push(run(mode,reps));
console.log(JSON.stringify({node:process.version,fixtures:f.length,trials,reps,summary:reports.map((r,mode)=>({mode,medianMs:r.map(x=>x.ms).sort((a,b)=>a-b)[Math.floor(trials/2)],runsMs:r.map(x=>x.ms),counts:r[0].counts}))},null,2));
