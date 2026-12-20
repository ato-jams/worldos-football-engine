'use strict';
const {performance}=require('node:perf_hooks');
const A=require('./adapters/phase-duration-envelope.cjs');
const queue=require('./queue.json');
const task=[...queue.tasks,...queue.completedTasks].find(t=>t.id==='synthetic-coupled-phase-duration-envelope');
if(!task)throw Error('approved task unavailable');
const fixtures=[...task.training,...task.holdout];
const modes=[0,1,2,3,4,5];
for(const mode of modes){
 const rows=[],start=performance.now();for(const f of fixtures)rows.push(A.evaluate({mode},f));
 const elapsed=performance.now()-start,sum=k=>rows.reduce((a,b)=>a+b[k],0);
 console.log(JSON.stringify({mode,validationWallMsIncludingOracle:elapsed,ok:rows.every(x=>x.ok),fixtures:rows.length,views:sum('views'),durations:sum('durations'),referencePvaSamples:sum('referencePvaSamples'),pvaSamples:sum('pvaSamples'),loadSteps:sum('loadSteps'),loadBackSteps:sum('loadBackSteps'),pairTests:sum('pairTests'),chordSamples:sum('chordSamples'),lowerTests:sum('lowerTests'),exactCalls:sum('exactCalls'),referenceExactCalls:sum('referenceExactCalls'),falsePass:sum('falsePass'),falseReject:sum('falseReject'),mismatches:sum('mismatches'),meanLoss:sum('loss')/rows.length}));
}

// Additional search-only wall timings, same generated phase fixtures and
// identical finite grids, warm-up then interleaved mode order. Never rank
// physical results by scheduler/host timing. The full evaluate() above
// also includes independent oracle validation on every non-baseline mode.
const phases=fixtures.flatMap(f=>Array.from({length:12},(_,view)=>A.makeFixture(f,view)));
const durations=Object.fromEntries(modes.map(mode=>[mode,[]]));
function searchOnly(mode){const t=performance.now();let n=0;for(const f of phases){const q=A.search(f,mode);n+=q.rows.length;}const elapsed=performance.now()-t;if(n!==phases.length*18)throw Error('coverage');return elapsed;}
for(const m of modes)searchOnly(m);
for(let i=0;i<5;i++)for(const m of modes.slice(i).concat(modes.slice(0,i)))durations[m].push(searchOnly(m));
for(const m of modes){const a=durations[m],s=a.slice().sort((x,y)=>x-y);console.log(JSON.stringify({mode:m,searchOnlyWallMs:a,medianSearchOnlyWallMs:s[2]}));}
