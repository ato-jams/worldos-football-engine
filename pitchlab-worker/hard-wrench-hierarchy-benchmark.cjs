'use strict';
const {performance}=require('node:perf_hooks'),A=require('./adapters/hard-wrench-hierarchy.cjs');
const queue=require('./queue.json'),task=[...queue.tasks,...queue.completedTasks].find(t=>t.id==='synthetic-hard-wrench-control-hierarchy');if(!task)throw Error('approved task unavailable');
const fixtures=[...task.training,...task.holdout],modes=[0,1,2,3,4];
for(const mode of modes){
 const start=performance.now(),rows=fixtures.map(f=>A.evaluate({mode},f)),wall=performance.now()-start,sum=k=>rows.reduce((a,b)=>a+b[k],0);
 console.log(JSON.stringify({mode,validationWallMsIncludingOracle:wall,ok:rows.every(x=>x.ok),fixtures:rows.length,views:sum('views'),workProxy:sum('workProxy'),referenceWorkProxy:sum('referenceWorkProxy'),...Object.fromEntries(Object.keys(A.counts()).map(k=>[k,sum(k)])),falsePass:sum('falsePass'),falseReject:sum('falseReject'),mismatches:sum('mismatches'),maxPointError:Math.max(...rows.map(r=>r.maxPointError)),maxForceError:Math.max(...rows.map(r=>r.maxForceError)),maxShareError:Math.max(...rows.map(r=>r.maxShareError)),maxPressureError:Math.max(...rows.map(r=>r.maxPressureError)),meanLoss:sum('loss')/rows.length}));
}
// Measure search only on identical already-generated inputs. Independent
// oracle validation above is not the candidate execution latency.
const state=fixtures.flatMap(f=>Array.from({length:24},(_,view)=>A.fixture(f,view))),timings=Object.fromEntries(modes.map(m=>[m,[]]));
function execute(mode){const start=performance.now();for(const f of state)A.run(f,mode);return performance.now()-start;}
for(const mode of modes)execute(mode);
for(let i=0;i<5;i++)for(const mode of modes.slice(i).concat(modes.slice(0,i)))timings[mode].push(execute(mode));
for(const mode of modes){const t=timings[mode],v=t.slice().sort((a,b)=>a-b);console.log(JSON.stringify({mode,searchOnlyWallMs:t,medianSearchOnlyWallMs:v[2]}));}
