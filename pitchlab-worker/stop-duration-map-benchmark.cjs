'use strict';
// Artificial exact-position workload and timing only; no full controller speed claim.
const M=require('./adapters/stop-duration-map.cjs');
const {performance}=require('node:perf_hooks');
const recs=Array.from({length:80},(_,i)=>i<48?{seed:173313+22183*i,family:0}:{seed:230311204+22183*(i-48),family:1});
const fixture=recs.flatMap(rec=>Array.from({length:16},(_,j)=>M.fixture(rec,j)));
for(const mode of [0,1,2])for(const {f,durations} of fixture.slice(0,120))M.map(f,durations,mode);
for(let pass=0;pass<9;pass++){
 for(const mode of [pass%3,(pass+1)%3,(pass+2)%3]){
  const work=M.work(),start=performance.now(),cpu=process.cpuUsage();let accepted=0,unknown=0,checksum=0;
  for(const {f,durations} of fixture){const m=M.map(f,durations,mode,work);accepted+=m.admissible.length;unknown+=m.unresolved.length;checksum+=m.admissible.reduce((a,b)=>a+b,0);}
  const ms=performance.now()-start,c=process.cpuUsage(cpu);
  console.log(JSON.stringify({pass,mode,ms,cpuMs:(c.user+c.system)/1e3,accepted,unknown,checksum,work}));
 }
}
