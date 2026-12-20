'use strict';
const {performance}=require('node:perf_hooks');
const {fixturePaths,search}=require('./adapters/discrete-pva-prefilter.cjs');
const task=require('./fixtures/discrete-pva-prefilter.cjs');
const modes=[0,1,2,3,4,5],rows=[];const q=(a,p)=>a.sort((x,y)=>x-y)[Math.ceil(a.length*p)-1];
for(const [split,fixtures] of [['training',task.training],['holdout',task.holdout]]){
 const all=fixtures.map(fixturePaths);
 const results=modes.map(mode=>({mode,geo:0,guard:0,cache:0,accepted:0,preRejected:0,uncertain:0,ms:[]}));
 // Warm all profiles, then interleave/reverse ordering. Timing only:
 // CI eligibility is strictly deterministic counts, never wall clock.
 for(const mode of modes)for(const p of all)search(p,mode);
 for(let i=0;i<all.length;i++)for(const mode of (i%2?[...modes].reverse():modes)){
  const p=all[i],v=search(p,mode,true),r=results[mode];
  r.geo+=v.work.geometryCalls;r.guard+=v.work.guardSamples;r.cache+=v.work.cacheRows;
  r.accepted+=v.feasible.length;r.preRejected+=v.preRejected.length;r.uncertain+=v.uncertain.length;
  if(v.falseRejects)throw Error('false prefilter rejection');
  for(let repeat=0;repeat<3;repeat++){const t=performance.now();search(p,mode);r.ms.push(performance.now()-t);}
 }
 for(const r of results){r.p50ms=+q(r.ms,.5).toFixed(3);r.p95ms=+q(r.ms,.95).toFixed(3);delete r.ms;}
 rows.push({split,fixtures:all.length,paths:all.reduce((s,p)=>s+p.length,0),results});
}
console.log(JSON.stringify(rows,null,2));
