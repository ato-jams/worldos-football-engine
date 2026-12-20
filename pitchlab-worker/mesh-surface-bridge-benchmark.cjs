'use strict';
const {performance}=require('node:perf_hooks'),M=require('./adapters/mesh-surface-bridge.cjs');
const fixtures=[
 ...Array.from({length:48},(_,i)=>({id:'mesh-surf-train-'+i,seed:411207+i*15791,index:i,family:0})),
 ...Array.from({length:32},(_,i)=>({id:'mesh-surf-hold-'+i,seed:8215711+i*17393,index:140+i,family:1})),
];
const result=(mode,rows)=>{
 const sum=(key)=>rows.reduce((s,v)=>s+v[key],0);
 const W=k=>Object.fromEntries(Object.keys(M.work()).map(x=>[x,rows.reduce((s,v)=>s+v[k][x],0)]));
 return {mode,fixtures:rows.length,allOK:rows.every(v=>v.ok),views:sum('views'),mismatches:sum('mismatches'),falseClear:sum('falseClear'),falseReject:sum('falseReject'),
 referenceWork:W('referenceWork'),trialWork:W('trialWork'),kindCounts:Object.fromEntries(['clear','reject','unknown'].map(k=>[k,rows.reduce((s,v)=>s+v.rows.filter(q=>q.result===k).length,0)]))};
};
function search(mode){
 let rows=[];const start=performance.now();
 // Measure complete candidate sweep only (reference omitted), including
 // validation and tree construction per mesh. No I/O in measured body.
 for(const f of fixtures){
  const mesh=M.validate(M.syntheticMesh(f)),w=M.work(),tree=mode>=2?M.build(mesh.triangles,mode===2?2:4,w):null;
  const sub=[];for(let i=0;i<12;i++)sub.push(M.sweep(mesh,M.syntheticQuery(f,i,mesh),mode,w,tree));rows.push(sub);
 }
 return {rows,wall:performance.now()-start};
}
if(require.main===module){
 for(let m=0;m<4;m++)console.log(JSON.stringify(result(m,fixtures.map(f=>M.evaluate({mode:m},f)))));
 const timing=[[],[],[],[]],baseline=search(0).rows;for(let q=0;q<5;q++)for(let i=0;i<4;i++){
  const m=(i+q)%4,a=search(m);if(JSON.stringify(a.rows)!==JSON.stringify(baseline))throw Error('search parity');timing[m].push(a.wall);
 }
 for(let i=0;i<4;i++)console.log(JSON.stringify({mode:i,searchOnlyMs:timing[i],medianMs:timing[i].slice().sort((a,b)=>a-b)[2]}));
}
module.exports={fixtures,result,search};
