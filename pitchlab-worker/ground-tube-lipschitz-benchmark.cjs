'use strict';
const A=require('./adapters/ground-tube-lipschitz.cjs'),assert=require('node:assert/strict'),{performance}=require('node:perf_hooks');
const fixtures=[];for(let i=0;i<96;i++)for(let j=0;j<32;j++)fixtures.push(A.fixture({seed:2752319+i*19281,family:i%2},j));
function trial(m){
 const work=A.work(),result=[],start=performance.now(),cpu=process.cpuUsage();
 for(const f of fixtures){const w=A.work(),r=A.classify(f,m,w);for(const k of Object.keys(work))work[k]+=w[k];result.push(r);}
 const cpuMs=Object.values(process.cpuUsage(cpu)).reduce((s,x)=>s+x,0)/1000;return {m,wallMs:performance.now()-start,cpuMs,work,result};
}
const values=[[],[],[]];for(let m=0;m<3;m++)trial(m);
const baseline=trial(0).result;
for(let i=0;i<5;i++)for(const m of i%2?[2,1,0]:[0,1,2]){const x=trial(m);assert(baseline.every((r,i)=>r!=='clear'||x.result[i]==='clear'));values[m].push({...x,result:undefined,clears:x.result.filter(x=>x==='clear').length});}
const med=x=>x.slice().sort((a,b)=>a-b)[2];
for(let m=0;m<3;m++)console.log(JSON.stringify({mode:m,fixtures:fixtures.length,medianCpuMs:med(values[m].map(x=>x.cpuMs)),medianWallMs:med(values[m].map(x=>x.wallMs)),samples:values[m]}));
