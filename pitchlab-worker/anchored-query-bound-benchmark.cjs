'use strict';
const {performance}=require('node:perf_hooks'),assert=require('node:assert/strict'),A=require('./adapters/anchored-query-bound.cjs');
const inputs=[];for(let i=0;i<128;i++)inputs.push(...A.fixtures({seed:(487368+Math.imul(i,78631))>>>0,index:i,family:i%2}));
const trials=[[],[],[],[]],cpu=[[],[],[],[]],wn=[];
function trial(mode,repeat){const w=A.work(),start=performance.now(),c=process.cpuUsage();let check=0;for(let k=0;k<repeat;k++)for(const q of inputs){const r=A.query(q,mode,w);if(r!==null)check+=r[0]+r[1]+r[2];}
 return {mode,wall:performance.now()-start,cpu:Object.values(process.cpuUsage(c)).reduce((s,v)=>s+v,0)/1000,check,w};}
for(let i=0;i<4;i++)trial(i,1);
let base;
for(let j=0;j<5;j++)for(const mode of j%2?[3,2,1,0]:[0,1,2,3]){const x=trial(mode,12);if(base===undefined)base=x.check;assert.equal(x.check,base);trials[mode].push(x.wall);cpu[mode].push(x.cpu);wn[mode]=x.w;}
const med=x=>x.slice().sort((a,b)=>a-b)[Math.floor(x.length/2)];
for(let mode=0;mode<4;mode++)console.log(JSON.stringify({mode,wallMs:trials[mode],medianWallMs:med(trials[mode]),cpuMs:cpu[mode],medianCpuMs:med(cpu[mode]),work:wn[mode],sameCheck:true}));
