'use strict';
const fs=require('node:fs'),{performance}=require('node:perf_hooks'),p=require('node:path'),a=require('./adapters/swept-path-geometry.cjs');
const queue=JSON.parse(fs.readFileSync(p.join(__dirname,'queue.json'),'utf8')),task=[...(queue.tasks??[]),...(queue.completedTasks??[])].find(t=>t.id==='synthetic-continuous-swept-path-envelope');
if(!task)throw Error('missing task');const records=[...task.training,...task.holdout];
for(let mode=0;mode<5;mode++){
 const start=performance.now(),v=records.map(q=>a.evaluate({mode},q)),sum=k=>v.reduce((s,x)=>s+x[k],0),by=v=>v.reduce((s,x)=>s+x.loss,0)/v.length;
 const kinds={};for(const q of v)for(const row of q.rows){const key=row.result+':'+row.reason;kinds[key]=(kinds[key]??0)+1;}
 console.log(JSON.stringify({mode,validationWallMsIncludingOracle:performance.now()-start,ok:v.every(q=>q.ok),fixtures:v.length,views:sum('views'),falseReject:sum('falseReject'),falseClear:sum('falseClear'),mismatches:sum('mismatches'),workProxy:sum('workProxy'),referenceWorkProxy:sum('referenceWorkProxy'),...Object.fromEntries(Object.keys(a.work()).map(k=>[k,sum(k)])),trainLoss:by(v.slice(0,task.training.length)),holdoutLoss:by(v.slice(task.training.length)),maxFixtureLoss:Math.max(...v.map(x=>x.loss)),kinds}));
}
const fixtures=records.flatMap(rec=>Array.from({length:16},(_,view)=>a.fixture(rec,view))),t=Array.from({length:5},()=>[]);
for(let r=0;r<3;r++)for(let i=0;i<5;i++){const mode=(i+r)%5,start=performance.now();for(const f of fixtures)a.check(f,mode);t[mode].push(performance.now()-start);}
for(let mode=0;mode<5;mode++)console.log(JSON.stringify({mode,searchOnlyWallMs:t[mode],medianSearchOnlyWallMs:t[mode].slice().sort((a,b)=>a-b)[1]}));
