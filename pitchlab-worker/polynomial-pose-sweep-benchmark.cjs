'use strict';
const P=require('./adapters/polynomial-pose-sweep.cjs'),fs=require('node:fs');
const args=process.argv.slice(2);
const queue=JSON.parse(fs.readFileSync(args[0]??__dirname+'/queue.json','utf8'));
const task=[...(queue.tasks??[]),...(queue.completedTasks??[])].find(x=>x.id==='synthetic-polynomial-pose-to-swept-envelope')??queue;
const records=[...task.training,...task.holdout];
const fixtures=records.flatMap(r=>Array.from({length:12},(_,view)=>({f:P.fixture(r,view),depth:r.family?4:3})));
for(let mode=0;mode<4;mode++){
 const start=performance.now(),rows=records.map(r=>P.evaluate({mode},r)),sum=k=>rows.reduce((s,r)=>s+r[k],0),kinds={};
 for(const x of rows)for(const p of x.rows)kinds[p.result]=(kinds[p.result]??0)+1;
 console.log(JSON.stringify({mode,fixtures:rows.length,validationWallMsIncludingBaseline:performance.now()-start,trainLoss:rows.slice(0,task.training.length).reduce((s,r)=>s+r.loss,0)/task.training.length,holdoutLoss:rows.slice(task.training.length).reduce((s,r)=>s+r.loss,0)/task.holdout.length,maxFixtureLoss:Math.max(...rows.map(r=>r.loss)),views:sum('views'),workProxy:sum('workProxy'),referenceWorkProxy:sum('referenceWorkProxy'),falseReject:sum('falseReject'),falseClear:sum('falseClear'),mismatches:sum('mismatches'),kinds}));
}
const times=Array.from({length:4},()=>[]);
for(let rep=0;rep<4;rep++)for(let j=0;j<4;j++){
 const mode=(rep+j)%4,start=performance.now();for(const {f,depth} of fixtures)P.certify(f,depth,mode);
 times[mode].push(performance.now()-start);
}
for(let mode=0;mode<4;mode++){
 const t=times[mode],s=t.slice().sort((a,b)=>a-b);
 console.log(JSON.stringify({mode,searchOnlyWallMs:t,median:(s[1]+s[2])/2}));
}
