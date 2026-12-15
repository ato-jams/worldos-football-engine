'use strict';
const fs=require('node:fs');
const path=require('node:path');
const crypto=require('node:crypto');
const {isDeepStrictEqual}=require('node:util');
const {execFileSync}=require('node:child_process');
const root=path.resolve(__dirname,'..');
const hash=x=>crypto.createHash('sha256').update(JSON.stringify(x)).digest('hex');
const fail=m=>{throw new Error(m)};
const read=p=>JSON.parse(fs.readFileSync(p,'utf8'));
function validateTask(t){
 if(!t||!/^[-a-z0-9]+$/.test(t.id)||typeof t.evidence!=='string'||!t.evidence.trim())fail('task id/evidence');
 if(!t.adapter||!/^adapters\/[-a-z0-9]+\.cjs$/.test(t.adapter))fail('adapter path');
 if(!t.baseline||typeof t.baseline!=='object'||Array.isArray(t.baseline))fail('baseline');
 if(!Array.isArray(t.training)||!t.training.length||!Array.isArray(t.holdout)||!t.holdout.length)fail('training and independent holdout required');
 const ids=[...t.training,...t.holdout].map(x=>x.id);
 if(ids.some(x=>typeof x!=='string'||!x)||new Set(ids).size!==ids.length)fail('duplicate/missing case id');
 if(!Array.isArray(t.candidates)||!t.candidates.length||t.candidates.length>10000)fail('candidate list');
 if(!Number.isInteger(t.batchSize)||t.batchSize<1||t.batchSize>25)fail('batch size');
 if(!Number.isFinite(t.minImprovement)||t.minImprovement<=0)fail('minimum improvement');
 if(!Number.isFinite(t.maxHoldoutRegression)||t.maxHoldoutRegression<0)fail('holdout tolerance');
 for(const c of t.candidates){
  if(!c||typeof c!=='object'||Array.isArray(c)||!Object.keys(c).length)fail('empty candidate');
  for(const [k,v] of Object.entries(c)){
   if(!Object.hasOwn(t.baseline,k)||!Number.isFinite(v)||!Number.isFinite(t.baseline[k]))fail('candidate must change an approved finite numeric parameter');
  }
 }
 if(new Set(t.candidates.map(hash)).size!==t.candidates.length)fail('duplicate candidates');
}
function score(adapter,profile,cases){
 const rows=cases.map(c=>{
  // Same immutable fixture for each comparison; re-run for deterministic output.
  const run=()=>adapter.evaluate(structuredClone(profile),structuredClone(c));
  const a=run(), b=run();
  if(!isDeepStrictEqual(a,b))fail('non-deterministic result: '+c.id);
  if(!a||typeof a.ok!=='boolean'||!Number.isFinite(a.loss)||a.loss<0)fail('invalid measurement: '+c.id);
  return {id:c.id,...a};
 });
 return {ok:rows.every(x=>x.ok),loss:rows.reduce((sum,x)=>sum+x.loss,0)/rows.length,rows};
}
function batch(task,adapter,start=0){
 validateTask(task);
 if(!Number.isInteger(start)||start<0||start>=task.candidates.length)fail('invalid cursor');
 const baseTrain=score(adapter,task.baseline,task.training),baseHoldout=score(adapter,task.baseline,task.holdout);
 if(!baseTrain.ok||!baseHoldout.ok)fail('baseline violates hard guards; investigate before optimization');
 const end=Math.min(start+task.batchSize,task.candidates.length),trials=[];
 for(let i=start;i<end;i++){
  const profile={...task.baseline,...task.candidates[i]};
  if(isDeepStrictEqual(profile,task.baseline))fail('candidate does not change baseline');
  const training=score(adapter,profile,task.training),holdout=score(adapter,profile,task.holdout);
  const delta=baseTrain.loss-training.loss,heldDelta=holdout.loss-baseHoldout.loss;
  const individualHoldoutOk=holdout.rows.every((r,j)=>r.loss-baseHoldout.rows[j].loss<=task.maxHoldoutRegression);
  const eligible=training.ok&&holdout.ok&&delta>=task.minImprovement&&individualHoldoutOk&&heldDelta<=task.maxHoldoutRegression;
  trials.push({index:i,profile,training,holdout,delta,heldDelta,eligible});
 }
 const best=trials.filter(x=>x.eligible).sort((a,b)=>b.delta-a.delta||a.index-b.index)[0]??null;
 return {task:task.id,taskHash:hash(task),evidence:task.evidence,baseline:task.baseline,baseTrain,baseHoldout,
  start,end,trials,best,next:end<task.candidates.length?end:null,classification:'candidate comparisons only; not completed development loops'};
}
function main(){
 const queue=read(path.join(__dirname,'queue.json'));
 if(queue.schema!==1||!Array.isArray(queue.tasks))fail('invalid queue');
 if(new Set(queue.tasks.map(x=>x.id)).size!==queue.tasks.length)fail('duplicate task ids');
 const taskIndex=Number(process.env.TASK_INDEX||0),start=Number(process.env.CURSOR||0);
 if(!Number.isInteger(taskIndex)||taskIndex<0||taskIndex>queue.tasks.length)fail('invalid task index');
 const out=process.env.GITHUB_OUTPUT;
 const publish=kv=>{if(out)fs.appendFileSync(out,Object.entries(kv).map(([k,v])=>k+'='+v+'\n').join(''));};
 if(taskIndex===queue.tasks.length){publish({pending:'false'});console.log('No approved work. Idle.');return;}
 const task=queue.tasks[taskIndex];validateTask(task);
 const adapter=require(path.join(__dirname,task.adapter));
 const result=batch(task,adapter,start);
 result.sourceCommit=execFileSync('git',['rev-parse','HEAD'],{cwd:root,encoding:'utf8'}).trim();
 const dest=process.env.REPORT_DIR||path.join(root,'pitchlab-worker-results');
 fs.mkdirSync(dest,{recursive:true});
 fs.writeFileSync(path.join(dest,'report.json'),JSON.stringify(result,null,2)+'\n');
 const nextTask=result.next===null?taskIndex+1:taskIndex;
 publish({pending:String(nextTask<queue.tasks.length),task_index:nextTask,cursor:result.next??0,source_commit:result.sourceCommit});
 console.log(JSON.stringify({id:task.id,start:result.start,end:result.end,eligible:result.trials.filter(t=>t.eligible).length,nextTask,cursor:result.next??0}));
}
if(require.main===module)main();
module.exports={batch,validateTask};
