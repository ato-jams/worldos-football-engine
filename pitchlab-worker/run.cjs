'use strict';
const fs=require('node:fs');
const path=require('node:path');
const crypto=require('node:crypto');
const os=require('node:os');
const {isDeepStrictEqual}=require('node:util');
const {execFileSync}=require('node:child_process');
const {Worker,isMainThread,parentPort,workerData}=require('node:worker_threads');
const {buildSummary,summaryText}=require('./summary.cjs');
const root=path.resolve(__dirname,'..');
const hash=x=>crypto.createHash('sha256').update(JSON.stringify(x)).digest('hex');
const fail=m=>{throw new Error(m)};
const read=p=>JSON.parse(fs.readFileSync(p,'utf8'));
const profileFor=(task,i)=>({...task.baseline,...task.candidates[i]});
const canonicalProfile=p=>JSON.stringify(Object.keys(p).sort().map(k=>[k,p[k]]));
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
 if(t.matrixShards!==undefined&&(!Number.isInteger(t.matrixShards)||t.matrixShards<1||t.matrixShards>8))fail('matrixShards must be 1–8');
 for(const c of t.candidates){
  if(!c||typeof c!=='object'||Array.isArray(c)||!Object.keys(c).length)fail('empty candidate');
  for(const [k,v] of Object.entries(c)){
   if(!Object.hasOwn(t.baseline,k)||!Number.isFinite(v)||!Number.isFinite(t.baseline[k]))fail('candidate must change an approved finite numeric parameter');
  }
 }
 const profiles=t.candidates.map((_,i)=>canonicalProfile(profileFor(t,i)));
 if(profiles.includes(canonicalProfile(t.baseline)))fail('candidate does not change baseline');
 if(new Set(profiles).size!==profiles.length)fail('duplicate effective candidates');
}
function jsonValue(x){
 if(x===null||typeof x==='string'||typeof x==='boolean')return true;
 if(typeof x==='number')return Number.isFinite(x);
 if(Array.isArray(x))return x.every(jsonValue)&&Object.keys(x).length===x.length;
 if(x&&typeof x==='object'&&Object.getPrototypeOf(x)===Object.prototype)return Object.values(x).every(jsonValue);
 return false;
}
function summarize(rows,cases){
 if(!Array.isArray(rows)||rows.length!==cases.length)fail('measurement row count');
 rows.forEach((a,j)=>{
  if(!a||a.id!==cases[j].id||typeof a.ok!=='boolean'||!Number.isFinite(a.loss)||a.loss<0||!jsonValue(a))fail('invalid measurement: '+cases[j].id);
 });
 const loss=rows.reduce((sum,x)=>sum+x.loss,0)/rows.length;
 if(!Number.isFinite(loss))fail('nonfinite aggregate loss');
 return {ok:rows.every(x=>x.ok),loss,rows};
}
function score(adapter,profile,cases){
 const rows=cases.map(c=>{
  const run=()=>structuredClone(adapter.evaluate(structuredClone(profile),structuredClone(c)));
  const a=run(), b=run();
  if(!isDeepStrictEqual(a,b))fail('non-deterministic result: '+c.id);
  if(!a||typeof a!=='object'||Array.isArray(a)||!jsonValue(a)||(Object.hasOwn(a,'id')&&a.id!==c.id))fail('invalid measurement: '+c.id);
  return {id:c.id,...a};
 });
 return summarize(rows,cases);
}
function prepareBatch(task,adapter,start=0){
 validateTask(task);
 if(!Number.isInteger(start)||start<0||start>=task.candidates.length)fail('invalid cursor');
 const baseTrain=score(adapter,task.baseline,task.training),baseHoldout=score(adapter,task.baseline,task.holdout);
 if(!baseTrain.ok||!baseHoldout.ok)fail('baseline violates hard guards; investigate before optimization');
 return {taskHash:hash(task),start,end:Math.min(start+task.batchSize,task.candidates.length),baseTrain,baseHoldout};
}
function checkPrepared(task,p){
 validateTask(task);
 if(!p||p.taskHash!==hash(task)||!Number.isInteger(p.start)||p.start<0||p.start>=task.candidates.length||p.end!==Math.min(p.start+task.batchSize,task.candidates.length))fail('invalid prepared batch');
 for(const [v,cases] of [[p.baseTrain,task.training],[p.baseHoldout,task.holdout]]){
  if(!v||!isDeepStrictEqual(v,summarize(v.rows,cases))||!v.ok)fail('invalid prepared baseline');
 }
}
function evaluateTrial(task,adapter,index){
 const profile=profileFor(task,index);
 return {index,profile,training:score(adapter,profile,task.training),holdout:score(adapter,profile,task.holdout)};
}
function finishBatch(task,p,raw){
 checkPrepared(task,p);
 if(!Array.isArray(raw)||raw.length!==p.end-p.start)fail('missing or excess trial results');
 const ordered=raw.slice().sort((a,b)=>a.index-b.index);
 const {baseTrain,baseHoldout,start,end}=p;
 const trials=ordered.map((x,j)=>{
  const index=start+j,profile=profileFor(task,index);
  if(x.index!==index||!isDeepStrictEqual(x.profile,profile))fail('duplicate, missing or invalid trial index/profile');
  const training=summarize(x.training.rows,task.training),holdout=summarize(x.holdout.rows,task.holdout);
  if(!isDeepStrictEqual(training,x.training)||!isDeepStrictEqual(holdout,x.holdout))fail('inconsistent trial summary');
  const delta=baseTrain.loss-training.loss,heldDelta=holdout.loss-baseHoldout.loss;
  const individualHoldoutOk=holdout.rows.every((r,j)=>r.loss-baseHoldout.rows[j].loss<=task.maxHoldoutRegression);
  const eligible=training.ok&&holdout.ok&&delta>=task.minImprovement&&individualHoldoutOk&&heldDelta<=task.maxHoldoutRegression;
  return {index,profile,training,holdout,delta,heldDelta,eligible};
 });
 const best=trials.filter(x=>x.eligible).sort((a,b)=>b.delta-a.delta||a.index-b.index)[0]??null;
 return {task:task.id,taskHash:p.taskHash,evidence:task.evidence,baseline:task.baseline,baseTrain,baseHoldout,
  start,end,trials,best,next:end<task.candidates.length?end:null,classification:'candidate comparisons only; not completed development loops'};
}
function indices(start,end){return Array.from({length:end-start},(_,i)=>start+i);}
function batch(task,adapter,start=0){
 const p=prepareBatch(task,adapter,start);
 return finishBatch(task,p,indices(p.start,p.end).map(i=>evaluateTrial(task,adapter,i)));
}
function partition(start,end,n){
 if(!Number.isInteger(n)||n<1||!Number.isInteger(start)||!Number.isInteger(end)||start>=end)fail('invalid partition');
 n=Math.min(n,end-start);
 return Array.from({length:n},(_,i)=>({start:start+Math.floor(i*(end-start)/n),end:start+Math.floor((i+1)*(end-start)/n)}));
}
function workerChunk(task,adapterPath,range,opts){
 return new Promise((resolve,reject)=>{
  const worker=new Worker(__filename,{workerData:{task,adapterPath,range}});
  let result,seen=false,error=null;
  const timer=setTimeout(()=>{error=new Error('worker timeout');worker.terminate();},opts.timeoutMs);
  worker.on('message',x=>{if(seen){error=new Error('duplicate worker message');worker.terminate();}else{seen=true;result=x;}});
  worker.on('error',e=>{error=e;});
  worker.on('exit',code=>{
   clearTimeout(timer);
   if(error||code!==0||!seen)reject(error??new Error('worker exited without valid result: '+code));
   else{
    try{
     if(!Array.isArray(result)||result.length!==range.end-range.start||result.some((x,j)=>x.index!==range.start+j))fail('invalid worker range');
     resolve(result);
    }catch(e){reject(e);}
   }
  });
 });
}
async function evaluateRange(task,adapterPath,range,options={}){
 validateTask(task);
 const adapter=require(adapterPath),count=range.end-range.start;
 if(!Number.isInteger(range.start)||!Number.isInteger(range.end)||range.start<0||range.end>task.candidates.length||count<1)fail('invalid trial range');
 const workers=options.workers??1,timeoutMs=options.timeoutMs??25*60*1000;
 if(!Number.isInteger(workers)||workers<1||workers>8||!Number.isFinite(timeoutMs)||timeoutMs<=0)fail('invalid worker options');
 if(workers===1||count===1)return indices(range.start,range.end).map(i=>evaluateTrial(task,adapter,i));
 const settled=await Promise.allSettled(partition(range.start,range.end,workers).map(r=>workerChunk(task,adapterPath,r,{timeoutMs})));
 const failed=settled.find(x=>x.status==='rejected');
 if(failed)throw failed.reason;
 return settled.flatMap(x=>x.value);
}
function defaultWorkers(count,baseMs,override=process.env.PITCHLAB_WORKERS){
 if(override!==undefined&&override!==''){
  const n=Number(override);
  if(!Number.isInteger(n)||n<1||n>8)fail('PITCHLAB_WORKERS must be 1–8');
  return Math.min(count,n);
 }
 // Starting Node isolates costs more than tiny arithmetic batches.
 return count>=4&&baseMs>=50?Math.min(count,4,os.availableParallelism()):1;
}
async function parallelBatch(task,adapterPath,start=0,options={}){
 validateTask(task);
 const started=performance.now(),p=prepareBatch(task,require(adapterPath),start),baseMs=performance.now()-started;
 const workers=options.workers??defaultWorkers(p.end-p.start,baseMs);
 const raw=await evaluateRange(task,adapterPath,p,{...options,workers});
 return {result:finishBatch(task,p,raw),execution:{workers:Math.min(workers,p.end-p.start),baseMs,wallMs:performance.now()-started}};
}
function sourceCommit(){
 const sha=execFileSync('git',['rev-parse','HEAD'],{cwd:root,encoding:'utf8'}).trim();
 if(!/^[0-9a-f]{40}$/.test(sha))fail('invalid source revision');
 return sha;
}
function getQueue(){
 const queue=read(process.env.QUEUE_FILE??path.join(__dirname,'queue.json'));
 if(queue.schema!==1||!Array.isArray(queue.tasks)||!(queue.completedTasks===undefined||Array.isArray(queue.completedTasks)))fail('invalid queue');
 if(new Set(queue.tasks.map(x=>x.id)).size!==queue.tasks.length)fail('duplicate task ids');
 const completed=queue.completedTasks??[],ids=[...completed,...queue.tasks].map(x=>x&&x.id);
 if(ids.some(x=>typeof x!=='string')||new Set(ids).size!==ids.length)fail('duplicate or invalid active/completed task ids');
 return queue;
}
function selectRequest(queue,taskIndex=0,start=0){
 if(!Number.isInteger(taskIndex)||taskIndex<0||taskIndex>queue.tasks.length)fail('invalid task index');
 return {queue,taskIndex,start,task:queue.tasks[taskIndex]};
}
function request(){return selectRequest(getQueue(),Number(process.env.TASK_INDEX||0),Number(process.env.CURSOR||0));}
function publish(kv){
 const out=process.env.GITHUB_OUTPUT;
 if(out)fs.appendFileSync(out,Object.entries(kv).map(([k,v])=>k+'='+v+'\n').join(''));
}
function saveReport(result,taskIndex,queue,execution){
 result.sourceCommit=sourceCommit();
 const dest=process.env.REPORT_DIR||path.join(root,'pitchlab-worker-results');
 fs.mkdirSync(dest,{recursive:true});
 fs.writeFileSync(path.join(dest,'report.json'),JSON.stringify(result,null,2)+'\n');
 if(execution)fs.writeFileSync(path.join(dest,'execution.json'),JSON.stringify(execution,null,2)+'\n');
 const summary=buildSummary(queue.tasks[taskIndex],result,execution);
 fs.writeFileSync(path.join(dest,'summary.json'),JSON.stringify(summary,null,2)+'\n');
 if(process.env.GITHUB_STEP_SUMMARY)fs.appendFileSync(process.env.GITHUB_STEP_SUMMARY,summaryText(summary));
 console.log('PITCHLAB_SUMMARY '+JSON.stringify(summary));
 const complete=result.next===null;
 publish({pending:String(!complete),task_index:taskIndex,cursor:result.next??0,source_commit:result.sourceCommit,
  archive:String(complete),completed_task:complete?result.task:'',completed_task_hash:complete?result.taskHash:''});
 console.log(JSON.stringify({id:result.task,start:result.start,end:result.end,eligible:result.trials.filter(t=>t.eligible).length,
  taskIndex,cursor:result.next??0,archive:complete,execution}));
}
async function main(){
 const {queue,taskIndex,start,task}=request();
 if(!task){publish({pending:'false'});console.log('No approved work. Idle.');return;}
 const {result,execution}=await parallelBatch(task,path.join(__dirname,task.adapter),start);
 saveReport(result,taskIndex,queue,execution);
}
if(!isMainThread){
 const {task,adapterPath,range}=workerData;
 const adapter=require(adapterPath);
 parentPort.postMessage(indices(range.start,range.end).map(i=>evaluateTrial(task,adapter,i)));
}else if(require.main===module)main().catch(e=>{console.error(e);process.exitCode=1;});
module.exports={batch,validateTask,prepareBatch,checkPrepared,finishBatch,evaluateTrial,evaluateRange,parallelBatch,partition,defaultWorkers,sourceCommit,getQueue,selectRequest,request,publish,saveReport,hash,read};
