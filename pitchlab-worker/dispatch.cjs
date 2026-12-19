'use strict';
const fs=require('node:fs');
const path=require('node:path');
const {isDeepStrictEqual}=require('node:util');
const {validateTask,prepareBatch,checkPrepared,finishBatch,evaluateRange,parallelBatch,partition,sourceCommit,getQueue,request,publish,saveReport,hash,read}=require('./run.cjs');
const fail=m=>{throw new Error(m)};
const adapterPath=t=>path.join(__dirname,t.adapter);
function createPlan(task,adapter,taskIndex,start,source){
 const prepared=prepareBatch(task,adapter,start);
 const ranges=partition(prepared.start,prepared.end,task.matrixShards??1);
 return {schema:1,sourceCommit:source,taskIndex,prepared,ranges};
}
function verifyPlan(plan,queue,source,digest){
 if(!plan||plan.schema!==1||!Number.isInteger(plan.taskIndex)||plan.taskIndex<0||plan.taskIndex>=queue.tasks.length||plan.sourceCommit!==source||!/^[0-9a-f]{64}$/.test(digest)||hash(plan)!==digest)fail('matrix plan identity mismatch');
 const task=queue.tasks[plan.taskIndex];checkPrepared(task,plan.prepared);
 if(!isDeepStrictEqual(plan.ranges,partition(plan.prepared.start,plan.prepared.end,task.matrixShards??1))||plan.ranges.length<2)fail('matrix partition mismatch');
 return task;
}
function aggregate(plan,queue,source,digest,results){
 const task=verifyPlan(plan,queue,source,digest);
 if(!Array.isArray(results)||results.length!==plan.ranges.length)fail('missing or excess shard results');
 const ordered=results.slice().sort((a,b)=>a.shard-b.shard);
 const raw=ordered.flatMap((r,i)=>{
  const expected=plan.ranges[i];
  if(r.shard!==i||r.planHash!==digest||r.sourceCommit!==source||!isDeepStrictEqual(r.range,expected)||!Array.isArray(r.trials)||r.trials.length!==expected.end-expected.start||r.trials.some((x,j)=>x.index!==expected.start+j))fail('shard identity or coverage mismatch');
  return r.trials;
 });
 return finishBatch(task,plan.prepared,raw);
}
async function prepare(){
 const {queue,taskIndex,start,task}=request();
 if(!task){publish({pending:'false',parallel:'false',archive:'false'});console.log('No approved work. Idle.');return;}
 validateTask(task);
 if((task.matrixShards??1)<2||Math.min(task.batchSize,task.candidates.length-start)<2){
  const {result,execution}=await parallelBatch(task,adapterPath(task),start);
  saveReport(result,taskIndex,queue,execution);publish({parallel:'false'});return;
 }
 const plan=createPlan(task,require(adapterPath(task)),taskIndex,start,sourceCommit());
 const dest=process.env.PLAN_FILE??'pitchlab-plan.json';
 fs.writeFileSync(dest,JSON.stringify(plan,null,2)+'\n');
 publish({parallel:'true',plan_hash:hash(plan),source_commit:plan.sourceCommit,shards:JSON.stringify(plan.ranges.map((_,i)=>i))});
 console.log(JSON.stringify({task:task.id,sourceCommit:plan.sourceCommit,planHash:hash(plan),ranges:plan.ranges}));
}
async function shard(){
 const plan=read(process.env.PLAN_FILE??'pitchlab-plan.json'),source=sourceCommit(),digest=process.env.PLAN_HASH??'';
 const task=verifyPlan(plan,getQueue(),source,digest),i=Number(process.env.SHARD_INDEX),range=plan.ranges[i];
 if(!Number.isInteger(i)||!range)fail('invalid shard index');
 const start=performance.now();
 const workers=Math.min(range.end-range.start,4,require('node:os').availableParallelism());
 const trials=await evaluateRange(task,adapterPath(task),range,{workers});
 const result={shard:i,planHash:digest,sourceCommit:source,range,trials};
 const dir=process.env.SHARD_DIR??'pitchlab-shard';
 fs.mkdirSync(dir,{recursive:true});
 fs.writeFileSync(path.join(dir,'shard-'+i+'.json'),JSON.stringify(result,null,2)+'\n');
 console.log(JSON.stringify({shard:i,range,workers,wallMs:performance.now()-start}));
}
function readShards(dir,prefix,count){
 const names=fs.readdirSync(dir).sort(),expected=Array.from({length:count},(_,i)=>prefix?prefix+i:'shard-'+i+'.json').sort();
 if(!isDeepStrictEqual(names,expected))fail('unexpected/missing shard artifact files');
 return Array.from({length:count},(_,i)=>{
  const filename='shard-'+i+'.json';
  if(!prefix)return read(path.join(dir,filename));
  const sub=path.join(dir,prefix+i);
  if(!isDeepStrictEqual(fs.readdirSync(sub),[filename]))fail('unexpected/missing shard file within artifact');
  return read(path.join(sub,filename));
 });
}
function collect(){
 const plan=read(process.env.PLAN_FILE??'pitchlab-plan.json'),source=sourceCommit(),digest=process.env.PLAN_HASH??'',queue=getQueue();
 verifyPlan(plan,queue,source,digest);
 const dir=process.env.SHARD_DIR??'pitchlab-shards',prefix=process.env.SHARD_ARTIFACT_PREFIX??'';
 const results=readShards(dir,prefix,plan.ranges.length);
 saveReport(aggregate(plan,queue,source,digest,results),plan.taskIndex,queue,{mode:'matrix',shards:plan.ranges.length,ranges:plan.ranges});
}
async function main(){
 switch(process.argv[2]){
  case 'prepare':return prepare();
  case 'shard':return shard();
  case 'aggregate':return collect();
  default:fail('unknown dispatch command');
 }
}
if(require.main===module)main().catch(e=>{console.error(e);process.exitCode=1;});
module.exports={createPlan,verifyPlan,aggregate,readShards};
