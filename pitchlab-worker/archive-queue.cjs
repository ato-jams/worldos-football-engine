'use strict';
const fs=require('node:fs');
const path=require('node:path');
const {hash,read,publish}=require('./run.cjs');
const fail=m=>{throw new Error(m)};

function validateQueue(queue){
 if(!queue||queue.schema!==1||!Array.isArray(queue.tasks)||!(queue.completedTasks===undefined||Array.isArray(queue.completedTasks)))fail('invalid queue');
 const all=[...(queue.completedTasks??[]),...queue.tasks];
 if(all.some(x=>!x||typeof x.id!=='string')||new Set(all.map(x=>x.id)).size!==all.length)fail('duplicate or invalid active/completed task ids');
}
function archiveTask(queue,id,digest){
 validateQueue(queue);
 if(!/^[-a-z0-9]+$/.test(id)||!/^[0-9a-f]{64}$/.test(digest))fail('invalid archive identity');
 const completed=queue.completedTasks??[],done=completed.find(x=>x.id===id);
 if(done){
  if(hash(done)!==digest)fail('completed task hash mismatch');
  return {queue,changed:false};
 }
 const index=queue.tasks.findIndex(x=>x.id===id);
 if(index<0)fail('completed task not found in active queue');
 const task=queue.tasks[index];
 if(hash(task)!==digest)fail('active task hash mismatch');
 return {queue:{...queue,completedTasks:[...completed,task],tasks:queue.tasks.filter((_,i)=>i!==index)},changed:true};
}
function main(){
 const file=process.env.QUEUE_FILE??path.join(__dirname,'queue.json');
 const result=archiveTask(read(file),process.env.COMPLETED_TASK??'',process.env.COMPLETED_TASK_HASH??'');
 if(result.changed){
  const temp=file+'.tmp-'+process.pid;
  fs.writeFileSync(temp,JSON.stringify(result.queue,null,2)+'\n',{flag:'wx'});
  fs.renameSync(temp,file);
 }
 publish({changed:String(result.changed),pending:String(result.queue.tasks.length>0)});
 console.log(result.changed?'Archived completed task.':'Task already archived; no change.');
}
if(require.main===module){try{main();}catch(e){console.error(e);process.exitCode=1;}}
module.exports={validateQueue,archiveTask};
