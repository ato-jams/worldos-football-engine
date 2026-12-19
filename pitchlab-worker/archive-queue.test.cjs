'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const os=require('node:os');
const path=require('node:path');
const {execFileSync}=require('node:child_process');
const {archiveTask}=require('./archive-queue.cjs');
const {hash,selectRequest}=require('./run.cjs');
const task=id=>({id,evidence:'Artificial queue test',adapter:'adapters/test.cjs',baseline:{x:0},training:[],holdout:[],candidates:[{x:1}],batchSize:1,minImprovement:.1,maxHoldoutRegression:0});

test('completed task moves once, preserving active and completed order',()=>{
 const a=task('done-a'),b=task('done-b'),c=task('pending-c');
 const first=archiveTask({schema:1,completedTasks:[a],tasks:[b,c]},b.id,hash(b));
 assert.equal(first.changed,true);
 assert.deepEqual(first.queue.completedTasks,[a,b]);
 assert.deepEqual(first.queue.tasks,[c]);
 const second=archiveTask(first.queue,b.id,hash(b));
 assert.equal(second.changed,false);assert.strictEqual(second.queue,first.queue);
});

test('archive fails closed on stale hash, unknown task or duplicate identity',()=>{
 const a=task('done-a'),b=task('pending-b');
 assert.throws(()=>archiveTask({schema:1,tasks:[b]},b.id,'0'.repeat(64)),/hash mismatch/);
 assert.throws(()=>archiveTask({schema:1,tasks:[b]},'missing',hash(b)),/not found/);
 assert.throws(()=>archiveTask({schema:1,completedTasks:[a],tasks:[a]},a.id,hash(a)),/duplicate/);
});

test('empty active queue is a successful idle selection and archived retry is no-op',()=>{
 const a=task('done-a'),queue={schema:1,completedTasks:[a],tasks:[]};
 assert.equal(selectRequest(queue,0,0).task,undefined);
 const result=archiveTask(queue,a.id,hash(a));
 assert.equal(result.changed,false);assert.deepEqual(result.queue,queue);
});

test('dispatch CLI exits successfully and publishes no work for tasks=[]',()=>{
 const dir=fs.mkdtempSync(path.join(os.tmpdir(),'pitchlab-empty-'));
 try{
  const queue=path.join(dir,'queue.json'),output=path.join(dir,'output');
  fs.writeFileSync(queue,JSON.stringify({schema:1,completedTasks:[],tasks:[]}));
  const stdout=execFileSync(process.execPath,[path.join(__dirname,'dispatch.cjs'),'prepare'],{
   encoding:'utf8',env:{...process.env,QUEUE_FILE:queue,GITHUB_OUTPUT:output}
  });
  assert.match(stdout,/No approved work\. Idle\./);
  assert.equal(fs.readFileSync(output,'utf8'),'pending=false\nparallel=false\narchive=false\n');
 }finally{fs.rmSync(dir,{recursive:true,force:true});}
});
