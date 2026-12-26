'use strict';
// Same pinned episode kernel, concurrent independent trials; reduction order is unchanged.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),crypto=require('node:crypto'),os=require('node:os');
const {Worker,isMainThread,parentPort}=require('node:worker_threads');
const {pins}=require('./checkpoint.cjs');
function verified(name){
 const s=fs.readFileSync(path.join(__dirname,name),'utf8');
 if(crypto.createHash('sha256').update(s).digest('hex')!==pins[name])throw Error('Engine or learner changed: '+name);
 return s;
}
if(!isMainThread){
 globalThis.window=globalThis;
 for(const n of ['ball.js','runtime.js'])vm.runInThisContext(verified(n),{filename:n});
 const L=globalThis.PitchLabLearning;
 parentPort.on('message',({id,s,w,op})=>{
  try{parentPort.postMessage({id,result:L.episode(s,w,op)})}
  catch(e){parentPort.postMessage({id,error:String(e?.message||e)})}
 });
}else{
 function createParallel(count=Math.min(8,os.availableParallelism())){
  if(!Number.isInteger(count)||count<1||count>8)throw Error('Invalid thread count');
  // The source is pinned, and each exact substitution must occur once.
  let source=verified('worker.js');
  const replacements=[
   ['self.onmessage=({data:m})=>{','self.onmessage=async ({data:m})=>{'],
   ['const batch=(specs,w,op,phase)=>specs.map(s=>{const r=L.episode(s,w,op);progress(phase,r);return r});',
    'const batch=async (specs,w,op,phase)=>{const results=await __batch(specs,w,op);results.forEach(r=>progress(phase,r));return results};'],
   ["const P=batch(cases,plus,base,'探索'),M=batch(cases,minus,base,'探索');","const [P,M]=await Promise.all([batch(cases,plus,base,'探索'),batch(cases,minus,base,'探索')]);"],
   ["summary(batch(cases,w,null,'候補確認'))","summary(await batch(cases,w,null,'候補確認'))"],
   ["const base=summary(batch(hold,null,null,'従来CPU')),learned=summary(batch(hold,model.weights,null,'学習候補'));",
    "const [br,lr]=await Promise.all([batch(hold,null,null,'従来CPU'),batch(hold,model.weights,null,'学習候補')]);const base=summary(br),learned=summary(lr);"]
  ];
  for(const [a,b] of replacements){if(source.split(a).length!==2)throw Error('Parallel adapter mismatch');source=source.replace(a,b)}
  const checked={'ball.js':verified('ball.js'),'runtime.js':verified('runtime.js')};
  let seq=0,fatal=null,closed=false;
  const queue=[],slots=[];
  function fail(e){if(fatal)return;fatal=e;for(const task of queue.splice(0))task.reject(e);
   for(const slot of slots)if(slot.task){slot.task.reject(e);slot.task=null}}
  function dispatch(){if(fatal||closed)return;for(const slot of slots){
   if(slot.task||!queue.length)continue;const task=queue.shift();slot.task=task;
   try{slot.worker.postMessage({id:task.id,...task.args})}catch(e){fail(e);break}
  }}
  function submit(s,w,op){return new Promise((resolve,reject)=>{
   if(fatal||closed){reject(fatal||Error('Pool closed'));return}
   queue.push({id:++seq,args:{s,w,op},resolve,reject});dispatch()
  })}
  const messages=[],ctx=vm.createContext({console,__batch:(specs,w,op)=>Promise.all(specs.map(s=>submit(s,w,op)))});
  ctx.self=ctx;ctx.postMessage=m=>{if(m.type!=='progress')messages.push(m)};
  ctx.importScripts=(...xs)=>{for(const x of xs){const name=x==='/duel/free-engine.js'?'ball.js':x==='./runtime.js'?'runtime.js':null;if(!name)throw Error('Unexpected import');vm.runInContext(checked[name],ctx,{filename:name})}};
  vm.runInContext(source,ctx,{filename:'worker.js'});
  for(let i=0;i<count;i++){
   const worker=new Worker(__filename),slot={worker,task:null};slots.push(slot);
   worker.on('message',m=>{const t=slot.task;if(!t||m.id!==t.id){fail(Error('Unexpected worker response'));return}
    if(m.error){fail(Error(m.error));return}slot.task=null;t.resolve(m.result);dispatch()});
   worker.on('error',fail);worker.on('exit',code=>{if(!closed)fail(Error('Worker exited: '+code))});
  }
  return {ctx,messages,L:ctx.PitchLabLearning,count,async close(){closed=true;fail(Error('Pool closed'));await Promise.all(slots.map(s=>s.worker.terminate()))}};
 }
 module.exports={createParallel};
}
