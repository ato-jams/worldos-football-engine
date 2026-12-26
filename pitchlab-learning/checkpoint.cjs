'use strict';
// Private unattended runner; uses the exact browser worker and physical engine.
// No network, AI API, browser, UI, or credentials.
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm'),crypto=require('node:crypto');
const assets=__dirname;
const pins={
 'ball.js':'44df6a5530b7aa8d2aee86d1194563023e7a525788d6c493b6d25327b0e31d18',
 'runtime.js':'b975c164b0d162b3e5c4e9b8a65b8b4f95be37672ca8050162617496d79284ec',
 'worker.js':'436cd0d0f1b758f12ee0f6333fcad31389b4c6f8d2f7b0293ceadcf12df393f7'
};
function load(){
 const checked={};
 for(const [name,hash] of Object.entries(pins)){
  const s=fs.readFileSync(path.join(assets,name),'utf8');
  if(crypto.createHash('sha256').update(s).digest('hex')!==hash)throw Error('Engine or learner changed: '+name);
  checked[name]=s;
 }
 const messages=[],ctx=vm.createContext({console});
 ctx.self=ctx;ctx.postMessage=m=>{if(m.type!=='progress')messages.push(m)};
 ctx.importScripts=(...xs)=>{for(const x of xs){const name=x==='/duel/free-engine.js'?'ball.js':x==='./runtime.js'?'runtime.js':null;if(!name)throw Error('Unexpected import');vm.runInContext(checked[name],ctx,{filename:name})}};
 vm.runInContext(checked['worker.js'],ctx,{filename:'worker.js'});
 return {ctx,messages,L:ctx.PitchLabLearning};
}
async function train(file,{init=false,pairs=1,driver=null}={}){
 if(![1,2,3].includes(pairs))throw Error('Only 1–3 pairs per generation');
 file=path.resolve(file);fs.mkdirSync(path.dirname(file),{recursive:true});
 const lock=file+'.lock',fd=fs.openSync(lock,'wx',0o600),tmp=file+'.tmp-'+process.pid;
 try{
  const {ctx,messages,L}=driver||load();
  messages.length=0;
  let model;
  if(fs.existsSync(file)){
   if(init)throw Error('Refusing to initialize over an existing checkpoint');
   if(fs.statSync(file).size>200000)throw Error('Checkpoint too large');
   model=JSON.parse(fs.readFileSync(file,'utf8'));
  }else if(init)model=L.initial();
  else throw Error('Missing checkpoint; explicit --init required');
  if(!L.valid(model))throw Error('Invalid checkpoint or engine fingerprint');
  const started=Date.now();
  await ctx.onmessage({data:{type:'train',model,generations:1,pairs}});
  const ck=messages.filter(m=>m.type==='checkpoint'),last=messages.at(-1);
  if(ck.length!==1||last?.type!=='done')throw Error(last?.message||'Generation incomplete; not saved');
  const next=ck[0].model;
  if(!L.valid(next)||next.generation!==model.generation+1||next.totalEpisodes!==model.totalEpisodes+8*pairs+4||
   next.last?.guard!==true||!Number.isFinite(next.last.reward)||next.last.episodes!==4)throw Error('Checkpoint validation failed');
  const out=fs.openSync(tmp,'wx',0o600);
  try{fs.writeFileSync(out,JSON.stringify(next)+'\n');fs.fsyncSync(out)}finally{fs.closeSync(out)}
  fs.renameSync(tmp,file);
  return {generation:next.generation,episodes:next.totalEpisodes,guard:next.last.guard,reward:next.last.reward,elapsedMs:Date.now()-started,fingerprint:next.fingerprint};
 }finally{fs.rmSync(tmp,{force:true});fs.closeSync(fd);fs.unlinkSync(lock)}
}
if(require.main===module){
 const args=process.argv.slice(2),file=args.shift();
 if(!file||args.some(a=>a!=='--init'&&!/^--pairs=[123]$/.test(a)))throw Error('Usage: node checkpoint.cjs /private/checkpoint.json [--init] [--pairs=1]');
 train(file,{init:args.includes('--init'),pairs:Number(args.find(a=>a.startsWith('--pairs='))?.slice(8)||1)}).then(r=>console.log(JSON.stringify(r))).catch(e=>{console.error(e);process.exitCode=1});
}
module.exports={train,load,pins};
