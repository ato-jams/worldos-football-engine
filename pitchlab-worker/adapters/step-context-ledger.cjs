'use strict';
const crypto=require('node:crypto');
const clone=structuredClone,finite=Number.isFinite,ser=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const digest=x=>crypto.createHash('sha256').update(ser(x)).digest('hex');
const v2=x=>Array.isArray(x)&&x.length===2&&x.every(finite),str=x=>typeof x==='string'&&x.length>0&&x.length<128;
function validEvent(e){return e&&str(e.id)&&Number.isInteger(e.tick)&&v2(e.ballBefore)&&v2(e.ballAfter)&&v2(e.impulse)&&finite(e.mass)&&e.mass>.1&&e.mass<2&&Math.hypot(e.mass*(e.ballAfter[0]-e.ballBefore[0])-e.impulse[0],e.mass*(e.ballAfter[1]-e.ballBefore[1])-e.impulse[1])<1e-9&&Math.hypot(...e.impulse)>.01;}
function validRecovery(r){return r&&r.complete===true&&v2(r.com)&&Array.isArray(r.feet)&&r.feet.length===2&&r.feet.every(f=>f&&str(f.id)&&v2(f.p)&&finite(f.load)&&f.load>=0&&finite(f.z)&&Math.abs(f.z)<=.001)&&Math.abs(r.feet.reduce((s,f)=>s+f.load,0)-1)<1e-9;}
function validUnit(u){return u&&str(u.id)&&['body','collision','recovery','clearance','candidate'].includes(u.phase)&&['pass','reject','unknown'].includes(u.verdict)&&finite(u.cost)&&u.cost===1;}
function canonicalFrame(f){return {...f,events:f.events.slice().sort((a,b)=>a.id.localeCompare(b.id)||ser(a).localeCompare(ser(b))),units:f.units.slice().sort((a,b)=>a.order-b.order||a.id.localeCompare(b.id)),recovery:f.recovery?{...f.recovery,feet:f.recovery.feet.slice().sort((a,b)=>a.id.localeCompare(b.id))}:f.recovery};}
function run(profile,fixture,owner){
 if(!fixture||!Array.isArray(fixture.frames)||!Number.isInteger(profile.resume)||![0,1].includes(profile.resume)||!Number.isInteger(profile.slots)||![0,4,8].includes(profile.slots))return null;
 const seen=new Map(),blocked=new Set(),rows=[];let context=null,checkpoint=null,lastTick=-1,total=0,consumed=0;
 for(const raw of fixture.frames){
  if(!raw||!Number.isInteger(raw.tick)||raw.tick<=lastTick||!str(raw.revision)||!str(raw.goal)||!Number.isInteger(raw.budget)||raw.budget<1||raw.budget>8||!Array.isArray(raw.events)||!Array.isArray(raw.units)||raw.units.length>24)return null;
  lastTick=raw.tick;const f=canonicalFrame(raw),snapshot=digest({revision:f.revision,goal:f.goal,units:f.units});
  const unique=new Map();let evidence='none',conflict=false;
  for(const e of f.events){const s=ser(e);if(unique.has(e.id)&&unique.get(e.id)!==s||seen.has(e.id)&&seen.get(e.id)!==s)conflict=true;unique.set(e.id,s);}
  const fresh=f.events.filter((e,i,a)=>e.tick===f.tick&&!seen.has(e.id)&&!blocked.has(e.id)&&a.findIndex(x=>x.id===e.id)===i);
  const unseenOffTick=f.events.some(e=>e.tick!==f.tick&&!seen.has(e.id));
  const invalid=conflict||unseenOffTick||f.complete!==true||fresh.length>1||fresh.some(e=>!validEvent(e));
  if(invalid){evidence='unknown';for(const e of f.events)if(!seen.has(e.id))blocked.add(e.id);}
  else if(fresh.length===1){const e=fresh[0];seen.set(e.id,ser(e));context={id:digest([e.id,e.tick,f.revision,f.goal,snapshot]),contact:e.id,contactTick:e.tick,revision:f.revision,goal:f.goal,snapshot};checkpoint=null;evidence='accepted';consumed++;}
  else if(context)evidence='accepted';
  const row={tick:f.tick,P08:evidence,P09:'not-entered',P10:'not-entered',context:context?.id??null,cursor:0,guardLedger:[],ledger:[],calls:0,consumed};
  let guardBudget=8;const guard=phase=>{const before=guardBudget;guardBudget--;row.guardLedger.push({phase,cost:1,before,after:guardBudget});};
  guard('event');if(f.events.some(e=>seen.has(e.id)||e.tick!==f.tick))guard('replay');
  if(!context||evidence!=='accepted'||f.tick<=context.contactTick){rows.push(row);continue;}
  guard('recovery');
  if(context.revision!==f.revision||context.goal!==f.goal||context.snapshot!==snapshot){row.P09='unknown-context';checkpoint=null;context=null;rows.push(row);continue;}
  row.P09=validRecovery(f.recovery)?'recovered':f.recovery?.complete===false?'unknown-recovery':'recovery-witness';
  if(row.P09!=='recovered'){checkpoint=null;rows.push(row);continue;}
  if(!f.units.every(validUnit)||new Set(f.units.map(u=>u.id)).size!==f.units.length||f.units.some((u,i)=>u.order!==i)){row.P10='unknown-units';checkpoint=null;rows.push(row);continue;}
  guard('finalize');
  const key=digest([context.id,snapshot,f.units]);
  if(!profile.resume||checkpoint?.key!==key)checkpoint={key,cursor:0,verdicts:[]};
  let budget=f.budget,cursor=checkpoint.cursor;
  while(cursor<f.units.length){
   const u=f.units[cursor];
   if(budget<u.cost)break;
   budget-=u.cost;total+=u.cost;row.calls+=u.cost;row.ledger.push({id:u.id,phase:u.phase,cost:u.cost,before:budget+u.cost,after:budget});
   checkpoint.verdicts.push(u.verdict);cursor++;checkpoint.cursor=cursor;
   if(u.verdict==='reject')break;
  }
  row.cursor=cursor;
  if(checkpoint.verdicts.includes('reject'))row.P10='rejected';
  else if(cursor<f.units.length)row.P10='unknown-budget';
  else if(checkpoint.verdicts.includes('unknown'))row.P10='unknown-capability';
  else row.P10='admitted';
  rows.push(row);
 }
 return {owner,rows,total,consumed};
}
function normalize(x){return x&&{rows:x.rows,total:x.total,consumed:x.consumed};}
function transform(fixture,mirror=false,reverse=false,angle=0,offset=[0,0]){
 const f=clone(fixture),c=Math.cos(angle),s=Math.sin(angle),v=([x,y])=>[c*x-s*(mirror?-y:y),s*x+c*(mirror?-y:y)],p=q=>{const [x,y]=v(q);return[x+offset[0],y+offset[1]]};
 for(const r of f.frames){for(const e of r.events){e.ballBefore=p(e.ballBefore);e.ballAfter=p(e.ballAfter);e.impulse=v(e.impulse);}if(r.recovery){r.recovery.com=p(r.recovery.com);for(const foot of r.recovery.feet){foot.p=p(foot.p);if(mirror)foot.id=foot.id==='L'?'R':foot.id==='R'?'L':foot.id;}}if(reverse){r.events.reverse();r.recovery?.feet?.reverse();}}
 return f;
}
function evaluate(profile,recipe){
 const fixture=Array.isArray(recipe?.frames)?clone(recipe):require('../fixtures/step-context-ledger.cjs').materialize(recipe);
 if(!fixture)return {ok:false,loss:1e6,reason:'invalid-input'};
 const input=ser(fixture),live=run(profile,fixture,'live'),shadow=run(profile,fixture,'shadow'),order=run(profile,transform(fixture,false,true),'order'),mirror=run(profile,transform(fixture,true,true),'mirror'),rigid=run(profile,transform(fixture,false,true,.731,[2.4,-1.7]),'rigid');
 const equal=(a,b)=>ser(normalize(a))===ser(normalize(b));let ok=!!live&&equal(live,shadow)&&equal(live,order)&&equal(live,mirror)&&equal(live,rigid)&&ser(fixture)===input;
 let unresolved=0;
 if(live)for(const r of live.rows){const phases=r.guardLedger.map(x=>x.phase),rank=phases.map(x=>['event','replay','recovery','finalize'].indexOf(x));ok&&=new Set(phases).size===phases.length&&rank.every((x,i)=>i===0||rank[i-1]<x)&&r.guardLedger.every((x,i)=>x.cost===1&&x.before-x.after===1&&(i===0||r.guardLedger[i-1].after===x.before))&&r.calls<=recipe.maxBudget&&r.ledger.every((x,i)=>x.cost===1&&x.before-x.after===1&&(i===0||r.ledger[i-1].after===x.before));if(r.P10==='unknown-budget')unresolved++;}
 const budgetSum=fixture.frames.reduce((s,f)=>s+f.budget,0);
 return {ok,loss:10*unresolved+(live?.total??1e6)/budgetSum,unresolved,calls:live?.total??0,consumed:live?.consumed??0,liveShadowParity:equal(live,shadow),orderParity:equal(live,order),mirrorParity:equal(live,mirror),rigidParity:equal(live,rigid),rows:live?.rows??[]};
}
module.exports={evaluate,run,transform,validEvent,validRecovery};
