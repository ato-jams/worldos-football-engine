'use strict';
const crypto=require('node:crypto');
const clone=structuredClone,finite=Number.isFinite;
const ser=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const digest=x=>crypto.createHash('sha256').update(ser(x)).digest('hex');
const v2=x=>Array.isArray(x)&&x.length===2&&x.every(finite);
const str=x=>typeof x==='string'&&x.length>0&&x.length<128;

function validEvent(e){return e&&str(e.id)&&Number.isInteger(e.tick)&&v2(e.ballBefore)&&v2(e.ballAfter)&&v2(e.impulse)&&finite(e.mass)&&e.mass>.1&&e.mass<2&&Math.hypot(e.mass*(e.ballAfter[0]-e.ballBefore[0])-e.impulse[0],e.mass*(e.ballAfter[1]-e.ballBefore[1])-e.impulse[1])<1e-9&&Math.hypot(...e.impulse)>.01;}
function validRecovery(r){return r&&r.complete===true&&v2(r.com)&&Array.isArray(r.feet)&&r.feet.length===2&&r.feet.every(f=>f&&str(f.id)&&v2(f.p)&&finite(f.load)&&f.load>=0&&finite(f.z)&&Math.abs(f.z)<=.001)&&new Set(r.feet.map(f=>f.id)).size===2&&Math.abs(r.feet.reduce((s,f)=>s+f.load,0)-1)<1e-9;}
function validUnit(u){return u&&str(u.id)&&['body','collision','recovery','clearance','candidate'].includes(u.phase)&&['pass','reject','unknown'].includes(u.verdict)&&finite(u.cost)&&u.cost===1;}
function canonicalFrame(raw){
 const events=Array.isArray(raw.events)?raw.events.slice().sort((a,b)=>String(a?.id??'').localeCompare(String(b?.id??''))||ser(a).localeCompare(ser(b))):[];
 const units=Array.isArray(raw.units)?raw.units.slice().sort((a,b)=>(Number(a?.order)-Number(b?.order))||String(a?.id??'').localeCompare(String(b?.id??''))):[];
 const recovery=raw.recovery&&typeof raw.recovery==='object'?{...raw.recovery,feet:Array.isArray(raw.recovery.feet)?raw.recovery.feet.slice().sort((a,b)=>String(a?.id??'').localeCompare(String(b?.id??''))):raw.recovery.feet}:raw.recovery;
 return {...raw,events,units,recovery};
}
function validProfile(p){return p&&Number.isInteger(p.resume)&&[0,1].includes(p.resume)&&Number.isInteger(p.slots)&&[0,4,8,16,24].includes(p.slots);}
function run(profile,fixture,owner){
 if(!validProfile(profile)||!fixture||!Array.isArray(fixture.frames)||!str(owner))return null;
 const seen=new Map(),blocked=new Set(),rows=[];
 let context=null,checkpoint=null,pendingFinalize=null,terminal=null,lastTick=-1,total=0,consumed=0;
 for(const raw of fixture.frames){
  if(!raw||!Number.isInteger(raw.tick)||raw.tick<=lastTick||!str(raw.revision)||!str(raw.goal)||!Number.isInteger(raw.budget)||raw.budget<1||raw.budget>8||!Number.isInteger(raw.guardBudget)||raw.guardBudget<1||raw.guardBudget>4||!Array.isArray(raw.events)||!Array.isArray(raw.units)||raw.units.length>24)return null;
  lastTick=raw.tick;const f=canonicalFrame(raw),schema=digest({revision:f.revision,goal:f.goal,units:f.units});
  const row={tick:f.tick,ownership:owner,P08:'none',P09:'not-entered',P10:'not-entered',context:context?.id??null,cursor:0,guardLedger:[],ledger:[],calls:0,consumed};
  let guardBudget=f.guardBudget;
  const guard=phase=>{if(guardBudget<1)return false;const before=guardBudget;guardBudget--;row.guardLedger.push({phase,cost:1,before,after:guardBudget});return true;};
  if(!guard('event')){row.P08='unknown-guard-budget';for(const e of f.events)if(str(e?.id))blocked.add(e.id);context=null;checkpoint=null;pendingFinalize=null;terminal=null;row.context=null;rows.push(row);continue;}
  const hasReplay=f.events.some(e=>str(e?.id)&&(seen.has(e.id)||blocked.has(e.id)||e.tick!==f.tick));
  if(hasReplay&&!guard('replay')){row.P08='unknown-guard-budget';for(const e of f.events)if(str(e?.id))blocked.add(e.id);context=null;checkpoint=null;pendingFinalize=null;terminal=null;row.context=null;rows.push(row);continue;}
  const unique=new Map();let conflict=false;
  for(const e of f.events){const s=ser(e);if(str(e?.id)&&(unique.has(e.id)&&unique.get(e.id)!==s||seen.has(e.id)&&seen.get(e.id)!==s))conflict=true;if(str(e?.id))unique.set(e.id,s);else conflict=true;}
  const fresh=f.events.filter((e,i,a)=>e?.tick===f.tick&&str(e?.id)&&!seen.has(e.id)&&!blocked.has(e.id)&&a.findIndex(x=>x?.id===e.id)===i);
  const unseenOffTick=f.events.some(e=>e?.tick!==f.tick&&str(e?.id)&&!seen.has(e.id));
  const invalid=conflict||unseenOffTick||f.complete!==true||fresh.length>1||fresh.some(e=>!validEvent(e));
  if(invalid){row.P08='unknown';for(const e of f.events)if(str(e?.id)&&!seen.has(e.id))blocked.add(e.id);context=null;checkpoint=null;pendingFinalize=null;terminal=null;row.context=null;}
  else if(fresh.length===1){const e=fresh[0];seen.set(e.id,ser(e));context={id:digest([owner,e.id,e.tick,f.revision,f.goal,schema]),owner,contact:e.id,contactTick:e.tick,revision:f.revision,goal:f.goal,schema};checkpoint=null;pendingFinalize=null;terminal=null;row.P08='accepted';row.context=context.id;consumed++;row.consumed=consumed;}
  else if(context)row.P08='accepted';
  if(!context||row.P08!=='accepted'||f.tick<=context.contactTick){rows.push(row);continue;}
  if(!guard('recovery')){row.P09='unknown-guard-budget';rows.push(row);continue;}
  if(context.owner!==owner||context.revision!==f.revision||context.goal!==f.goal||context.schema!==schema){row.P09='unknown-context';checkpoint=null;pendingFinalize=null;terminal=null;context=null;rows.push(row);continue;}
  row.P09=validRecovery(f.recovery)?'recovered':f.recovery?.complete===false?'unknown-recovery':'recovery-witness';
  if(row.P09!=='recovered'){checkpoint=null;pendingFinalize=null;rows.push(row);continue;}
  if(!f.units.every(validUnit)||new Set(f.units.map(u=>u.id)).size!==f.units.length||f.units.some((u,i)=>u.order!==i)){row.P10='unknown-units';checkpoint=null;pendingFinalize=null;rows.push(row);continue;}
  const key=digest([context.id,f.recovery,f.units]);
  if(terminal?.key===key){row.P10=terminal.outcome;row.cursor=terminal.cursor;rows.push(row);continue;}
  if(pendingFinalize?.key===key){row.cursor=pendingFinalize.cursor;if(guard('finalize')){terminal=pendingFinalize;pendingFinalize=null;row.P10=terminal.outcome;}else row.P10='unknown-guard-budget';rows.push(row);continue;}
  const canResume=profile.resume===1&&f.units.length<=profile.slots;
  if(!canResume||checkpoint?.key!==key)checkpoint={key,cursor:0,verdicts:[]};
  let budget=f.budget,cursor=checkpoint.cursor;
  while(cursor<f.units.length){
   const u=f.units[cursor];if(budget<u.cost)break;
   const before=budget;budget-=u.cost;total+=u.cost;row.calls+=u.cost;row.ledger.push({id:u.id,phase:u.phase,cost:u.cost,before,after:budget});
   checkpoint.verdicts.push(u.verdict);cursor++;checkpoint.cursor=cursor;if(u.verdict==='reject')break;
  }
  row.cursor=cursor;let outcome=null;
  if(checkpoint.verdicts.includes('reject'))outcome='rejected';
  else if(cursor<f.units.length)row.P10='unknown-budget';
  else outcome=checkpoint.verdicts.includes('unknown')?'unknown-capability':'admitted';
  if(outcome){pendingFinalize={key,outcome,cursor};if(guard('finalize')){terminal=pendingFinalize;pendingFinalize=null;row.P10=outcome;}else row.P10='unknown-guard-budget';}
  rows.push(row);
 }
 return {owner,rows,total,consumed,state:{context,checkpoint,terminal}};
}
function normalize(x){return x&&{rows:x.rows.map(({ownership,...r})=>r),total:x.total,consumed:x.consumed};}
function transform(fixture,mirror=false,reverse=false,angle=0,offset=[0,0]){
 const f=clone(fixture),c=Math.cos(angle),s=Math.sin(angle),v=q=>v2(q)?[c*q[0]-s*(mirror?-q[1]:q[1]),s*q[0]+c*(mirror?-q[1]:q[1])]:q,p=q=>{const w=v(q);return v2(w)?[w[0]+offset[0],w[1]+offset[1]]:w;};
 for(const r of f.frames){if(Array.isArray(r.events))for(const e of r.events)if(e&&typeof e==='object'){e.ballBefore=p(e.ballBefore);e.ballAfter=p(e.ballAfter);e.impulse=v(e.impulse);}if(r.recovery&&typeof r.recovery==='object'){r.recovery.com=p(r.recovery.com);if(Array.isArray(r.recovery.feet))for(const foot of r.recovery.feet)if(foot&&typeof foot==='object'){foot.p=p(foot.p);if(mirror)foot.id=foot.id==='L'?'R':foot.id==='R'?'L':foot.id;}}if(reverse){r.events?.reverse();r.recovery?.feet?.reverse();r.units?.reverse();}}
 return f;
}
function evaluate(profile,recipe){
 const fixture=Array.isArray(recipe?.frames)?clone(recipe):require('../fixtures/step-context-ledger.cjs').materialize(recipe);
 if(!fixture)return {ok:false,loss:1e6,reason:'invalid-input'};
 const input=ser(fixture),live=run(profile,fixture,'live'),shadow=run(profile,fixture,'shadow'),order=run(profile,transform(fixture,false,true),'order'),mirror=run(profile,transform(fixture,true,true),'mirror'),rigid=run(profile,transform(fixture,false,true,.731,[2.4,-1.7]),'rigid');
 const comparable=x=>x&&{...normalize(x),rows:normalize(x).rows.map(r=>({...r,context:r.context?'<owned>':null}))};
 const equal=(a,b)=>ser(comparable(a))===ser(comparable(b));let ok=!!live&&equal(live,shadow)&&equal(live,order)&&equal(live,mirror)&&equal(live,rigid)&&ser(fixture)===input,unresolved=0;
 const limit=recipe.maxBudget;
 if(live)for(const r of live.rows){const phases=r.guardLedger.map(x=>x.phase),rank=phases.map(x=>['event','replay','recovery','finalize'].indexOf(x));ok&&=new Set(phases).size===phases.length&&rank.every((x,i)=>i===0||rank[i-1]<x)&&r.guardLedger.every((x,i)=>x.cost===1&&x.before-x.after===1&&(i===0||r.guardLedger[i-1].after===x.before))&&r.calls<=limit&&r.ledger.every((x,i)=>x.cost===1&&x.before-x.after===1&&(i===0||r.ledger[i-1].after===x.before));if(r.P10==='unknown-budget'||[r.P08,r.P09,r.P10].includes('unknown-guard-budget'))unresolved++;}
 const budgetSum=fixture.frames.reduce((s,f)=>s+f.budget,0);
 return {ok,loss:10*unresolved+(live?.total??1e6)/budgetSum,unresolved,calls:live?.total??0,consumed:live?.consumed??0,liveShadowParity:equal(live,shadow),orderParity:equal(live,order),mirrorParity:equal(live,mirror),rigidParity:equal(live,rigid),rows:live?.rows??[]};
}
module.exports={evaluate,run,transform,validEvent,validRecovery};
