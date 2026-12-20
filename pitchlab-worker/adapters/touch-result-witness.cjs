'use strict';
const clone=structuredClone,finite=Number.isFinite;
const v2=x=>Array.isArray(x)&&x.length===2&&x.every(finite);
const text=x=>typeof x==='string'&&x.length>0&&x.length<128;
const ser=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const freeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))freeze(v);Object.freeze(x);}return x;};
const norm=x=>v2(x)?Math.hypot(...x):Infinity;

function validProfile(p){return p&&[0,1].includes(p.copy)&&[0,1].includes(p.freeze)&&[0,1].includes(p.bind)&&[0,1].includes(p.strict);}
function validEvent(e){
 if(!e||!text(e.id)||!Number.isInteger(e.index)||e.index<0||!Number.isInteger(e.tick)||e.tick<0||!finite(e.t)||e.t<0||e.t>1||!['internal','external'].includes(e.source)||!['L','R'].includes(e.leg)||!text(e.planToken)||!finite(e.mass)||e.mass<=0||![e.ballBefore,e.ballAfter,e.endBall,e.shoe,e.recoil,e.normal,e.impulse].every(v2))return false;
 if(Math.abs(norm(e.normal)-1)>1e-9)return false;
 const dv=[e.mass*(e.ballAfter[0]-e.ballBefore[0]),e.mass*(e.ballAfter[1]-e.ballBefore[1])];
 return Math.hypot(dv[0]-e.impulse[0],dv[1]-e.impulse[1])<1e-9;
}
function empty(reason){return {recorded:false,impulseSuccess:false,planOwned:false,reason,eventId:null,eventIndex:null,ownershipKey:null,witness:null};}
function capture(profile,raw,ledger){
 if(!validProfile(profile)||!raw||!Array.isArray(raw.events)||!raw.plan||!text(raw.actualEventId)||!Number.isInteger(raw.actualEventIndex))return freeze(empty('invalid-input'));
 if(profile.strict&&(!(ledger instanceof Set)||[...ledger].some(x=>!text(x))))return freeze(empty('invalid-context'));
 let e;
 if(profile.bind){
  if(raw.actualEventIndex<0||raw.actualEventIndex>=raw.events.length||raw.events.some((x,i)=>!x||x.index!==i||!text(x.id))||new Set(raw.events.map(x=>x.id)).size!==raw.events.length)return freeze(empty('event-identity'));
  e=raw.events[raw.actualEventIndex];
  if(!e||e.id!==raw.actualEventId||e.index!==raw.actualEventIndex||raw.events.filter(x=>x?.id===raw.actualEventId).length!==1)return freeze(empty('event-identity'));
 }else e=raw.events.find(x=>x?.id===raw.actualEventId)??raw.events[raw.actualEventIndex];
 if(!e)return freeze(empty('event-missing'));
 if(ledger instanceof Set&&ledger.has(e.id))return freeze(empty('event-quarantined'));
 if(ledger instanceof Set)ledger.add(e.id);
 if(profile.strict&&(!text(raw.plan.token)||!['L','R'].includes(raw.plan.expectedLeg)||typeof raw.plan.consumed!=='boolean'||!Array.isArray(raw.consumedEventIds)||raw.consumedEventIds.some(x=>!text(x))||new Set(raw.consumedEventIds).size!==raw.consumedEventIds.length))return freeze(empty('invalid-context'));
 if(profile.strict&&!validEvent(e))return freeze(empty('invalid-witness'));
 const J=norm(e.impulse),impulseSuccess=finite(J)&&J>1e-8;
 const consumed=raw.consumedEventIds?.includes?.(e.id)===true;
 const eligible=e.source==='internal'&&impulseSuccess&&e.leg===raw.plan.expectedLeg&&e.planToken===raw.plan.token&&raw.plan.consumed!==true&&!consumed;
 const planOwned=profile.strict?eligible:impulseSuccess;
 const witness={tick:e.tick,t:e.t,leg:e.leg,source:e.source,planToken:e.planToken,ballBefore:e.ballBefore,ballAfter:e.ballAfter,endBall:e.endBall,shoe:e.shoe,recoil:e.recoil,normal:e.normal,impulse:e.impulse};
 const out={recorded:true,impulseSuccess,planOwned,reason:planOwned?'owned':!impulseSuccess?'zero-impulse':e.source==='external'?'external':e.leg!==raw.plan.expectedLeg?'other-leg':e.planToken!==raw.plan.token?'plan-token':consumed||raw.plan.consumed===true?'already-consumed':'not-owned',eventId:e.id,eventIndex:e.index,ownershipKey:planOwned?raw.plan.token+':'+e.id+':'+e.index:null,witness:profile.copy?clone(witness):witness};
 return profile.freeze?freeze(out):out;
}
function mutate(raw){
 const e=raw.events?.[raw.actualEventIndex];
 if(e){for(const k of ['ballBefore','ballAfter','endBall','shoe','recoil','normal','impulse'])if(Array.isArray(e[k]))e[k][0]+=123;e.t=.9375;e.leg=e.leg==='L'?'R':'L';e.planToken='delayed';}
 if(raw.plan){raw.plan.token='delayed';raw.plan.consumed=true;}
 if(Array.isArray(raw.events))raw.events.reverse();
}
function semantic(r){
 const w=r?.witness;
 return {recorded:r?.recorded??false,impulseSuccess:r?.impulseSuccess??false,planOwned:r?.planOwned??false,reason:r?.reason??'none',eventId:r?.eventId??null,eventIndex:r?.eventIndex??null,ownershipKey:r?.ownershipKey?'<owned>':null,t:w?.t??null,source:w?.source??null,leg:w?.leg??null,J:v2(w?.impulse)?+norm(w.impulse).toFixed(12):null,delta:v2(w?.ballBefore)&&v2(w?.ballAfter)?+norm([w.ballAfter[0]-w.ballBefore[0],w.ballAfter[1]-w.ballBefore[1]]).toFixed(12):null};
}
function transform(raw,{mirror=false,angle=0,offset=[0,0],reverse=false}={}){
 const x=clone(raw),c=Math.cos(angle),s=Math.sin(angle),vec=q=>v2(q)?[c*q[0]-s*(mirror?-q[1]:q[1]),s*q[0]+c*(mirror?-q[1]:q[1])]:q,pos=q=>{const z=vec(q);return v2(z)?[z[0]+offset[0],z[1]+offset[1]]:z;},leg=z=>mirror?(z==='L'?'R':z==='R'?'L':z):z;
 for(const e of x.events??[])if(e&&typeof e==='object'){for(const k of ['endBall','shoe'])e[k]=pos(e[k]);for(const k of ['ballBefore','ballAfter','recoil','normal','impulse'])e[k]=vec(e[k]);e.leg=leg(e.leg);}
 x.plan.expectedLeg=leg(x.plan.expectedLeg);
 if(reverse&&Array.isArray(x.events)){
  const matched=x.events[x.actualEventIndex]?.id===x.actualEventId;
  x.events.reverse();x.events.forEach((e,i)=>{if(e)e.index=i;});
  x.actualEventIndex=matched?x.events.findIndex(e=>e?.id===x.actualEventId):x.events.findIndex(e=>e?.id!==x.actualEventId);
 }
 return x;
}
function evaluate(profile,recipe){
 const raw=Array.isArray(recipe?.events)?clone(recipe):require('../fixtures/touch-result-witness.cjs').materialize(recipe);
 if(!raw)return {ok:false,loss:1e6,reason:'invalid-input'};
 if(!Number.isInteger(recipe?.maxViews)||recipe.maxViews<0)return {ok:true,loss:1e3,violations:1,parity:false,views:0,actualCalls:0,withinBudget:false,stable:true,frozen:true,contract:false,recorded:false,impulseSuccess:false,planOwned:false,reason:'unknown-capability'};
 const original=ser(raw),allViews=[raw,transform(raw,{reverse:true}),transform(raw,{mirror:true,reverse:true}),transform(raw,{angle:.731,offset:[2.4,-1.7],reverse:true})],limit=recipe.maxViews,views=allViews.slice(0,Math.min(limit,allViews.length));
 const rows=[];let violations=0;
 for(const view of views){
  const input=clone(view),result=capture(profile,input,new Set()),before=ser(result),expect=view.expect;
  mutate(input);const stable=ser(result)===before;
  let mutationBlocked=false;try{if(result.witness)result.witness.t=-1;}catch{mutationBlocked=true;}
  mutationBlocked ||= result.witness===null||result.witness.t!==-1;
  const sem=semantic(result),contract=sem.recorded===expect.recorded&&sem.impulseSuccess===expect.impulseSuccess&&sem.planOwned===expect.planOwned;
  const frozen=result.witness===null||Object.isFrozen(result)&&Object.isFrozen(result.witness)&&Object.values(result.witness).filter(Array.isArray).every(Object.isFrozen);
  violations+=Number(!stable)+Number(!contract)+Number(!frozen)+Number(!mutationBlocked);
  rows.push({sem,stable,contract,frozen,mutationBlocked});
 }
 const invariant=x=>({...x,leg:x.leg?'<contact>':null,eventIndex:x.eventIndex===null?null:'<actual>'});
 const parity=rows.length>0&&rows.every(x=>ser(invariant(x.sem))===ser(invariant(rows[0].sem))),withinBudget=limit>=allViews.length;
 if(!withinBudget)return {ok:true,loss:100+(allViews.length-views.length),violations:allViews.length-views.length,parity:false,views:views.length,actualCalls:views.length,withinBudget:false,stable:rows.every(x=>x.stable),frozen:rows.every(x=>x.frozen),contract:false,recorded:false,impulseSuccess:false,planOwned:false,reason:'unknown-budget'};
 const loss=violations/rows.length+Number(!parity);
 return {ok:ser(raw)===original,loss,violations,parity,views:views.length,actualCalls:views.length,withinBudget,stable:rows.every(x=>x.stable),frozen:rows.every(x=>x.frozen),contract:rows.every(x=>x.contract),recorded:rows[0].sem.recorded,impulseSuccess:rows[0].sem.impulseSuccess,planOwned:rows[0].sem.planOwned,reason:rows[0].sem.reason};
}
module.exports={capture,evaluate,transform,validEvent,semantic,freeze};
