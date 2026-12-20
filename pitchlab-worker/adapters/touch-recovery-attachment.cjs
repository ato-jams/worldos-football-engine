'use strict';
const clone=structuredClone;
const finiteVector=x=>Array.isArray(x)&&x.length===2&&x.every(Number.isFinite);
const positiveImpulse=x=>finiteVector(x)&&Math.hypot(...x)>1e-12;
const deepFreeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))deepFreeze(v);Object.freeze(x);}return x;};
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
function validProfile(p){return p&&[0,1].includes(p.bind)&&[0,1].includes(p.consume)&&[0,1].includes(p.phase)&&[0,1].includes(p.detach);}
function scenario(recipe,view){
 const leg=(recipe.seed+view)%2?'L':'R',token='plan-'+recipe.id,eventId='event-'+recipe.id;
 const plan={token,leg,objectId:'object-'+recipe.id,hit:true};
 const event={id:eventId,index:0,leg,J:[.11+(recipe.seed%7)*.001,.02],planToken:token};
 const result={kind:'impulse',contact:true,planOwned:true,eventId,eventIndex:0,leg,impulse:event.J.slice()};
 const privatePayload={plan,event,token,objectId:plan.objectId,consumed:false,phase:'touch-core'};
 const mode=['proxy','mesh','owner-swap','delayed','exception','no-contact','zero-impulse','external-override','event-id-swap','event-index-swap'][view];
 const state={mode,plan,event,result,privatePayload};
 if(mode==='owner-swap')state.plan={...plan};
 if(mode==='delayed')privatePayload.phase='kinematics-commit';
 if(mode==='no-contact')Object.assign(result,{kind:'none',contact:false,planOwned:false,impulse:[0,0]});
 if(mode==='zero-impulse')result.impulse=[0,0];
 if(mode==='external-override')Object.assign(result,{kind:'external-override',contact:false,planOwned:false,impulse:[0,0]});
 if(mode==='event-id-swap')result.eventId+='-replacement';
 if(mode==='event-index-swap')result.eventIndex++;
 return state;
}
function attach(profile,s,callback){
 const p=s.privatePayload,r=s.result;
 if(!profile.consume&&p.consumed)return {status:'duplicate',callbacks:0};
 if(profile.consume){if(p.consumed)return {status:'quarantined',callbacks:0};p.consumed=true;}
 const bound=!profile.bind||(r.kind==='impulse'&&r.contact&&r.planOwned&&
  s.plan===p.plan&&s.plan.token===p.token&&s.plan.objectId===p.objectId&&s.event===p.event&&
  r.eventId===s.event.id&&r.eventIndex===s.event.index&&r.leg===s.event.leg&&
  positiveImpulse(r.impulse)&&stable(r.impulse)===stable(s.event.J));
 if(!bound)return {status:'ownership-rejected',callbacks:0};
 const phaseOk=!profile.phase||p.phase==='touch-core';
 if(!phaseOk)return {status:'phase-rejected',callbacks:0};
 try{
  callback();
  const record={status:'attached',callbacks:1,eventId:r.eventId,eventIndex:r.eventIndex,leg:r.leg,impulse:r.impulse.slice(),phase:['touch-core','recovery-attach','kinematics-commit','finish']};
  return profile.detach?deepFreeze(clone(record)):record;
 }catch{
  const record={status:'unknown-attachment',callbacks:1,eventId:r.eventId};
  return profile.detach?deepFreeze(clone(record)):record;
 }
}
function evaluate(profile,recipe){
 if(!validProfile(profile)||!recipe||!Number.isInteger(recipe.seed)||typeof recipe.id!=='string')return {ok:false,loss:1e6,reason:'invalid-input'};
 if(!Number.isInteger(recipe.maxViews)||recipe.maxViews<10)return {ok:true,loss:210,reason:'unknown-budget',views:0,violations:10,attachCount:0,callbackCount:0,privateLeak:false,detached:false,phaseExact:false};
 const original=stable(recipe),rows=[];let violations=0,attachCount=0,callbackCount=0;
 for(let view=0;view<10;view++){
  const s=scenario(recipe,view),before=stable(s.result),liveEvent=s.event,livePlan=s.plan,mode=s.mode;
  let calls=0;
  const first=attach(profile,s,()=>{calls++;if(mode==='exception')throw Error('synthetic');});
  const second=attach(profile,s,()=>{calls++;});
  callbackCount+=calls;
  if(first.status==='attached')attachCount++;
  const expected=mode==='proxy'||mode==='mesh'?'attached':mode==='exception'?'unknown-attachment':mode==='delayed'?'phase-rejected':'ownership-rejected';
  if(first.status!==expected)violations++;
  if(second.status!=='quarantined')violations++;
  if(stable(s.result)!==before)violations++;
  if(first.event===liveEvent||first.plan===livePlan||Object.hasOwn(first,'privatePayload'))violations++;
  let recordDetached=true;
  if(first.status==='attached'||first.status==='unknown-attachment'){
   const snap=stable(first);
   s.event.J[0]+=1;s.plan.token='mutated';s.result.impulse[0]+=1;
   recordDetached=stable(first)===snap&&Object.isFrozen(first)&&
    (first.impulse===undefined||Object.isFrozen(first.impulse))&&
    (first.phase===undefined||Object.isFrozen(first.phase));
   if(!recordDetached)violations++;
  }
  rows.push({mode,first:first.status,second:second.status,calls,recordDetached});
 }
 const phaseExact=rows.filter(x=>['proxy','mesh'].includes(x.mode)).every(x=>x.first==='attached');
 const detached=rows.every(x=>x.recordDetached);
 const privateLeak=rows.some(x=>Object.hasOwn(x,'privatePayload'));
 return {ok:stable(recipe)===original,loss:violations,reason:violations?'contract-violation':'ok',views:10,violations,attachCount,callbackCount,privateLeak,detached,phaseExact,rows};
}
module.exports={attach,evaluate,scenario,deepFreeze};
