'use strict';

const {KINDS,materialize}=require('../fixtures/atomic-work-admission.cjs');
const clone=structuredClone;
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const deepFreeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))deepFreeze(v);Object.freeze(x);}return x;};
const validProfile=p=>p&&['validate','atomic','precharge','sticky','typed'].every(k=>[0,1].includes(p[k]));
const empty=()=>Object.fromEntries(KINDS.map(k=>[k,0]));
const normalToken=s=>String(s).replace(/-(side|rigid|repeat)$/,'');

function normalizeRequest(raw,strict){
 if(!raw||typeof raw!=='object')return null;
 const token=typeof raw.token==='string'&&raw.token.length>0&&raw.token.length<128?raw.token:null;
 const source=raw.costs&&typeof raw.costs==='object'&&!Array.isArray(raw.costs)?raw.costs:null;
 if(strict&&(!token||!source))return null;
 const costs={};
 for(const [kind,value] of Object.entries(source??{})){
  if(!KINDS.includes(kind)||!Number.isSafeInteger(value)||value<0){if(strict)return null;continue;}
  if(value)costs[kind]=(costs[kind]??0)+value;
 }
 return {token:token??'coerced-missing-token',costs,behavior:raw.behavior??'admit',
  ...(raw.witness?{witness:clone(raw.witness)}:{}),children:Array.isArray(raw.children)?raw.children.map(x=>clone(x)):[]};
}
function validWitness(w){return !!w&&typeof w.guard==='string'&&w.guard.length>0&&w.guard.length<128&&w.finite===true&&Number.isFinite(w.margin)&&w.margin<0;}
function createExecutor(profile,initial){
 const balances={...empty(),...Object.fromEntries(Object.entries(initial??{}).filter(([k,v])=>KINDS.includes(k)&&Number.isSafeInteger(v)&&v>=0))};
 const journal=[],consumed=new Set();let callbackCalls=0,seq=0;
 const log=(type,token,detail={})=>journal.push({seq:seq++,type,token,...clone(detail)});
 const classify=(status,reason,extra={})=>{
  if(profile.typed||status==='admitted'||status==='unknown-capability')return {status,reason,...extra};
  return {status:'rejected-physical',reason:'untyped-collapse',...extra};
 };
 function debit(costs,token){for(const kind of KINDS)if(costs[kind]){balances[kind]-=costs[kind];log('debit',token,{kind,amount:costs[kind]});}}
 function affordable(costs){return KINDS.every(kind=>(costs[kind]??0)<=balances[kind]);}
 function partialPrecharge(costs,token){
  for(const kind of KINDS)if(costs[kind]){
   if(costs[kind]>balances[kind])return false;
   balances[kind]-=costs[kind];log('debit',token,{kind,amount:costs[kind]});
  }
  return true;
 }
 function executeBehavior(q){
  callbackCalls++;log('callback',q.token,{behavior:q.behavior});
  if(q.behavior==='throw')throw new Error('synthetic');
  if(q.behavior==='early')return {status:'unknown-capability',reason:'early-return'};
  if(q.behavior==='reject')return validWitness(q.witness)?{status:'rejected-physical',reason:'physical-witness'}:{status:'unknown-capability',reason:'malformed-witness'};
  if(q.behavior==='mutate'){q.costs['candidate-build']=999999;return {status:'admitted',reason:'complete'};}
  if(q.behavior.startsWith('nested')){
   const children=q.children.slice().sort((a,b)=>String(a.token).localeCompare(String(b.token)));
   const results=children.map(admit);
   if(q.behavior==='nested-throw')throw new Error('synthetic-parent');
   if(q.behavior==='nested-propagate'){
    const unresolved=results.find(x=>x.status!=='admitted');
    if(unresolved)return {...unresolved,reason:'nested-'+unresolved.reason,children:results};
   }
   return {status:'admitted',reason:'complete',children:results};
  }
  return {status:'admitted',reason:'complete'};
 }
 function admit(raw){
  const q=normalizeRequest(raw,profile.validate===1);
  if(!q){log('decision',raw?.token??null,{status:'unknown-capability',reason:'invalid-request'});return classify('unknown-capability','invalid-request');}
  const token=q.token;
  if(profile.sticky&&consumed.has(token)){log('decision',token,{status:'unknown-capability',reason:'replay'});return classify('unknown-capability','replay');}
  let can=true;
  if(profile.atomic){can=affordable(q.costs);if(can&&profile.precharge)debit(q.costs,token);}
  else if(profile.precharge)can=partialPrecharge(q.costs,token);
  else can=affordable(q.costs);
  if(!can){log('decision',token,{status:'unknown-budget',reason:'insufficient'});return classify('unknown-budget','insufficient');}
  if(profile.sticky)consumed.add(token);
  let result;
  try{result=executeBehavior(q);}catch{result={status:'unknown-capability',reason:'callback-exception'};}
  if(!profile.precharge)debit(q.costs,token);
  result=classify(result.status,result.reason,result.children?{children:result.children}:{});
  log('result',token,{status:result.status,reason:result.reason});return result;
 }
 return {admit,add(credits){for(const kind of KINDS){const n=credits?.[kind]??0;if(Number.isSafeInteger(n)&&n>=0)balances[kind]+=n;}},
  snapshot(){return deepFreeze(clone({balances,callbackCalls,journal,consumed:[...consumed].sort()}));}};
}

function execute(profile,fixture){
 if(!validProfile(profile)||!fixture||!Array.isArray(fixture.frames))return null;
 const x=createExecutor(profile,empty()),rows=[];
 for(const frame of fixture.frames){
  x.add(frame.add);const requests=frame.requests.slice().sort((a,b)=>String(a.token).localeCompare(String(b.token)));
  const results=requests.map(x.admit);rows.push({frame:frame.frame,results,snapshot:x.snapshot()});
 }
 const out=x.snapshot();return deepFreeze(clone({...out,rows}));
}
const FULL=Object.freeze({validate:1,atomic:1,precharge:1,sticky:1,typed:1});
const reference=fixture=>execute(FULL,fixture);
function canonical(x){
 const cleanResult=r=>({...r,...(r.children?{children:r.children.map(cleanResult)}:{})});
 return {balances:x.balances,callbackCalls:x.callbackCalls,
  journal:x.journal.map(e=>({...e,token:e.token===null?null:normalToken(e.token)})),
  consumed:x.consumed.map(normalToken).sort(),rows:x.rows.map(row=>({frame:row.frame,results:row.results.map(cleanResult)}))};
}
function distance(a,b){
 let loss=0;if(a.callbackCalls!==b.callbackCalls)loss+=10*Math.abs(a.callbackCalls-b.callbackCalls);
 for(const k of KINDS)loss+=Math.abs(a.balances[k]-b.balances[k]);
 if(stable(a.journal)!==stable(b.journal))loss+=20;
 if(stable(a.consumed)!==stable(b.consumed))loss+=10;
 if(stable(a.rows)!==stable(b.rows))loss+=40;
 return loss;
}
function evaluate(profile,recipe){
 if(!validProfile(profile)||!recipe)return {ok:false,loss:1e6,reason:'invalid-input'};
 const before=stable(recipe),views=[],losses=[];
 for(let view=0;view<5;view++){
  const fixture=materialize(recipe,view);if(!fixture)return {ok:false,loss:1e6,reason:'invalid-fixture'};
  const frozen=stable(fixture),got=canonical(execute(profile,fixture)),want=canonical(reference(fixture));
  if(stable(fixture)!==frozen)return {ok:false,loss:1e6,reason:'input-mutation'};
  views.push(got);losses.push(distance(got,want));
 }
 const parity=stable(views)===stable(Array(5).fill(views[0]));
 const loss=losses.reduce((a,b)=>a+b,0)+(parity?0:50);
 return {ok:stable(recipe)===before,loss,reason:loss?'contract-violation':'ok',views:5,parity,...views[0]};
}

module.exports={evaluate,execute,reference,createExecutor,normalizeRequest,validWitness,validProfile,FULL,canonical};
