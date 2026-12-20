'use strict';
const {materialize}=require('../fixtures/goal-owner-terminal-support.cjs');
const clone=structuredClone;
const stable=x=>JSON.stringify(x,(_,v)=>v&&typeof v==='object'&&!Array.isArray(v)?Object.fromEntries(Object.keys(v).sort().map(k=>[k,v[k]])):v);
const deepFreeze=x=>{if(x&&typeof x==='object'&&!Object.isFrozen(x)){for(const v of Object.values(x))deepFreeze(v);Object.freeze(x);}return x;};
const validProfile=p=>p&&['draft','preflight','owner','atomic','replay'].every(k=>[0,1].includes(p[k]));
const v2=v=>Array.isArray(v)&&v.length===2&&v.every(Number.isFinite);
const dist=(a,b)=>Math.hypot(a[0]-b[0],a[1]-b[1]);
function capable(q){return q&&typeof q.id==='string'&&q.id.length>0&&typeof q.ownerToken==='string'&&Number.isInteger(q.revision)&&typeof q.eventId==='string'&&['L','R'].includes(q.leg)&&Number.isSafeInteger(q.work)&&q.work>=0&&q.landing&&v2(q.landing.p)&&v2(q.landing.v)&&Number.isFinite(q.landing.load);}
function physical(state,q){return dist(state.hip,q.landing.p)<=state.reach&&Math.hypot(...q.landing.v)<=state.maxSpeed&&q.landing.load>=0&&q.landing.load<=state.maxLoad;}
function ownerMatch(state,q){const o=state.owner;return o.token===q.ownerToken&&o.revision===q.revision&&o.eventId===q.eventId&&o.leg===q.leg;}
function applyPlanner(working,state,q){
 const shoe=working.contact.shoes[q.leg];shoe.p=clone(q.landing.p);shoe.v=clone(q.landing.v);
 if(q.attack==='ball'){working.contact.ball.p=[9,9];working.contact.ball.v=[9,9];}
 if(q.attack==='other-shoe'){const other=q.leg==='L'?'R':'L';working.contact.shoes[other].p=[8,8];working.contact.shoes[other].v=[8,8];}
 if(q.attack==='swap-owner')state.owner.token='goal-b';
 if(q.attack==='throw')throw new Error('synthetic');
}
function execute(profile,fixture){
 if(!validProfile(profile)||!fixture)return null;
 const state=clone(fixture.state),consumed=new Set(),rows=[];let budget=0,plannerCalls=0;
 for(const frame of fixture.frames){
  budget+=frame.addBudget;
  for(const raw of frame.proposals){
   const q=clone(raw),before=stable(state.contact),row={frame:frame.frame,id:q.id,status:null,reason:null,budgetBefore:budget,budgetAfter:null,changed:false,plannerCallsBefore:plannerCalls};
   if(!capable(q)){row.status='unknown-capability';row.reason='invalid-proposal';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   if(profile.replay&&consumed.has(q.id)){row.status='unknown-capability';row.reason='replay';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   if(profile.owner&&!ownerMatch(state,q)){row.status='unknown-capability';row.reason='owner-mismatch';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   if(profile.preflight&&budget<q.work){row.status='unknown-budget';row.reason='insufficient';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   const working=profile.draft?clone(state):state;let threw=false;
   try{plannerCalls++;applyPlanner(working,state,q);}catch{threw=true;}
   if(!profile.preflight&&budget<q.work){row.status='unknown-budget';row.reason='postplan-insufficient';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   budget-=q.work;if(profile.replay)consumed.add(q.id);
   if(threw){row.status='unknown-capability';row.reason='planner-exception';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   if(!physical(state,q)){row.status='rejected';row.reason='landing-guard';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   if(profile.atomic&&profile.owner&&!ownerMatch(state,q)){row.status='unknown-capability';row.reason='owner-changed';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);continue;}
   if(profile.atomic){
    state.contact.shoes[q.leg]={p:clone(q.landing.p),v:clone(q.landing.v)};
   }else state.contact=clone(working.contact);
   state.support.landing={leg:q.leg,p:clone(q.landing.p),v:clone(q.landing.v),load:q.landing.load,ownerToken:q.ownerToken,eventId:q.eventId,revision:q.revision};
   state.support.commits++;state.owner.terminal=true;
   row.status='accepted';row.reason='committed';row.budgetAfter=budget;row.changed=stable(state.contact)!==before;rows.push(row);
  }
 }
 return deepFreeze(clone({state,budget,plannerCalls,consumed:[...consumed].sort(),rows}));
}
const FULL=Object.freeze({draft:1,preflight:1,owner:1,atomic:1,replay:1});
const reference=fixture=>execute(FULL,fixture);
const rot=(v,a)=>{const c=Math.cos(a),s=Math.sin(a);return [c*v[0]-s*v[1],s*v[0]+c*v[1]]};
const unpoint=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot([v[0]-1.2,v[1]+.7],-.63):v.slice();
const unvector=(v,view)=>view===2?[v[0],-v[1]]:view===3?rot(v,-.63):v.slice();
const unleg=(leg,view)=>view===2?(leg==='L'?'R':'L'):leg;
function canonical(x,view){
 const out=clone(x),s=out.state,old=clone(s.contact.shoes);
 s.hip=unpoint(s.hip,view);s.contact.ball.p=unpoint(s.contact.ball.p,view);s.contact.ball.v=unvector(s.contact.ball.v,view);s.contact.event.impulse=unvector(s.contact.event.impulse,view);
 for(const leg of ['L','R']){const source=unleg(leg,view);s.contact.shoes[leg]={p:unpoint(old[source].p,view),v:unvector(old[source].v,view)};}
 s.owner.leg=unleg(s.owner.leg,view);
 if(s.support.landing){s.support.landing.leg=unleg(s.support.landing.leg,view);s.support.landing.p=unpoint(s.support.landing.p,view);s.support.landing.v=unvector(s.support.landing.v,view);}
 const round=v=>{if(Array.isArray(v))return v.map(round);if(v&&typeof v==='object')return Object.fromEntries(Object.entries(v).map(([k,q])=>[k,round(q)]));return Number.isFinite(v)?Math.round(v*1e12)/1e12:v;};
 return round(out);
}
function distance(a,b){
 let loss=0;if(a.budget!==b.budget)loss+=Math.abs(a.budget-b.budget);if(a.plannerCalls!==b.plannerCalls)loss+=10*Math.abs(a.plannerCalls-b.plannerCalls);
 if(stable(a.consumed)!==stable(b.consumed))loss+=10;if(stable(a.rows)!==stable(b.rows))loss+=40;if(stable(a.state)!==stable(b.state))loss+=100;return loss;
}
function evaluate(profile,recipe){
 if(!validProfile(profile)||!recipe)return {ok:false,loss:1e6,reason:'invalid-input'};
 const before=stable(recipe),views=[],losses=[];
 for(let view=0;view<5;view++){
  const fixture=materialize(recipe,view);if(!fixture)return {ok:false,loss:1e6,reason:'invalid-fixture'};
  const frozen=stable(fixture),got=canonical(execute(profile,fixture),view),want=canonical(reference(fixture),view);
  if(stable(fixture)!==frozen)return {ok:false,loss:1e6,reason:'input-mutation'};
  views.push(got);losses.push(distance(got,want));
 }
 const parity=stable(views)===stable(Array(5).fill(views[0]));const loss=losses.reduce((a,b)=>a+b,0)+(parity?0:50);
 return {ok:stable(recipe)===before,loss,reason:loss?'contract-violation':'ok',views:5,parity,...views[0]};
}
module.exports={evaluate,execute,reference,canonical,capable,physical,ownerMatch,FULL,validProfile};
